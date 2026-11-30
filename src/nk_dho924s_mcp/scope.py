"""SCPI client and waveform analysis for NK TECHNOLOGIES DHO924S firmware (modded Rigol DHO800/900 00.05.02).

Quirks verified on firmware 00.05.02:
- ":MEAS:ITEM? ...", ":MEAS:STAT:ITEM? ...", and ":CURS:MAN:YDEL?" crash the SCPI server (the scope app restarts).
  All of these are blocked here; measurements and cursor deltas are computed locally instead.
- Many quick connections upset the server: keep one persistent socket and pace commands slightly.
- A channel's V/div only changes while the channel is displayed.
- Selecting a disabled channel as :WAV:SOUR queues -232,"Format err" and silently returns the previous channel's data.
- Unsupported queries (e.g. ":CHAN1:BWL?", ":ACQ:BITS?", ":SYST:OPT:LIST?", ":DVM:CURR?" while DVM is off) never
  answer: they time out and leave the socket out of sync, so the client closes and reconnects after any timeout.
- Native waveform format is WORD (little-endian uint16, 12-bit+ effective resolution, yref=32768). BYTE mode truncates
  samples and yorigin, adding ~34 mV/div DC offset error and 256x coarser quantization.
"""

from __future__ import annotations

import math
import os
import re
import socket
import threading
import time
from dataclasses import dataclass

import numpy as np

DEFAULT_HOST = os.environ.get("DHO_HOST", "192.168.1.100")
DEFAULT_PORT = int(os.environ.get("DHO_PORT", "5555"))
PACE_S = 0.04
RECONNECT_WAIT_S = 12
RAW_CHUNK_POINTS = 250_000

# Commands known to crash this firmware's SCPI server. Matched against each ';'-separated upper-cased segment.
_DANGEROUS = [
    re.compile(r"^:?MEAS(U|URE|UREMENT)?:ITEM\?"),
    re.compile(r"^:?MEAS(U|URE|UREMENT)?:STAT(ISTIC)?:ITEM\?"),
    re.compile(r"^:?CURS(OR)?:MAN(UAL)?:(YDEL(TA)?|XDEL(TA)?|IXD(ELTA)?)\?"),
]


class ScopeError(Exception):
    pass


def is_dangerous(cmd: str) -> bool:
    for seg in cmd.split(";"):
        c = seg.strip().upper()
        if any(p.match(c) for p in _DANGEROUS):
            return True
    return False


def is_query(cmd: str) -> bool:
    """True if the SCPI command (or its final ';'-separated segment) is a query, even with arguments after '?'."""
    parts = [s.strip() for s in cmd.split(";") if s.strip()]
    if not parts:
        return False
    head = parts[-1].split()[0]
    return "?" in head


class Scope:
    def __init__(self, host: str = DEFAULT_HOST, port: int = DEFAULT_PORT, timeout: float = 6.0) -> None:
        self.host, self.port, self.timeout = host, port, timeout
        self._sock: socket.socket | None = None
        self._f = None
        self._lock = threading.RLock()

    # ---------------------------------------------------------------- connection
    def _connect(self) -> None:
        self.close()
        last: Exception | None = None
        deadline = time.monotonic() + RECONNECT_WAIT_S
        while time.monotonic() < deadline:
            try:
                self._sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
                self._f = self._sock.makefile("rb")
                return
            except OSError as e:  # server restarting: refused for a few seconds
                last = e
                time.sleep(1.0)
        raise ScopeError(f"cannot connect to {self.host}:{self.port}: {last}")

    def close(self) -> None:
        if self._f is not None:
            try:
                self._f.close()
            except OSError:
                pass
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = self._f = None

    def _ensure(self) -> None:
        if self._sock is None:
            self._connect()

    def _send_bytes(self, payload: bytes) -> None:
        self._ensure()
        try:
            self._sock.sendall(payload)
        except OSError:
            self._connect()
            self._sock.sendall(payload)

    def _send(self, cmd: str) -> None:
        self._send_bytes((cmd.strip() + "\n").encode())

    def _read_exact(self, n: int) -> bytes:
        chunks = []
        remaining = n
        while remaining > 0:
            part = self._f.read(remaining)
            if not part:
                raise EOFError(f"truncated block read: missing {remaining} of {n} bytes")
            chunks.append(part)
            remaining -= len(part)
        return b"".join(chunks)

    # ---------------------------------------------------------------- primitives
    def write(self, cmd: str) -> None:
        if is_dangerous(cmd):
            raise ScopeError(f"refusing {cmd!r}: it crashes this firmware's SCPI server")
        with self._lock:
            self._send(cmd)
            time.sleep(PACE_S)

    def write_block(self, cmd_prefix: str, payload: bytes) -> None:
        """Send a command with an IEEE-488.2 definite-length binary block payload."""
        if is_dangerous(cmd_prefix):
            raise ScopeError(f"refusing {cmd_prefix!r}: it crashes this firmware's SCPI server")
        length_str = str(len(payload))
        header = f"{cmd_prefix.strip()} #{len(length_str)}{length_str}".encode()
        with self._lock:
            self._send_bytes(header + payload + b"\n")
            time.sleep(PACE_S)

    def query(self, cmd: str) -> str:
        if is_dangerous(cmd):
            raise ScopeError(f"refusing {cmd!r}: it crashes this firmware's SCPI server (use local tools instead)")
        with self._lock:
            for attempt in range(2):
                self._send(cmd)
                try:
                    line = self._f.readline()
                except socket.timeout:
                    self.close()  # stream is now out of sync
                    raise ScopeError(f"no answer to {cmd!r} (not supported by this firmware?)") from None
                except OSError as e:
                    self.close()
                    if attempt == 0:
                        continue
                    raise ScopeError(f"connection error on {cmd!r}: {e}") from None
                if not line:
                    self.close()
                    if attempt == 0:
                        continue
                    raise ScopeError(f"scope closed the connection on {cmd!r}")
                time.sleep(PACE_S)
                return line.decode(errors="replace").strip()
            raise ScopeError(f"scope closed the connection on {cmd!r}")

    def qfloat(self, cmd: str) -> float:
        return float(self.query(cmd))

    def block(self, cmd: str) -> bytes:
        """Query returning an IEEE-488.2 definite-length block (#<n><len><data>)."""
        if is_dangerous(cmd):
            raise ScopeError(f"refusing {cmd!r}: it crashes this firmware's SCPI server")
        with self._lock:
            for attempt in range(2):
                self._send(cmd)
                try:
                    lead = self._f.read(1)
                    if not lead:
                        self.close()
                        if attempt == 0:
                            continue
                        raise ScopeError(f"scope closed the connection on {cmd!r}")
                    if lead != b"#":
                        self.close()
                        raise ScopeError(f"no data block for {cmd!r} (got {lead!r})")
                    nd_b = self._read_exact(1)
                    nd = int(nd_b)
                    if nd <= 0:
                        self.close()
                        raise ScopeError(f"invalid block header digit {nd_b!r} for {cmd!r}")
                    n = int(self._read_exact(nd))
                    data = self._read_exact(n)
                    self._f.readline()
                except socket.timeout:
                    self.close()
                    raise ScopeError(f"timeout reading block for {cmd!r}") from None
                except (EOFError, OSError, ValueError) as e:
                    self.close()
                    if attempt == 0 and isinstance(e, (EOFError, OSError)):
                        continue
                    raise ScopeError(f"block read failed for {cmd!r}: {e}") from None
                time.sleep(PACE_S)
                return data
            raise ScopeError(f"block read failed for {cmd!r}")

    # ---------------------------------------------------------------- high level
    def idn(self) -> str:
        return self.query("*IDN?")

    def screenshot_png(self) -> bytes:
        return self.block(":DISP:DATA? PNG")

    def save_setup(self) -> bytes:
        return self.block(":SYST:SET?")

    def load_setup(self, data: bytes) -> None:
        self.write_block(":SYST:SET", data)
        time.sleep(0.4)

    def channel_state(self, ch: int) -> dict:
        q = lambda k: self.query(f":CHAN{ch}:{k}?")
        return {
            "display": q("DISP") == "1",
            "scale_v_div": float(q("SCAL")),
            "offset_v": float(q("OFFS")),
            "coupling": q("COUP"),
            "probe": float(q("PROB")),
            "invert": q("INV") == "1",
            "unit": q("UNIT"),
            "label": q("LAB:CONT").strip('"'),
            "label_show": q("LAB:SHOW") == "1",
            "deskew_s": float(q("TCAL")),
            "vernier": q("VERN") == "1",
        }

    def set_channel(
        self,
        ch: int,
        *,
        display: bool | None = None,
        scale: float | None = None,
        offset: float | None = None,
        coupling: str | None = None,
        probe: float | None = None,
        invert: bool | None = None,
        unit: str | None = None,
        label: str | None = None,
        label_show: bool | None = None,
        deskew_s: float | None = None,
        vernier: bool | None = None,
    ) -> None:
        if display is not None:
            self.write(f":CHAN{ch}:DISP {int(bool(display))}")
        if unit is not None:
            self.write(f":CHAN{ch}:UNIT {unit.upper()}")
        if probe is not None:
            self.write(f":CHAN{ch}:PROB {probe:g}")
        if vernier is not None:
            self.write(f":CHAN{ch}:VERN {int(bool(vernier))}")
        if scale is not None:
            shown = self.query(f":CHAN{ch}:DISP?") == "1"
            if not shown:
                self.write(f":CHAN{ch}:DISP 1")
            self.write(f":CHAN{ch}:SCAL {scale:g}")
            if not shown and not display:
                self.write(f":CHAN{ch}:DISP 0")
        if offset is not None:
            self.write(f":CHAN{ch}:OFFS {offset:g}")
        if coupling is not None:
            self.write(f":CHAN{ch}:COUP {coupling.upper()}")
        if invert is not None:
            self.write(f":CHAN{ch}:INV {int(bool(invert))}")
        if deskew_s is not None:
            self.write(f":CHAN{ch}:TCAL {deskew_s:.6e}")
        if label is not None:
            clean = label.replace('"', "").replace("\n", "")
            self.write(f':CHAN{ch}:LAB:CONT "{clean}"')
        if label_show is not None:
            self.write(f":CHAN{ch}:LAB:SHOW {int(bool(label_show))}")

    def fit_channel(self, ch: int, target_divs: float = 5.5, max_iters: int = 3) -> dict:
        """Auto-range a single channel's V/div and offset so its signal fills ~target_divs of the 8-div screen
        without disturbing timebase, trigger, or other channels."""
        target_divs = max(2.0, min(7.0, float(target_divs)))
        st = self.channel_state(ch)
        if not st["display"]:
            self.write(f":CHAN{ch}:DISP 1")
            time.sleep(0.15)
        probe = st["probe"]
        min_scale = 2e-4 * probe
        max_scale = 10.0 * probe

        def _snap_125(val: float) -> float:
            val = max(min_scale, min(max_scale, val))
            exp = math.floor(math.log10(val))
            mant = val / (10.0 ** exp)
            for step in (1.0, 2.0, 5.0, 10.0):
                if mant <= step * 1.05:
                    return max(min_scale, min(max_scale, step * (10.0 ** exp)))
            return max(min_scale, min(max_scale, 10.0 ** (exp + 1)))

        history: list[dict] = []
        for _ in range(max_iters):
            w = self.waveform(f"CHAN{ch}", mode="NORM", fmt="WORD")
            m = w.measure()
            cur = self.channel_state(ch)
            vmax, vmin, vpp = m["vmax"], m["vmin"], m["vpp"]
            clipped = m["clipped_samples"]
            center_v = 0.5 * (vmax + vmin)
            history.append({"scale_v_div": cur["scale_v_div"], "offset_v": cur["offset_v"],
                            "vpp": vpp, "clipped": clipped})

            if clipped > 0:
                new_scale = _snap_125(cur["scale_v_div"] * 2.5)
                new_offset = -center_v
            else:
                needed = vpp / target_divs if vpp > 0 else min_scale
                new_scale = _snap_125(max(needed, min_scale))
                new_offset = -center_v
                # Stop early if already centered and at the right scale
                if (
                    abs(new_scale - cur["scale_v_div"]) <= cur["scale_v_div"] * 0.05
                    and abs(new_offset - cur["offset_v"]) <= cur["scale_v_div"] * 0.25
                ):
                    break

            self.set_channel(ch, scale=new_scale, offset=new_offset)
            time.sleep(0.25)

        final = self.channel_state(ch)
        final["iterations"] = len(history)
        return final

    def timebase_state(self) -> dict:
        out = {
            "scale_s_div": self.qfloat(":TIM:SCAL?"),
            "offset_s": self.qfloat(":TIM:OFFS?"),
            "mode": self.query(":TIM:MODE?"),
            "href_mode": self.query(":TIM:HREF:MODE?"),
            "delay_enable": self.query(":TIM:DEL:ENAB?") == "1",
            "roll": self.query(":TIM:ROLL?") == "1",
        }
        if out["delay_enable"]:
            out["delay_scale_s_div"] = self.qfloat(":TIM:DEL:SCAL?")
            out["delay_offset_s"] = self.qfloat(":TIM:DEL:OFFS?")
        return out

    def set_timebase(
        self,
        *,
        scale_s_div: float | None = None,
        offset_s: float | None = None,
        mode: str | None = None,
        delay_enable: bool | None = None,
        delay_scale_s_div: float | None = None,
        delay_offset_s: float | None = None,
    ) -> None:
        if mode is not None:
            self.write(f":TIM:MODE {mode.upper()}")
        if scale_s_div is not None:
            self.write(f":TIM:SCAL {scale_s_div:.6e}")
        if offset_s is not None:
            self.write(f":TIM:OFFS {offset_s:.6e}")
        if delay_enable is not None:
            self.write(f":TIM:DEL:ENAB {int(bool(delay_enable))}")
        if delay_scale_s_div is not None:
            self.write(f":TIM:DEL:SCAL {delay_scale_s_div:.6e}")
        if delay_offset_s is not None:
            self.write(f":TIM:DEL:OFFS {delay_offset_s:.6e}")

    def acquisition_state(self) -> dict:
        return {
            "type": self.query(":ACQ:TYPE?"),
            "averages": int(float(self.query(":ACQ:AVER?"))),
            "memory_depth": self.query(":ACQ:MDEP?"),
            "sample_rate": self.qfloat(":ACQ:SRAT?"),
            "antialias": self.query(":ACQ:AAL?") == "1",
        }

    def set_acquisition(
        self,
        *,
        acq_type: str | None = None,
        averages: int | None = None,
        memory_depth: str | int | None = None,
        antialias: bool | None = None,
    ) -> None:
        if acq_type is not None:
            self.write(f":ACQ:TYPE {acq_type.upper()}")
        if averages is not None:
            self.write(f":ACQ:AVER {int(averages)}")
        if memory_depth is not None:
            val = str(memory_depth).strip().upper()
            self.write(f":ACQ:MDEP {val}")
        if antialias is not None:
            self.write(f":ACQ:AAL {int(bool(antialias))}")

    def trigger_state(self) -> dict:
        mode = self.query(":TRIG:MODE?").upper()
        out: dict = {
            "mode": mode,
            "sweep": self.query(":TRIG:SWE?"),
            "status": self.query(":TRIG:STAT?"),
            "holdoff_s": self.qfloat(":TRIG:HOLD?"),
            "coupling": self.query(":TRIG:COUP?"),
            "noise_reject": self.query(":TRIG:NREJ?") == "1",
        }
        if mode.startswith("PULS"):
            out.update({
                "source": self.query(":TRIG:PULS:SOUR?"),
                "when": self.query(":TRIG:PULS:WHEN?"),
                "width_s": self.qfloat(":TRIG:PULS:WIDT?"),
                "level_v": self.qfloat(":TRIG:PULS:LEV?"),
            })
        elif mode.startswith("SLOP"):
            out.update({
                "source": self.query(":TRIG:SLOP:SOUR?"),
                "when": self.query(":TRIG:SLOP:WHEN?"),
                "level_a_v": self.qfloat(":TRIG:SLOP:ALEV?"),
                "level_b_v": self.qfloat(":TRIG:SLOP:BLEV?"),
            })
        elif mode.startswith("RUNT"):
            out.update({
                "source": self.query(":TRIG:RUNT:SOUR?"),
                "polarity": self.query(":TRIG:RUNT:POL?"),
                "when": self.query(":TRIG:RUNT:WHEN?"),
                "level_a_v": self.qfloat(":TRIG:RUNT:ALEV?"),
                "level_b_v": self.qfloat(":TRIG:RUNT:BLEV?"),
            })
        elif mode.startswith("TIM"):
            out.update({
                "source": self.query(":TRIG:TIM:SOUR?"),
                "slope": self.query(":TRIG:TIM:SLOP?"),
                "time_s": self.qfloat(":TRIG:TIM:TIME?"),
                "level_v": self.qfloat(":TRIG:TIM:LEV?"),
            })
        else:
            out.update({
                "source": self.query(":TRIG:EDGE:SOUR?"),
                "level_v": self.qfloat(":TRIG:EDGE:LEV?"),
                "slope": self.query(":TRIG:EDGE:SLOP?"),
            })
        return out

    def set_trigger(
        self,
        *,
        mode: str | None = None,
        source: str | None = None,
        level_v: float | None = None,
        slope: str | None = None,
        sweep: str | None = None,
        holdoff_s: float | None = None,
        coupling: str | None = None,
        noise_reject: bool | None = None,
        polarity: str | None = None,
        when: str | None = None,
        width_s: float | None = None,
        upper_width_s: float | None = None,
        lower_width_s: float | None = None,
        level_b_v: float | None = None,
        time_s: float | None = None,
    ) -> None:
        if mode is not None:
            active_mode = mode.upper()
            self.write(f":TRIG:MODE {active_mode}")
        else:
            active_mode = self.query(":TRIG:MODE?").upper()

        if active_mode.startswith("PULS"):
            if source:
                self.write(f":TRIG:PULS:SOUR {source}")
            if polarity:
                self.write(f":TRIG:PULS:POL {polarity.upper()}")
            if when:
                self.write(f":TRIG:PULS:WHEN {when.upper()}")
            if width_s is not None:
                self.write(f":TRIG:PULS:WIDT {width_s:.6e}")
            if upper_width_s is not None:
                self.write(f":TRIG:PULS:UWID {upper_width_s:.6e}")
            if lower_width_s is not None:
                self.write(f":TRIG:PULS:LWID {lower_width_s:.6e}")
            if level_v is not None:
                self.write(f":TRIG:PULS:LEV {level_v:g}")
        elif active_mode.startswith("SLOP"):
            if source:
                self.write(f":TRIG:SLOP:SOUR {source}")
            if polarity:
                self.write(f":TRIG:SLOP:POL {polarity.upper()}")
            if when:
                self.write(f":TRIG:SLOP:WHEN {when.upper()}")
            if time_s is not None:
                self.write(f":TRIG:SLOP:TIME {time_s:.6e}")
            if upper_width_s is not None:
                self.write(f":TRIG:SLOP:TUPP {upper_width_s:.6e}")
            if lower_width_s is not None:
                self.write(f":TRIG:SLOP:TLOW {lower_width_s:.6e}")
            if level_v is not None:
                self.write(f":TRIG:SLOP:ALEV {level_v:g}")
            if level_b_v is not None:
                self.write(f":TRIG:SLOP:BLEV {level_b_v:g}")
        elif active_mode.startswith("RUNT"):
            if source:
                self.write(f":TRIG:RUNT:SOUR {source}")
            if polarity:
                self.write(f":TRIG:RUNT:POL {polarity.upper()}")
            if when:
                self.write(f":TRIG:RUNT:WHEN {when.upper()}")
            if upper_width_s is not None:
                self.write(f":TRIG:RUNT:WUPP {upper_width_s:.6e}")
            if lower_width_s is not None:
                self.write(f":TRIG:RUNT:WLOW {lower_width_s:.6e}")
            if level_v is not None:
                self.write(f":TRIG:RUNT:ALEV {level_v:g}")
            if level_b_v is not None:
                self.write(f":TRIG:RUNT:BLEV {level_b_v:g}")
        elif active_mode.startswith("TIM"):
            if source:
                self.write(f":TRIG:TIM:SOUR {source}")
            if slope:
                self.write(f":TRIG:TIM:SLOP {slope.upper()}")
            if time_s is not None:
                self.write(f":TRIG:TIM:TIME {time_s:.6e}")
            if level_v is not None:
                self.write(f":TRIG:TIM:LEV {level_v:g}")
        else:
            if source:
                self.write(f":TRIG:EDGE:SOUR {source}")
            if level_v is not None:
                self.write(f":TRIG:EDGE:LEV {level_v:g}")
            if slope:
                self.write(f":TRIG:EDGE:SLOP {slope.upper()}")

        if sweep:
            self.write(f":TRIG:SWE {sweep.upper()}")
        if holdoff_s is not None:
            self.write(f":TRIG:HOLD {holdoff_s:.6e}")
        if coupling:
            self.write(f":TRIG:COUP {coupling.upper()}")
        if noise_reject is not None:
            self.write(f":TRIG:NREJ {int(bool(noise_reject))}")

    def display_state(self) -> dict:
        return {
            "type": self.query(":DISP:TYPE?"),
            "persistence": self.query(":DISP:GRAD:TIME?"),
            "waveform_brightness": int(float(self.query(":DISP:WBR?"))),
            "grid": self.query(":DISP:GRID?"),
            "grid_brightness": int(float(self.query(":DISP:GBR?"))),
            "color_grade": self.query(":DISP:COL?") == "1",
        }

    def set_display(
        self,
        *,
        persistence: str | None = None,
        display_type: str | None = None,
        waveform_brightness: int | None = None,
        grid: str | None = None,
        grid_brightness: int | None = None,
        color_grade: bool | None = None,
    ) -> None:
        if display_type is not None:
            self.write(f":DISP:TYPE {display_type.upper()}")
        if persistence is not None:
            self.write(f":DISP:GRAD:TIME {persistence.upper()}")
        if waveform_brightness is not None:
            self.write(f":DISP:WBR {int(waveform_brightness)}")
        if grid is not None:
            self.write(f":DISP:GRID {grid.upper()}")
        if grid_brightness is not None:
            self.write(f":DISP:GBR {int(grid_brightness)}")
        if color_grade is not None:
            self.write(f":DISP:COL {int(bool(color_grade))}")

    def wait_trigger(self, timeout_s: float = 10.0, arm_single: bool = True, poll_s: float = 0.1) -> dict:
        if arm_single:
            self.write(":SING")
            time.sleep(0.05)
        t0 = time.monotonic()
        status = self.query(":TRIG:STAT?")
        while status != "STOP" and (time.monotonic() - t0) < timeout_s:
            time.sleep(poll_s)
            status = self.query(":TRIG:STAT?")
        return {
            "triggered": status == "STOP",
            "trigger_status": status,
            "elapsed_s": round(time.monotonic() - t0, 3),
        }

    def dvm_read(self, channel: int | None = None, mode: str | None = None, keep_enabled: bool = False) -> dict:
        was_enabled = self.query(":DVM:ENAB?") == "1"
        try:
            if channel is not None:
                self.write(f":DVM:SOUR CHAN{channel}")
            if mode is not None:
                self.write(f":DVM:MODE {mode.upper()}")
            if not was_enabled:
                self.write(":DVM:ENAB 1")
                time.sleep(0.35)
            elif channel is not None or mode is not None:
                time.sleep(0.25)
            val_str = self.query(":DVM:CURR?")
            try:
                fval = float(val_str)
                val: float | str | None = None if abs(fval) >= 9.0e36 else fval
            except ValueError:
                val = val_str
            return {
                "source": self.query(":DVM:SOUR?"),
                "mode": self.query(":DVM:MODE?"),
                "value": val,
                "enabled": was_enabled or keep_enabled,
            }
        finally:
            if not was_enabled and not keep_enabled:
                try:
                    self.write(":DVM:ENAB 0")
                except ScopeError:
                    pass

    def counter_read(self, channel: int | None = None, mode: str | None = None, keep_enabled: bool = False) -> dict:
        was_enabled = self.query(":COUN:ENAB?") == "1"
        try:
            if channel is not None:
                self.write(f":COUN:SOUR CHAN{channel}")
            if mode is not None:
                self.write(f":COUN:MODE {mode.upper()}")
            if not was_enabled:
                self.write(":COUN:ENAB 1")
                time.sleep(0.35)
            elif channel is not None or mode is not None:
                time.sleep(0.25)
            val_str = self.query(":COUN:CURR?")
            try:
                fval = float(val_str)
                val: float | str | None = None if abs(fval) >= 9.0e36 else fval
            except ValueError:
                val = val_str
            return {
                "source": self.query(":COUN:SOUR?"),
                "mode": self.query(":COUN:MODE?"),
                "value": val,
                "enabled": was_enabled or keep_enabled,
            }
        finally:
            if not was_enabled and not keep_enabled:
                try:
                    self.write(":COUN:ENAB 0")
                except ScopeError:
                    pass

    def cursors_state(self) -> dict:
        mode = self.query(":CURS:MODE?")
        ctype = self.query(":CURS:MAN:TYPE?")
        source = self.query(":CURS:MAN:SOUR?")
        x1 = self.qfloat(":CURS:MAN:CAX?")
        x2 = self.qfloat(":CURS:MAN:CBX?")
        y1 = self.qfloat(":CURS:MAN:CAY?")
        y2 = self.qfloat(":CURS:MAN:CBY?")
        dx = x2 - x1
        dy = y2 - y1
        return {
            "mode": mode,
            "type": ctype,
            "source": source,
            "x1_s": x1,
            "x2_s": x2,
            "dx_s": dx,
            "inv_dx_hz": (1.0 / abs(dx)) if abs(dx) > 0 else None,
            "y1_v": y1,
            "y2_v": y2,
            "dy_v": dy,
        }

    def set_cursors(
        self,
        *,
        mode: str | None = None,
        cursor_type: str | None = None,
        source: str | None = None,
        x1_s: float | None = None,
        x2_s: float | None = None,
        y1_v: float | None = None,
        y2_v: float | None = None,
    ) -> None:
        if mode is not None:
            self.write(f":CURS:MODE {mode.upper()}")
        if cursor_type is not None:
            self.write(f":CURS:MAN:TYPE {cursor_type.upper()}")
        if source is not None:
            self.write(f":CURS:MAN:SOUR {source.upper()}")
        if x1_s is not None:
            self.write(f":CURS:MAN:CAX {x1_s:.6e}")
        if x2_s is not None:
            self.write(f":CURS:MAN:CBX {x2_s:.6e}")
        if y1_v is not None:
            self.write(f":CURS:MAN:CAY {y1_v:g}")
        if y2_v is not None:
            self.write(f":CURS:MAN:CBY {y2_v:g}")

    def awg_state(self) -> dict:
        return {
            "output": self.query(":SOUR:OUTP:STAT?") == "1",
            "function": self.query(":SOUR:FUNC?"),
            "frequency_hz": self.qfloat(":SOUR:FREQ?"),
            "amplitude_vpp": self.qfloat(":SOUR:VOLT:AMPL?"),
            "offset_v": self.qfloat(":SOUR:VOLT:OFFS?"),
            "phase_deg": self.qfloat(":SOUR:PHAS?"),
        }

    def set_awg(
        self,
        *,
        output: bool | None = None,
        function: str | None = None,
        frequency_hz: float | None = None,
        amplitude_vpp: float | None = None,
        offset_v: float | None = None,
        phase_deg: float | None = None,
        square_duty_pct: float | None = None,
        ramp_symmetry_pct: float | None = None,
    ) -> None:
        if function is not None:
            self.write(f":SOUR:FUNC {function.upper()}")
        if frequency_hz is not None:
            self.write(f":SOUR:FREQ {frequency_hz:.6e}")
        if amplitude_vpp is not None:
            self.write(f":SOUR:VOLT:AMPL {amplitude_vpp:g}")
        if offset_v is not None:
            self.write(f":SOUR:VOLT:OFFS {offset_v:g}")
        if phase_deg is not None:
            self.write(f":SOUR:PHAS {phase_deg:g}")
        if square_duty_pct is not None:
            self.write(f":SOUR:FUNC:SQU:DUTY {square_duty_pct:g}")
        if ramp_symmetry_pct is not None:
            self.write(f":SOUR:FUNC:RAMP:SYMM {ramp_symmetry_pct:g}")
        if output is not None:
            self.write(f":SOUR:OUTP:STAT {int(bool(output))}")

    def _require_enabled_source(self, source: str) -> None:
        m = re.fullmatch(r"CHAN([1-4])", source.upper())
        if m and self.query(f":CHAN{m.group(1)}:DISP?") != "1":
            raise ScopeError(f"{source.upper()} is disabled (display is OFF)")

    def waveform(
        self,
        source: str,
        *,
        mode: str = "NORM",
        fmt: str = "WORD",
        start: int | None = None,
        stop: int | None = None,
        max_points: int = 100_000,
    ) -> "Waveform":
        """Download waveform of CHAN1..4 / MATH1..4 in 12-bit WORD (default) or BYTE format.

        mode="NORM" downloads the ~1000-point on-screen record.
        mode="RAW" downloads deep-memory samples at full sample rate (scope should be STOPPED first).
        If mode="RAW" and start/stop are omitted, downloads up to max_points centered on t=0 (trigger point).
        """
        src = source.upper()
        wav_mode = mode.upper()
        wav_fmt = fmt.upper()
        if wav_fmt not in ("WORD", "BYTE"):
            raise ScopeError(f"unsupported waveform format: {fmt!r}")
        if wav_mode not in ("NORM", "RAW", "MAX"):
            raise ScopeError(f"unsupported waveform mode: {mode!r}")

        self._require_enabled_source(src)
        dtype = np.dtype("<u2") if wav_fmt == "WORD" else np.dtype(np.uint8)
        bits = 16 if wav_fmt == "WORD" else 8

        try:
            self.write(f":WAV:SOUR {src}")
            self.write(f":WAV:MODE {wav_mode}")
            self.write(f":WAV:FORM {wav_fmt}")
            pre = [float(x) for x in self.query(":WAV:PRE?").split(",")]
            if len(pre) < 10:
                raise ScopeError(f"malformed preamble for {src}: {pre}")
            total_points = int(round(pre[2]))
            xinc, xorg, yinc, yorg, yref = pre[4], pre[5], pre[7], pre[8], pre[9]

            if wav_mode == "NORM" and start is None and stop is None:
                data = self.block(":WAV:DATA?")
                raw = np.frombuffer(data, dtype=dtype).copy()
                xorg_out = xorg
            else:
                if total_points <= 0:
                    raise ScopeError(f"no waveform points available for {src} in {wav_mode} mode")
                if start is None and stop is None:
                    count = min(total_points, max(1, int(max_points)))
                    # Center window around trigger point (t = 0) when cropping deep memory
                    trig_idx = int(round(-xorg / xinc)) if xinc > 0 else total_points // 2
                    trig_idx = max(0, min(total_points - 1, trig_idx))
                    s0 = max(1, min(total_points - count + 1, trig_idx - count // 2 + 1))
                    s1 = min(total_points, s0 + count - 1)
                else:
                    s0 = max(1, int(start or 1))
                    s1 = min(total_points, int(stop if stop is not None else s0 + max_points - 1))
                    if s1 < s0:
                        raise ScopeError(f"invalid sample range: start={s0} > stop={s1}")
                    if (s1 - s0 + 1) > max_points and stop is None:
                        s1 = s0 + max_points - 1

                parts = []
                cur = s0
                while cur <= s1:
                    end = min(s1, cur + RAW_CHUNK_POINTS - 1)
                    self.write(f":WAV:STAR {cur}")
                    self.write(f":WAV:STOP {end}")
                    chunk = self.block(":WAV:DATA?")
                    parts.append(np.frombuffer(chunk, dtype=dtype))
                    cur = end + 1
                raw = np.concatenate(parts) if len(parts) > 1 else parts[0].copy()
                xorg_out = xorg + (s0 - 1) * xinc

            volts = (raw.astype(np.float64) - yorg - yref) * yinc
            return Waveform(src, volts, raw, xinc, xorg_out, bits=bits, mode=wav_mode)
        finally:
            if wav_mode != "NORM" or wav_fmt != "WORD":
                try:
                    self.write(":WAV:MODE NORM")
                    self.write(":WAV:FORM WORD")
                except ScopeError:
                    pass


def _estimate_top_base(v: np.ndarray) -> tuple[float, float, bool]:
    """Estimate pulse top and base levels via bimodal histogram; returns (top, base, is_bimodal)."""
    vmin, vmax = float(v.min()), float(v.max())
    span = vmax - vmin
    if span <= 0:
        return vmax, vmin, False
    hist, edges = np.histogram(v, bins=64, range=(vmin, vmax))
    centers = 0.5 * (edges[:-1] + edges[1:])
    mid_bin = len(hist) // 2
    low_slice = hist[:mid_bin]
    high_slice = hist[mid_bin:]
    low_idx = int(np.argmax(low_slice))
    high_idx = mid_bin + int(np.argmax(high_slice))
    # Bimodal if outer peaks hold a meaningful share relative to middle valley
    valley = float(hist[low_idx:high_idx + 1].min()) if high_idx > low_idx else 0.0
    bimodal = (
        high_idx - low_idx >= 8
        and hist[low_idx] > 0
        and hist[high_idx] > 0
        and (min(hist[low_idx], hist[high_idx]) > max(3.0, 1.5 * valley))
    )
    if bimodal:
        # Refine each mode as the weighted average of the peak bin and its immediate neighbors
        def _mode_avg(idx: int) -> float:
            lo, hi = max(0, idx - 1), min(len(hist), idx + 2)
            w = hist[lo:hi].astype(np.float64)
            return float(np.sum(w * centers[lo:hi]) / np.sum(w))
        return _mode_avg(high_idx), _mode_avg(low_idx), True
    return float(np.percentile(v, 98)), float(np.percentile(v, 2)), False


def _pulse_metrics(v: np.ndarray, xinc: float) -> dict:
    """Compute digital/switching pulse metrics (top, base, duty, widths, rise/fall times, overshoot)."""
    n = len(v)
    if n < 16 or xinc <= 0:
        return {}
    top, base, bimodal = _estimate_top_base(v)
    amp = top - base
    if amp <= 0:
        return {}

    vmax, vmin = float(v.max()), float(v.min())
    out: dict = {
        "top_v": top,
        "base_v": base,
        "amplitude_v": amp,
        "overshoot_pct": max(0.0, (vmax - top) / amp * 100.0),
        "undershoot_pct": max(0.0, (base - vmin) / amp * 100.0),
    }

    # Hysteresis crossing detector around 50% (40% / 60% thresholds)
    lo_h = base + 0.4 * amp
    hi_h = base + 0.6 * amp
    mid = base + 0.5 * amp

    # Determine initial state
    state = 0
    for val in v:
        if val >= hi_h:
            state = 1
            break
        if val <= lo_h:
            state = -1
            break
    if state == 0:
        return out

    # Track exact interpolated 50% crossing times and sample indices
    rising_t: list[float] = []
    falling_t: list[float] = []
    rising_idx: list[int] = []
    falling_idx: list[int] = []

    def _interp_crossing(i: int, level: float) -> float:
        dv = v[i] - v[i - 1]
        frac = (level - v[i - 1]) / dv if dv != 0 else 0.0
        frac = max(0.0, min(1.0, float(frac)))
        return (i - 1 + frac) * xinc

    last_mid_cross = -1
    for i in range(1, n):
        vi = v[i]
        vprev = v[i - 1]
        if (vprev < mid <= vi) or (vprev > mid >= vi):
            last_mid_cross = i
        if state == -1 and vi >= hi_h:
            idx = last_mid_cross if last_mid_cross > 0 else i
            rising_t.append(_interp_crossing(idx, mid))
            rising_idx.append(idx)
            state = 1
        elif state == 1 and vi <= lo_h:
            idx = last_mid_cross if last_mid_cross > 0 else i
            falling_t.append(_interp_crossing(idx, mid))
            falling_idx.append(idx)
            state = -1

    out["edge_count_rising"] = len(rising_t)
    out["edge_count_falling"] = len(falling_t)

    # Period, pulse widths, and duty cycle
    periods = np.diff(rising_t) if len(rising_t) >= 2 else (np.diff(falling_t) if len(falling_t) >= 2 else np.array([]))
    if len(periods) > 0:
        period = float(np.median(periods))
        out["period_s"] = period
    else:
        period = None

    pos_widths: list[float] = []
    neg_widths: list[float] = []
    events = sorted([(t, 1) for t in rising_t] + [(t, -1) for t in falling_t])
    for (t0, e0), (t1, e1) in zip(events, events[1:]):
        if e0 == 1 and e1 == -1:
            pos_widths.append(t1 - t0)
        elif e0 == -1 and e1 == 1:
            neg_widths.append(t1 - t0)
    if pos_widths:
        out["pos_width_s"] = float(np.median(pos_widths))
    if neg_widths:
        out["neg_width_s"] = float(np.median(neg_widths))
    if pos_widths and neg_widths:
        pw = out["pos_width_s"]
        nw = out["neg_width_s"]
        if pw + nw > 0:
            out["duty_cycle_pct"] = pw / (pw + nw) * 100.0
    elif period and pos_widths and period > 0:
        out["duty_cycle_pct"] = out["pos_width_s"] / period * 100.0

    # 10% - 90% rise and fall times around each edge
    l10 = base + 0.1 * amp
    l90 = base + 0.9 * amp
    search_win = max(4, int(period / xinc / 4)) if period else max(4, n // 10)
    search_win = min(search_win, 5000)

    def _edge_time(idx: int, rising: bool) -> float | None:
        lo_bound = max(1, idx - search_win)
        hi_bound = min(n - 1, idx + search_win)
        t_start = t_end = None
        if rising:
            for k in range(idx, lo_bound - 1, -1):
                if v[k - 1] <= l10 <= v[k]:
                    t_start = _interp_crossing(k, l10)
                    break
            for k in range(idx, hi_bound + 1):
                if v[k - 1] <= l90 <= v[k]:
                    t_end = _interp_crossing(k, l90)
                    break
        else:
            for k in range(idx, lo_bound - 1, -1):
                if v[k - 1] >= l90 >= v[k]:
                    t_start = _interp_crossing(k, l90)
                    break
            for k in range(idx, hi_bound + 1):
                if v[k - 1] >= l10 >= v[k]:
                    t_end = _interp_crossing(k, l10)
                    break
        if t_start is not None and t_end is not None and t_end > t_start:
            return t_end - t_start
        return None

    rise_times = [dt for idx in rising_idx[:64] if (dt := _edge_time(idx, True)) is not None]
    fall_times = [dt for idx in falling_idx[:64] if (dt := _edge_time(idx, False)) is not None]
    if rise_times:
        out["rise_time_s"] = float(np.median(rise_times))
    if fall_times:
        out["fall_time_s"] = float(np.median(fall_times))

    return out


@dataclass
class Waveform:
    source: str
    volts: np.ndarray
    raw: np.ndarray
    xinc: float
    xorg: float
    bits: int = 16
    mode: str = "NORM"

    @property
    def times(self) -> np.ndarray:
        return self.xorg + np.arange(len(self.volts)) * self.xinc

    def _estimate_frequency(self, ac: np.ndarray) -> tuple[float | None, float | None]:
        """Estimate dominant frequency (Hz) and spectral peak SNR (dB). Returns (None, snr_db) for flat/noise."""
        n = len(ac)
        if n <= 8 or self.xinc <= 0 or float(np.std(ac)) == 0.0:
            return None, None
        win_fn = np.hanning(n)
        win = ac * win_fn
        spec = np.abs(np.fft.rfft(win))
        if len(spec) < 3:
            return None, None
        k = int(np.argmax(spec[1:]) + 1)
        peak = float(spec[k])
        if peak <= 0:
            return None, None

        # Median noise floor across spectrum (excluding DC and immediate peak neighborhood)
        mask = np.ones(len(spec), dtype=bool)
        mask[0] = False
        mask[max(1, k - 3):min(len(spec), k + 4)] = False
        bg = spec[mask]
        med = float(np.median(bg)) if len(bg) > 0 else 0.0
        snr_db = float(20.0 * np.log10(peak / med)) if med > 0 else 120.0

        # Suppress bogus frequency picks on flat DC / pure white noise
        if snr_db < 10.0:
            return None, snr_db

        df = 1.0 / (n * self.xinc)
        if 0 < k < len(spec) - 1:
            a, b, c = float(spec[k - 1]), float(spec[k]), float(spec[k + 1])
            denom = a - 2.0 * b + c
            d = 0.5 * (a - c) / denom if denom else 0.0
            f_est = float((k + d) * df)
        else:
            f_est = float(k * df)

        # Memory-safe DFT peak refinement (loop avoids huge 41 x N matrix allocations on RAW records)
        tt = np.arange(n, dtype=np.float64) * self.xinc
        for span, steps in ((df, 21), (df / 20.0, 21), (df / 400.0, 21)):
            f_lo = max(df * 0.25, f_est - span)
            f_hi = f_est + span
            grid = np.linspace(f_lo, f_hi, steps)
            best_f = f_est
            best_mag = -1.0
            for fg in grid:
                mag = abs(np.dot(win, np.exp(-2j * np.pi * fg * tt)))
                if mag > best_mag:
                    best_mag = float(mag)
                    best_f = float(fg)
            f_est = best_f
        return f_est, snr_db

    def measure(self, freq_hint: float | None = None) -> dict:
        v = self.volts
        n = len(v)
        mean = float(v.mean())
        ac = v - mean
        if self.bits >= 16:
            clipped = int(np.count_nonzero((self.raw <= 255) | (self.raw >= 65280)))
        else:
            clipped = int(np.count_nonzero((self.raw == 0) | (self.raw == 255)))

        vrms_ac = float(np.sqrt((ac ** 2).mean()))
        f_est, snr_db = self._estimate_frequency(ac)
        f = freq_hint if (freq_hint is not None and freq_hint > 0) else f_est

        out: dict = {
            "source": self.source,
            "mode": self.mode,
            "bits": self.bits,
            "points": n,
            "x_increment_s": self.xinc,
            "sample_rate_hz": (1.0 / self.xinc) if self.xinc > 0 else None,
            "record_s": n * self.xinc,
            "vmax": float(v.max()),
            "vmin": float(v.min()),
            "vpp": float(v.max() - v.min()),
            "vpp_robust_2pct": float(np.percentile(v, 98) - np.percentile(v, 2)),
            "vmean": mean,
            "vrms_total": float(np.sqrt((v ** 2).mean())),
            "vrms_ac": vrms_ac,
            "crest_factor": float(np.max(np.abs(ac)) / vrms_ac) if vrms_ac > 0 else None,
            "clipped_samples": clipped,
            "frequency_hz": f_est,
            "spectral_snr_db": round(snr_db, 1) if snr_db is not None else None,
        }

        if f and f > 0:
            # Least-squares fit of DC + cos + sin at f over the whole record (no whole-period requirement)
            t = np.arange(n, dtype=np.float64) * self.xinc
            basis = np.column_stack([np.ones(n), np.cos(2 * np.pi * f * t), np.sin(2 * np.pi * f * t)])
            coef, *_ = np.linalg.lstsq(basis, v, rcond=None)
            re_c, im_c = float(coef[1]), float(coef[2])
            fund_vpp = 2.0 * float(np.hypot(re_c, im_c))
            resid_rms = float(np.sqrt(((v - basis @ coef) ** 2).mean()))
            fund_rms = fund_vpp / (2.0 * math.sqrt(2.0))
            out.update({
                "analysis_frequency_hz": float(f),
                "periods_in_record": n * self.xinc * float(f),
                "fundamental_vpp": fund_vpp,
                "fundamental_vrms": fund_rms,
                "fundamental_phase_deg": float(np.degrees(np.arctan2(-im_c, re_c))),
                "thd_n_pct": (resid_rms / fund_rms * 100.0) if fund_rms > 0 else None,
            })

        out.update(_pulse_metrics(v, self.xinc))
        return out

    def spectrum(self, top_n: int = 10, freq_hint: float | None = None, max_harmonics: int = 10) -> dict:
        """Compute calibrated Hann-windowed one-sided FFT spectrum, top peaks, harmonics, THD, noise floor, SFDR."""
        v = self.volts
        n = len(v)
        if n < 16 or self.xinc <= 0:
            raise ScopeError("waveform too short for spectrum analysis")
        ac = v - float(v.mean())
        win = np.hanning(n)
        # Coherent gain normalization: single-sided Vrms = |FFT| * sqrt(2) / sum(win)
        spec_vrms = np.abs(np.fft.rfft(ac * win)) * (math.sqrt(2.0) / float(np.sum(win)))
        spec_vrms[0] = abs(float(v.mean()))
        freqs = np.fft.rfftfreq(n, self.xinc)
        df = float(freqs[1] - freqs[0])

        # Find distinct local peaks (min 4-bin spacing to skip Hann sidelobes)
        mag = spec_vrms.copy()
        mag[0] = 0.0
        order = np.argsort(mag)[::-1]
        peaks: list[dict] = []
        taken: list[int] = []
        for idx in order:
            idx_i = int(idx)
            if mag[idx_i] <= 0:
                break
            if any(abs(idx_i - p) < 4 for p in taken):
                continue
            taken.append(idx_i)
            # Parabolic interpolation for frequency
            if 0 < idx_i < len(mag) - 1:
                a, b, c = float(mag[idx_i - 1]), float(mag[idx_i]), float(mag[idx_i + 1])
                denom = a - 2.0 * b + c
                delta = 0.5 * (a - c) / denom if denom else 0.0
                f_peak = float((idx_i + delta) * df)
            else:
                f_peak = float(freqs[idx_i])
            vrms = float(mag[idx_i])
            peaks.append({
                "frequency_hz": f_peak,
                "vrms": vrms,
                "vpp": vrms * 2.0 * math.sqrt(2.0),
                "dbv": float(20.0 * np.log10(vrms)) if vrms > 0 else None,
            })
            if len(peaks) >= top_n:
                break

        f_est, snr_db = self._estimate_frequency(ac)
        f0 = freq_hint if (freq_hint is not None and freq_hint > 0) else f_est

        # Noise floor (median of AC bins)
        ac_bins = spec_vrms[1:]
        med_vrms = float(np.median(ac_bins)) if len(ac_bins) else 0.0
        noise_floor_dbv = float(20.0 * np.log10(med_vrms)) if med_vrms > 0 else None

        # SFDR: ratio between strongest tone and next-strongest peak
        sfdr_db = None
        if len(peaks) >= 2 and peaks[0]["vrms"] > 0 and peaks[1]["vrms"] > 0:
            sfdr_db = float(20.0 * np.log10(peaks[0]["vrms"] / peaks[1]["vrms"]))

        # Harmonics via exact LSQ sine/cos projection at k * f0 (avoids spectral leakage)
        harmonics: list[dict] = []
        thd_pct = None
        if f0 and f0 > 0:
            nyquist = 0.5 / self.xinc
            t = np.arange(n, dtype=np.float64) * self.xinc
            h1_vrms = None
            harm_power = 0.0
            for h in range(1, max_harmonics + 1):
                fh = h * f0
                if fh >= nyquist * 0.98:
                    break
                basis = np.column_stack([np.ones(n), np.cos(2 * np.pi * fh * t), np.sin(2 * np.pi * fh * t)])
                coef, *_ = np.linalg.lstsq(basis, v, rcond=None)
                amp = float(np.hypot(coef[1], coef[2]))
                vrms = amp / math.sqrt(2.0)
                if h == 1:
                    h1_vrms = vrms
                else:
                    harm_power += vrms ** 2
                dbc = float(20.0 * np.log10(vrms / h1_vrms)) if (h1_vrms and h1_vrms > 0 and vrms > 0) else None
                harmonics.append({
                    "harmonic": h,
                    "frequency_hz": float(fh),
                    "vrms": vrms,
                    "dbv": float(20.0 * np.log10(vrms)) if vrms > 0 else None,
                    "dbc": round(dbc, 2) if dbc is not None else None,
                })
            if h1_vrms and h1_vrms > 0 and len(harmonics) >= 2:
                thd_pct = float(math.sqrt(harm_power) / h1_vrms * 100.0)

        # Annotate peaks with dBc relative to fundamental/top peak
        ref_vrms = harmonics[0]["vrms"] if harmonics else (peaks[0]["vrms"] if peaks else 0.0)
        if ref_vrms > 0:
            for p in peaks:
                p["dbc"] = round(float(20.0 * np.log10(p["vrms"] / ref_vrms)), 2) if p["vrms"] > 0 else None

        return {
            "source": self.source,
            "mode": self.mode,
            "bits": self.bits,
            "points": n,
            "sample_rate_hz": 1.0 / self.xinc,
            "rbw_hz": df,
            "nyquist_hz": 0.5 / self.xinc,
            "fundamental_hz": f0,
            "noise_floor_dbv": round(noise_floor_dbv, 2) if noise_floor_dbv is not None else None,
            "sfdr_db": round(sfdr_db, 2) if sfdr_db is not None else None,
            "thd_pct": round(thd_pct, 4) if thd_pct is not None else None,
            "peaks": peaks,
            "harmonics": harmonics,
        }


def compare_channels(waveforms: list[Waveform], freq_hint: float | None = None) -> tuple[dict[str, dict], dict]:
    """Measure multiple channels from one frozen acquisition with shared-frequency phase, gain, and time delay."""
    if not waveforms:
        return {}, {}

    # Pick one shared frequency so cross-channel phase differences are accurate
    shared_f = freq_hint if (freq_hint is not None and freq_hint > 0) else None
    if shared_f is None:
        for w in waveforms:
            f_est, _ = w._estimate_frequency(w.volts - float(w.volts.mean()))
            if f_est and f_est > 0:
                shared_f = f_est
                break

    per_channel = {w.source: w.measure(shared_f) for w in waveforms}
    cross: dict = {}
    if len(waveforms) < 2:
        return per_channel, cross

    ref_w = waveforms[0]
    ref_m = per_channel[ref_w.source]
    ref_phase = ref_m.get("fundamental_phase_deg")
    ref_fund = ref_m.get("fundamental_vpp")

    if shared_f and ref_phase is not None:
        phases: dict[str, float] = {}
        gains: dict[str, float] = {}
        gains_db: dict[str, float] = {}
        for w in waveforms:
            m = per_channel[w.source]
            p = m.get("fundamental_phase_deg")
            if p is not None:
                # Account for any tiny xorg difference between channels
                dt_org = w.xorg - ref_w.xorg
                p_adj = p - 360.0 * shared_f * dt_org
                phases[w.source] = (p_adj - ref_phase + 180.0) % 360.0 - 180.0
            fv = m.get("fundamental_vpp")
            if fv is not None and ref_fund and ref_fund > 0:
                g = fv / ref_fund
                gains[w.source] = g
                gains_db[w.source] = float(20.0 * np.log10(g)) if g > 0 else None
        if len(phases) >= 2:
            cross["shared_frequency_hz"] = shared_f
            cross["phase_vs_first_deg"] = phases
        if len(gains) >= 2:
            cross["gain_vs_first"] = gains
            cross["gain_vs_first_db"] = gains_db

    # Time delay via FFT cross-correlation (works for both periodic and non-periodic pulses!)
    ref_ac = ref_w.volts - float(ref_w.volts.mean())
    ref_norm = float(np.linalg.norm(ref_ac))
    if ref_norm > 0 and ref_w.xinc > 0:
        delays: dict[str, float | None] = {ref_w.source: 0.0}
        for w in waveforms[1:]:
            if len(w.volts) != len(ref_w.volts) or abs(w.xinc - ref_w.xinc) > ref_w.xinc * 1e-6:
                delays[w.source] = None
                continue
            y_ac = w.volts - float(w.volts.mean())
            y_norm = float(np.linalg.norm(y_ac))
            if y_norm == 0:
                delays[w.source] = None
                continue
            n = len(ref_ac)
            nfft = 1 << (2 * n - 1).bit_length()
            cc = np.fft.irfft(np.fft.rfft(y_ac, nfft) * np.conj(np.fft.rfft(ref_ac, nfft)), nfft)
            # Restrict lag search to [-n//2, n//2]
            half = n // 2
            cc_shift = np.concatenate([cc[-half:], cc[:half + 1]])
            k = int(np.argmax(cc_shift))
            lag = k - half
            if 0 < k < len(cc_shift) - 1:
                a, b, c = float(cc_shift[k - 1]), float(cc_shift[k]), float(cc_shift[k + 1])
                denom = a - 2.0 * b + c
                if denom:
                    lag += 0.5 * (a - c) / denom
            delays[w.source] = float(lag * ref_w.xinc + (w.xorg - ref_w.xorg))
        cross["delay_vs_first_s"] = delays

    return per_channel, cross
