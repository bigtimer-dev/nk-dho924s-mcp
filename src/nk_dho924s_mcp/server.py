"""MCP server for the NK TECHNOLOGIES DHO924S oscilloscope firmware (modded Rigol DHO800/900) over LAN SCPI."""

from __future__ import annotations

import csv
import json
import os
import tempfile
import time
from typing import Literal

from mcp.server.fastmcp import FastMCP, Image

from .analyze import decode_i2c, decode_spi, decode_uart, find_events as analyze_find_events
from .scope import Scope, ScopeError, compare_channels, is_query

mcp = FastMCP(
    "nk-dho924s",
    instructions=(
        "Controls an NK TECHNOLOGIES DHO924S oscilloscope (modded Rigol DHO800/900, 4 channels, 12-bit) over LAN SCPI. "
        "Use `screenshot` to see the screen, `status` for settings, `measure` for waveform metrics (12-bit WORD, "
        "sine + pulse/timing + cross-channel phase/gain/delay), `spectrum` for calibrated FFT/harmonics, "
        "`decode_serial` for local UART/I2C/SPI decoding, `find_events` for glitch/spike hunting, `fit_channel` "
        "to vertically auto-range one channel safely, and `get_waveform` for single- or multi-channel CSV exports "
        "(NORM screen record or RAW deep memory at full sample rate). The firmware's own :MEAS:ITEM? and "
        ":CURS:MAN:YDEL? queries crash its SCPI server and are blocked. Changing settings affects the user's bench: "
        "say what you change, and use `setup_snapshot` or restore settings you changed temporarily."
    ),
)

_scope: Scope | None = None
Chan = Literal[1, 2, 3, 4]


def scope() -> Scope:
    global _scope
    if _scope is None:
        _scope = Scope()
    return _scope


def _err(e: Exception) -> str:
    return f"error: {e}"


def _with_frozen(s: Scope, should_stop: bool, fn):
    """Run fn() with acquisition temporarily stopped if should_stop is True, always resuming if it was running."""
    was = s.query(":TRIG:STAT?") if should_stop else None
    stopped = False
    try:
        if should_stop and was != "STOP":
            s.write(":STOP")
            time.sleep(0.1)
            stopped = True
        return fn()
    finally:
        if stopped and was != "STOP":
            try:
                s.write(":RUN")
                time.sleep(0.25)
            except ScopeError:
                pass


@mcp.tool()
def status(channels: list[int] | None = None) -> str:
    """Identity plus acquisition, timebase, trigger, display, and channel settings (default: all 4 channels)."""
    s = scope()
    try:
        out = {
            "idn": s.idn(),
            "acquisition": s.acquisition_state(),
            "timebase": s.timebase_state(),
            "trigger": s.trigger_state(),
            "display": s.display_state(),
            "channels": {ch: s.channel_state(ch) for ch in (channels or [1, 2, 3, 4])},
        }
        return json.dumps(out, indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def screenshot(save_path: str | None = None) -> Image:
    """Capture the scope screen as a PNG image (1024x600). Optionally also writes the PNG to `save_path`."""
    data = scope().screenshot_png()
    if save_path:
        out = os.path.expanduser(save_path)
        parent = os.path.dirname(out)
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(out, "wb") as fh:
            fh.write(data)
    return Image(data=data, format="png")


@mcp.tool()
def fit_channel(channel: Chan, target_divs: float = 5.5) -> str:
    """Surgically auto-range ONE channel's V/div and offset so its signal fills ~target_divs (default 5.5 of 8)
    without changing timebase, trigger, or other channels (unlike scope autoscale)."""
    s = scope()
    try:
        return json.dumps(s.fit_channel(channel, target_divs=target_divs), indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def set_channel(
    channel: Chan,
    display: bool | None = None,
    scale_v_div: float | None = None,
    offset_v: float | None = None,
    coupling: Literal["DC", "AC", "GND"] | None = None,
    probe: float | None = None,
    invert: bool | None = None,
    unit: Literal["VOLT", "WATT", "AMP", "UNKN"] | None = None,
    label: str | None = None,
    label_show: bool | None = None,
    deskew_s: float | None = None,
    vernier: bool | None = None,
) -> str:
    """Change channel settings; only the given ones are changed. Returns the new channel state."""
    s = scope()
    try:
        s.set_channel(
            channel,
            display=display,
            scale=scale_v_div,
            offset=offset_v,
            coupling=coupling,
            probe=probe,
            invert=invert,
            unit=unit,
            label=label,
            label_show=label_show,
            deskew_s=deskew_s,
            vernier=vernier,
        )
        return json.dumps(s.channel_state(channel), indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def set_timebase(
    scale_s_div: float | None = None,
    offset_s: float | None = None,
    mode: Literal["MAIN", "XY", "ROLL"] | None = None,
    delay_enable: bool | None = None,
    delay_scale_s_div: float | None = None,
    delay_offset_s: float | None = None,
) -> str:
    """Set horizontal scale (s/div), trigger offset (s), mode (MAIN/XY/ROLL), and/or delayed zoom window."""
    s = scope()
    try:
        s.set_timebase(
            scale_s_div=scale_s_div,
            offset_s=offset_s,
            mode=mode,
            delay_enable=delay_enable,
            delay_scale_s_div=delay_scale_s_div,
            delay_offset_s=delay_offset_s,
        )
        return json.dumps(s.timebase_state(), indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def set_acquisition(
    acq_type: Literal["NORM", "PEAK", "AVER", "HRES"] | None = None,
    averages: int | None = None,
    memory_depth: str | int | None = None,
    antialias: bool | None = None,
) -> str:
    """Configure acquisition mode (NORM/PEAK/AVER/HRES), average count (2..65536), memory depth ('AUTO' or points),
    and antialias. Returns the new acquisition state."""
    s = scope()
    try:
        s.set_acquisition(acq_type=acq_type, averages=averages, memory_depth=memory_depth, antialias=antialias)
        return json.dumps(s.acquisition_state(), indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def set_trigger(
    mode: Literal["EDGE", "PULS", "SLOP", "RUNT", "TIM"] | None = None,
    source: Literal["CHAN1", "CHAN2", "CHAN3", "CHAN4", "EXT", "ACL"] | None = None,
    level_v: float | None = None,
    slope: Literal["POS", "NEG", "RFAL"] | None = None,
    sweep: Literal["AUTO", "NORM", "SING"] | None = None,
    holdoff_s: float | None = None,
    coupling: Literal["DC", "AC", "LFR", "HFR"] | None = None,
    noise_reject: bool | None = None,
    polarity: Literal["POS", "NEG"] | None = None,
    when: str | None = None,
    width_s: float | None = None,
    upper_width_s: float | None = None,
    lower_width_s: float | None = None,
    level_b_v: float | None = None,
    time_s: float | None = None,
) -> str:
    """Configure trigger settings without clobbering the current trigger mode unless `mode` is specified.
    Supports EDGE, PULS (pulse width), SLOP (slope), RUNT, and TIM (timeout), plus holdoff, coupling, noise reject."""
    s = scope()
    try:
        s.set_trigger(
            mode=mode,
            source=source,
            level_v=level_v,
            slope=slope,
            sweep=sweep,
            holdoff_s=holdoff_s,
            coupling=coupling,
            noise_reject=noise_reject,
            polarity=polarity,
            when=when,
            width_s=width_s,
            upper_width_s=upper_width_s,
            lower_width_s=lower_width_s,
            level_b_v=level_b_v,
            time_s=time_s,
        )
        return json.dumps(s.trigger_state(), indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def set_display(
    persistence: str | None = None,
    display_type: Literal["VECT", "DOTS"] | None = None,
    waveform_brightness: int | None = None,
    grid: Literal["FULL", "HALF", "NONE"] | None = None,
    grid_brightness: int | None = None,
    color_grade: bool | None = None,
) -> str:
    """Configure display settings: persistence/grading time ('MIN', '0.1', '0.2', '0.5', '1', '2', '5', '10', 'INF'),
    vectors/dots, waveform & grid brightness (0-100), grid style, and color grading."""
    s = scope()
    try:
        s.set_display(
            persistence=persistence,
            display_type=display_type,
            waveform_brightness=waveform_brightness,
            grid=grid,
            grid_brightness=grid_brightness,
            color_grade=color_grade,
        )
        return json.dumps(s.display_state(), indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def acquire(
    action: Literal["run", "stop", "single", "force", "autoscale", "clear"],
    wait_timeout_s: float = 0.0,
) -> str:
    """Run/stop/single acquisition, force a trigger, autoscale (changes many settings!), or clear the display.
    When action='single' and wait_timeout_s > 0, waits up to wait_timeout_s seconds for the trigger to fire (STOP)."""
    cmd = {
        "run": ":RUN",
        "stop": ":STOP",
        "single": ":SING",
        "force": ":TFOR",
        "autoscale": ":AUT",
        "clear": ":CLE",
    }[action]
    s = scope()
    try:
        if action == "single" and wait_timeout_s > 0:
            res = s.wait_trigger(timeout_s=wait_timeout_s, arm_single=True)
            res["done"] = cmd
            return json.dumps(res, indent=1)
        s.write(cmd)
        if action == "autoscale":
            time.sleep(3)
        return json.dumps({"done": cmd, "trigger_status": s.query(":TRIG:STAT?")}, indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def measure(
    channels: list[int],
    frequency_hint_hz: float | None = None,
    stop_first: bool = True,
    mode: Literal["norm", "raw"] = "norm",
    max_points: int = 100_000,
) -> str:
    """Measure one or more enabled channels in 12-bit WORD resolution from one frozen acquisition.
    Returns Vpp, robust Vpp, min/max/mean, RMS, crest factor, frequency, fundamental amplitude/phase, THD+N,
    digital/pulse metrics (top/base, overshoot/undershoot, duty cycle, pulse widths, period, 10-90% rise/fall time),
    clipping, and cross-channel phase/gain(dB)/time-delay when multiple channels are given.
    Use mode='raw' for full-sample-rate deep memory (automatically freezes and resumes acquisition)."""
    s = scope()
    wav_mode = mode.upper()
    freeze = stop_first or wav_mode == "RAW"
    try:
        def _capture():
            return [s.waveform(f"CHAN{ch}", mode=wav_mode, max_points=max_points) for ch in channels]

        waveforms = _with_frozen(s, freeze, _capture)
        per_ch, cross = compare_channels(waveforms, freq_hint=frequency_hint_hz)
        out: dict = dict(per_ch)
        out.update(cross)
        return json.dumps(out, indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def spectrum(
    channel: Chan,
    top_n: int = 10,
    frequency_hint_hz: float | None = None,
    mode: Literal["norm", "raw"] = "norm",
    max_points: int = 100_000,
    stop_first: bool = True,
) -> str:
    """Compute calibrated Hann-windowed FFT spectrum for a channel: top spectral peaks (Hz, Vrms, Vpp, dBV, dBc),
    harmonics H1..H10, pure THD (%), noise floor (dBV), and SFDR (dB). Use mode='raw' for high frequency resolution."""
    s = scope()
    wav_mode = mode.upper()
    freeze = stop_first or wav_mode == "RAW"
    try:
        w = _with_frozen(s, freeze, lambda: s.waveform(f"CHAN{channel}", mode=wav_mode, max_points=max_points))
        return json.dumps(w.spectrum(top_n=top_n, freq_hint=frequency_hint_hz), indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def get_waveform(
    channel: Chan | None = None,
    channels: list[int] | None = None,
    mode: Literal["norm", "raw"] = "norm",
    max_points: int = 100_000,
    start: int | None = None,
    stop: int | None = None,
    save_csv: bool = True,
    max_points_inline: int = 0,
    stop_first: bool = True,
) -> str:
    """Download 12-bit WORD waveform(s) for one channel (`channel=1`) or multiple channels (`channels=[1, 2]`).
    mode='norm' (~1000 screen points) or mode='raw' (full-rate deep memory, centered on trigger if start/stop omitted).
    Saves a time-aligned CSV to a temp file and returns its path plus measurements."""
    ch_list = list(channels) if channels else ([channel] if channel is not None else [])
    if not ch_list:
        return "error: specify `channel` or `channels`"

    s = scope()
    wav_mode = mode.upper()
    freeze = stop_first or wav_mode == "RAW" or len(ch_list) > 1
    try:
        def _capture():
            return [
                s.waveform(f"CHAN{ch}", mode=wav_mode, start=start, stop=stop, max_points=max_points)
                for ch in ch_list
            ]

        waveforms = _with_frozen(s, freeze, _capture)
        per_ch, cross = compare_channels(waveforms)
        out: dict = {}
        if len(waveforms) == 1:
            out["measure"] = per_ch[waveforms[0].source]
        else:
            out["measure"] = per_ch
            out.update(cross)

        if save_csv:
            tag = "_".join(f"ch{ch}" for ch in ch_list)
            fd, path = tempfile.mkstemp(prefix=f"dho_{tag}_{mode}_", suffix=".csv")
            n_rows = min(len(w.volts) for w in waveforms)
            times = waveforms[0].times[:n_rows]
            with os.fdopen(fd, "w", newline="") as fh:
                wr = csv.writer(fh)
                if len(waveforms) == 1:
                    wr.writerow(["time_s", "volts"])
                    for t, v in zip(times, waveforms[0].volts[:n_rows]):
                        wr.writerow([f"{t:.12e}", f"{v:.6e}"])
                else:
                    wr.writerow(["time_s"] + [f"ch{ch}_v" for ch in ch_list])
                    cols = [w.volts[:n_rows] for w in waveforms]
                    for i in range(n_rows):
                        wr.writerow([f"{times[i]:.12e}"] + [f"{c[i]:.6e}" for c in cols])
            out["csv"] = path
            out["rows"] = n_rows

        if max_points_inline:
            n_rows = min(len(w.volts) for w in waveforms)
            step = max(1, n_rows // max_points_inline)
            times = waveforms[0].times[:n_rows:step]
            if len(waveforms) == 1:
                out["points"] = [[float(t), float(v)] for t, v in zip(times, waveforms[0].volts[:n_rows:step])]
            else:
                cols = [w.volts[:n_rows:step] for w in waveforms]
                out["points"] = [[float(times[i])] + [float(c[i]) for c in cols] for i in range(len(times))]

        return json.dumps(out, indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def decode_serial(
    protocol: Literal["uart", "i2c", "spi"],
    mode: Literal["norm", "raw"] = "raw",
    max_points: int = 250_000,
    stop_first: bool = True,
    # UART parameters
    channel: Chan | None = None,
    baud: float | None = None,
    data_bits: int = 8,
    parity: Literal["N", "E", "O"] = "N",
    stop_bits: float = 1.0,
    idle_high: bool = True,
    # I2C parameters
    scl_channel: Chan | None = None,
    sda_channel: Chan | None = None,
    # SPI parameters
    clk_channel: Chan | None = None,
    mosi_channel: Chan | None = None,
    miso_channel: Chan | None = None,
    cs_channel: Chan | None = None,
    cpol: Literal[0, 1] = 0,
    cpha: Literal[0, 1] = 0,
    bits_per_word: int = 8,
    bit_order: Literal["MSB", "LSB"] = "MSB",
    cs_active_low: bool = True,
    # Common threshold / limit
    threshold_v: float | None = None,
    max_items: int = 256,
) -> str:
    """Decode UART, I2C, or SPI serial traffic locally from downloaded 12-bit waveforms (default mode='raw' for
    full sample rate, automatically freezes and resumes acquisition). Thresholds auto-detect if omitted.
    - UART: pass `channel` (auto-bauds if `baud` omitted).
    - I2C: pass `scl_channel` and `sda_channel`.
    - SPI: pass `clk_channel` plus `mosi_channel` and/or `miso_channel` (optional `cs_channel`)."""
    s = scope()
    wav_mode = mode.upper()
    freeze = stop_first or wav_mode == "RAW"
    try:
        if protocol == "uart":
            if channel is None:
                return "error: UART decode requires `channel`"
            w = _with_frozen(s, freeze, lambda: s.waveform(f"CHAN{channel}", mode=wav_mode, max_points=max_points))
            res = decode_uart(
                w,
                baud=baud,
                data_bits=data_bits,
                parity=parity,
                stop_bits=stop_bits,
                idle_high=idle_high,
                threshold_v=threshold_v,
                max_bytes=max_items,
            )
            return json.dumps(res, indent=1)

        if protocol == "i2c":
            if scl_channel is None or sda_channel is None:
                return "error: I2C decode requires `scl_channel` and `sda_channel`"
            w_scl, w_sda = _with_frozen(
                s,
                freeze,
                lambda: (
                    s.waveform(f"CHAN{scl_channel}", mode=wav_mode, max_points=max_points),
                    s.waveform(f"CHAN{sda_channel}", mode=wav_mode, max_points=max_points),
                ),
            )
            res = decode_i2c(
                w_scl,
                w_sda,
                threshold_scl_v=threshold_v,
                threshold_sda_v=threshold_v,
                max_transactions=max_items,
            )
            return json.dumps(res, indent=1)

        if protocol == "spi":
            if clk_channel is None or (mosi_channel is None and miso_channel is None):
                return "error: SPI decode requires `clk_channel` and at least one of `mosi_channel` or `miso_channel`"

            def _cap_spi():
                w_clk = s.waveform(f"CHAN{clk_channel}", mode=wav_mode, max_points=max_points)
                w_mosi = s.waveform(f"CHAN{mosi_channel}", mode=wav_mode, max_points=max_points) if mosi_channel else None
                w_miso = s.waveform(f"CHAN{miso_channel}", mode=wav_mode, max_points=max_points) if miso_channel else None
                w_cs = s.waveform(f"CHAN{cs_channel}", mode=wav_mode, max_points=max_points) if cs_channel else None
                return w_clk, w_mosi, w_miso, w_cs

            w_clk, w_mosi, w_miso, w_cs = _with_frozen(s, freeze, _cap_spi)
            res = decode_spi(
                w_clk,
                w_mosi=w_mosi,
                w_miso=w_miso,
                w_cs=w_cs,
                cpol=cpol,
                cpha=cpha,
                bits_per_word=bits_per_word,
                bit_order=bit_order,
                cs_active_low=cs_active_low,
                threshold_v=threshold_v,
                max_words=max_items,
            )
            return json.dumps(res, indent=1)

        return f"error: unsupported protocol {protocol!r}"
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def find_events(
    channel: Chan,
    kind: Literal["threshold", "glitch", "outlier"] = "outlier",
    above_v: float | None = None,
    below_v: float | None = None,
    min_width_s: float | None = None,
    max_width_s: float | None = None,
    sigma: float = 4.0,
    mode: Literal["norm", "raw"] = "raw",
    max_points: int = 250_000,
    max_events: int = 50,
    stop_first: bool = True,
) -> str:
    """Hunt for voltage spikes, dropouts, threshold crossings, or narrow glitches/runts in a waveform (default
    mode='raw' deep memory). Returns timestamps, durations, and peak voltages of matching events."""
    s = scope()
    wav_mode = mode.upper()
    freeze = stop_first or wav_mode == "RAW"
    try:
        w = _with_frozen(s, freeze, lambda: s.waveform(f"CHAN{channel}", mode=wav_mode, max_points=max_points))
        res = analyze_find_events(
            w,
            kind=kind,
            above_v=above_v,
            below_v=below_v,
            min_width_s=min_width_s,
            max_width_s=max_width_s,
            sigma=sigma,
            max_events=max_events,
        )
        return json.dumps(res, indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def dvm_counter(
    tool: Literal["dvm", "counter"] = "dvm",
    channel: Chan | None = None,
    mode: str | None = None,
    keep_enabled: bool = False,
) -> str:
    """Read the scope's hardware DVM (mode: ACRM/DC/DCRM) or hardware frequency counter (mode: FREQ/PER/TOT).
    Temporarily enables the instrument if it was off, then restores it unless keep_enabled=True."""
    s = scope()
    try:
        if tool == "dvm":
            res = s.dvm_read(channel=channel, mode=mode, keep_enabled=keep_enabled)
        else:
            res = s.counter_read(channel=channel, mode=mode, keep_enabled=keep_enabled)
        return json.dumps(res, indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def cursors(
    mode: Literal["OFF", "MAN", "TRAC", "XY"] | None = None,
    cursor_type: Literal["X", "Y", "XY", "TIME", "AMPL"] | None = None,
    source: Literal["CHAN1", "CHAN2", "CHAN3", "CHAN4", "MATH1", "MATH2", "MATH3", "MATH4"] | None = None,
    x1_s: float | None = None,
    x2_s: float | None = None,
    y1_v: float | None = None,
    y2_v: float | None = None,
) -> str:
    """Read or set on-screen manual cursors (X1/X2 in seconds, Y1/Y2 in volts) and return deltas (dx, 1/|dx|, dy).
    Computes deltas locally so the firmware's crashing :CURS:MAN:YDEL? query is never sent."""
    s = scope()
    try:
        if any(v is not None for v in (mode, cursor_type, source, x1_s, x2_s, y1_v, y2_v)):
            s.set_cursors(
                mode=mode,
                cursor_type=cursor_type,
                source=source,
                x1_s=x1_s,
                x2_s=x2_s,
                y1_v=y1_v,
                y2_v=y2_v,
            )
        return json.dumps(s.cursors_state(), indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def setup_snapshot(action: Literal["save", "load"], path: str | None = None) -> str:
    """Save or restore the entire oscilloscope configuration atomically via :SYST:SET? / :SYST:SET.
    For action='save', writes a binary snapshot (temp file if path omitted) and returns its path.
    For action='load', restores the snapshot from `path`."""
    s = scope()
    try:
        if action == "save":
            blob = s.save_setup()
            if path is None:
                fd, out_path = tempfile.mkstemp(prefix="dho_setup_", suffix=".bin")
                with os.fdopen(fd, "wb") as fh:
                    fh.write(blob)
            else:
                out_path = os.path.expanduser(path)
                with open(out_path, "wb") as fh:
                    fh.write(blob)
            return json.dumps({"action": "save", "path": out_path, "bytes": len(blob)}, indent=1)
        if not path:
            return "error: `path` is required for action='load'"
        in_path = os.path.expanduser(path)
        with open(in_path, "rb") as fh:
            blob = fh.read()
        s.load_setup(blob)
        return json.dumps({"action": "load", "path": in_path, "bytes": len(blob), "status": "restored"}, indent=1)
    except (ScopeError, OSError) as e:
        return _err(e)


@mcp.tool()
def awg(
    output: bool | None = None,
    function: Literal["SIN", "SQU", "RAMP", "PULS", "NOIS", "DC", "ARB"] | None = None,
    frequency_hz: float | None = None,
    amplitude_vpp: float | None = None,
    offset_v: float | None = None,
    phase_deg: float | None = None,
    square_duty_pct: float | None = None,
    ramp_symmetry_pct: float | None = None,
) -> str:
    """Read or configure the built-in DHO924S AWG (:SOUR:*). Only supplied fields are modified."""
    s = scope()
    try:
        if any(
            v is not None
            for v in (output, function, frequency_hz, amplitude_vpp, offset_v, phase_deg, square_duty_pct, ramp_symmetry_pct)
        ):
            s.set_awg(
                output=output,
                function=function,
                frequency_hz=frequency_hz,
                amplitude_vpp=amplitude_vpp,
                offset_v=offset_v,
                phase_deg=phase_deg,
                square_duty_pct=square_duty_pct,
                ramp_symmetry_pct=ramp_symmetry_pct,
            )
        return json.dumps(s.awg_state(), indent=1)
    except ScopeError as e:
        return _err(e)


@mcp.tool()
def scpi(command: str) -> str:
    """Send a raw SCPI command. Queries (including those with arguments after '?') return the answer; writes return
    'ok' plus :SYST:ERR?. Known crashing queries (:MEAS:ITEM?, :CURS:MAN:YDEL?) are blocked."""
    s = scope()
    try:
        if is_query(command):
            return s.query(command)
        s.write(command)
        err = s.query(":SYST:ERR?")
        return f"ok ({err})"
    except ScopeError as e:
        return _err(e)


def main() -> None:
    mcp.run()


if __name__ == "__main__":
    main()
