"""Local waveform analysis tools: UART/I2C/SPI protocol decoding and glitch/anomaly event search.

Operates directly on downloaded 12-bit WORD waveforms (NORM or full-rate deep-memory RAW) without
touching the oscilloscope's decoder UI or risky SCPI queries.
"""

from __future__ import annotations

import numpy as np

from .scope import ScopeError, Waveform, _estimate_top_base

STANDARD_BAUDS = (
    300, 600, 1200, 2400, 4800, 9600, 14400, 19200, 28800, 38400,
    57600, 74880, 115200, 230400, 250000, 460800, 500000, 921600,
    1000000, 1500000, 2000000, 3000000, 4000000,
)


def _digitize(w: Waveform, threshold_v: float | None = None) -> tuple[np.ndarray, float]:
    """Convert an analog Waveform into a 0/1 uint8 logic array using hysteresis around threshold_v."""
    v = w.volts
    n = len(v)
    if n < 2:
        raise ScopeError(f"{w.source} waveform is too short ({n} samples)")
    top, base, _ = _estimate_top_base(v)
    amp = max(top - base, float(v.max() - v.min()))
    if threshold_v is None:
        thr = 0.5 * (top + base)
        hyst = max(0.05 * amp, 1e-6)
    else:
        thr = float(threshold_v)
        hyst = max(0.02 * amp, 1e-6)

    lo = thr - hyst
    hi = thr + hyst
    bits = np.empty(n, dtype=np.uint8)
    state = 1 if v[0] >= thr else 0
    bits[0] = state

    # Vectorized hysteresis: find points definitively above hi or below lo, forward-fill ambiguous middle band
    high_mask = v >= hi
    low_mask = v <= lo
    known = high_mask | low_mask
    if not np.any(known):
        bits[:] = state
        return bits, thr

    # Build index of most recent known sample for every position
    idx = np.where(known, np.arange(n), 0)
    np.maximum.accumulate(idx, out=idx)
    vals = np.where(high_mask, 1, 0).astype(np.uint8)
    bits = vals[idx]
    if not known[0]:
        first_known = int(np.argmax(known))
        bits[:first_known] = state
    return bits, thr


def _snap_baud(raw_baud: float) -> float:
    for std in STANDARD_BAUDS:
        if abs(raw_baud - std) / std <= 0.08:
            return float(std)
    return round(raw_baud, 1)


def decode_uart(
    w: Waveform,
    *,
    baud: float | None = None,
    data_bits: int = 8,
    parity: str = "N",
    stop_bits: float = 1.0,
    idle_high: bool = True,
    threshold_v: float | None = None,
    max_bytes: int = 256,
) -> dict:
    """Decode asynchronous UART serial frames from a waveform (with optional auto-baud)."""
    if data_bits < 5 or data_bits > 9:
        raise ScopeError(f"unsupported UART data_bits={data_bits} (expected 5..9)")
    par = parity.upper()
    if par not in ("N", "E", "O"):
        raise ScopeError(f"unsupported UART parity={parity!r} (expected N/E/O)")

    bits, thr = _digitize(w, threshold_v)
    if not idle_high:
        bits = 1 - bits

    edges = np.flatnonzero(bits[1:] != bits[:-1]) + 1
    baud_auto = False
    if baud is None:
        if len(edges) < 2:
            return {
                "protocol": "UART",
                "source": w.source,
                "threshold_v": thr,
                "baud_hz": None,
                "baud_auto": True,
                "byte_count": 0,
                "frames": [],
                "note": "fewer than 2 logic transitions found; check threshold or capture window",
            }
        widths = np.diff(edges)
        # Filter out 1-sample noise spikes if we have longer runs
        min_w = 2 if np.any(widths >= 3) else 1
        valid_w = widths[widths >= min_w]
        if len(valid_w) == 0:
            valid_w = widths
        # Shortest common pulse width corresponds to 1 bit period
        bit_samples = float(np.percentile(valid_w, 5))
        if bit_samples <= 0 or w.xinc <= 0:
            raise ScopeError("unable to estimate baud rate from waveform")
        baud = _snap_baud(1.0 / (bit_samples * w.xinc))
        baud_auto = True

    spb = 1.0 / (baud * w.xinc)
    if spb < 1.5:
        raise ScopeError(
            f"sample rate ({1/w.xinc:.3g} Hz) too low for {baud:g} baud ({spb:.2f} samples/bit; use mode='raw')"
        )

    n = len(bits)
    has_par = par in ("E", "O")
    total_bits = 1 + data_bits + (1 if has_par else 0) + stop_bits
    frames: list[dict] = []
    framing_errors = 0
    parity_errors = 0

    i = 1
    while i < n and len(frames) < max_bytes:
        # Look for start bit: falling edge 1 -> 0
        if bits[i - 1] == 1 and bits[i] == 0:
            start_idx = i
            # Verify start bit center is still 0
            start_mid = int(round(start_idx + 0.5 * spb))
            if start_mid >= n:
                break
            if bits[start_mid] != 0:
                i += 1
                continue
            end_sample = int(round(start_idx + (total_bits - 0.5) * spb))
            if end_sample >= n:
                break

            val = 0
            ones = 0
            for b in range(data_bits):
                s_idx = int(round(start_idx + (1.5 + b) * spb))
                bit = int(bits[s_idx])
                val |= bit << b
                ones += bit

            p_err = False
            if has_par:
                p_idx = int(round(start_idx + (1.5 + data_bits) * spb))
                p_bit = int(bits[p_idx])
                expected = (ones % 2) if par == "E" else (1 - (ones % 2))
                p_err = p_bit != expected
                if p_err:
                    parity_errors += 1

            stop_offset = 1.5 + data_bits + (1 if has_par else 0)
            stop_idx = int(round(start_idx + stop_offset * spb))
            f_err = int(bits[stop_idx]) != 1
            if f_err:
                framing_errors += 1

            ch = chr(val) if 32 <= val <= 126 else "."
            frame: dict = {
                "time_s": float(w.xorg + start_idx * w.xinc),
                "byte": val,
                "hex": f"{val:02X}",
                "char": ch,
            }
            if f_err:
                frame["framing_error"] = True
            if p_err:
                frame["parity_error"] = True
            frames.append(frame)

            # Advance into the stop bit so next loop finds the next falling start edge
            i = max(start_idx + 1, int(round(start_idx + (total_bits - 0.25) * spb)))
        else:
            i += 1

    return {
        "protocol": "UART",
        "source": w.source,
        "threshold_v": thr,
        "baud_hz": baud,
        "baud_auto": baud_auto,
        "samples_per_bit": round(spb, 2),
        "config": f"{data_bits}{par}{int(stop_bits) if stop_bits == int(stop_bits) else stop_bits}",
        "byte_count": len(frames),
        "framing_errors": framing_errors,
        "parity_errors": parity_errors,
        "hex": " ".join(f["hex"] for f in frames),
        "ascii": "".join(f["char"] for f in frames),
        "frames": frames,
    }


def decode_i2c(
    w_scl: Waveform,
    w_sda: Waveform,
    *,
    threshold_scl_v: float | None = None,
    threshold_sda_v: float | None = None,
    max_transactions: int = 64,
) -> dict:
    """Decode I2C START/STOP/Address/R-W/ACK-NACK/Data transactions from aligned SCL and SDA waveforms."""
    if abs(w_scl.xinc - w_sda.xinc) > max(w_scl.xinc, w_sda.xinc) * 1e-5:
        raise ScopeError("SCL and SDA waveforms have mismatched sample rates")
    scl, thr_scl = _digitize(w_scl, threshold_scl_v)
    sda, thr_sda = _digitize(w_sda, threshold_sda_v)
    n = min(len(scl), len(sda))
    scl, sda = scl[:n], sda[:n]

    # Only visit indices where either SCL or SDA changes (fast even on 250k+ samples)
    chg = np.flatnonzero((scl[1:] != scl[:-1]) | (sda[1:] != sda[:-1])) + 1

    transactions: list[dict] = []
    cur: dict | None = None
    bit_buf = 0
    bit_cnt = 0

    def _finish(stopped: bool) -> None:
        nonlocal cur
        if cur is not None:
            cur["stopped"] = stopped
            cur["data_hex"] = " ".join(f"{b:02X}" for b in cur["bytes"])
            transactions.append(cur)
            cur = None

    for idx in chg:
        i = int(idx)
        s0, s1 = int(scl[i - 1]), int(scl[i])
        d0, d1 = int(sda[i - 1]), int(sda[i])

        # START or Repeated START: SCL stays high while SDA falls
        if s0 == 1 and s1 == 1 and d0 == 1 and d1 == 0:
            rep = cur is not None
            if rep:
                _finish(stopped=False)
                if len(transactions) >= max_transactions:
                    break
            cur = {
                "time_s": float(w_scl.xorg + i * w_scl.xinc),
                "repeated_start": rep,
                "address_7bit": None,
                "address_hex": None,
                "rw": None,
                "addr_ack": None,
                "bytes": [],
                "nacks": [],
            }
            bit_buf = 0
            bit_cnt = 0
            continue

        # STOP: SCL stays high while SDA rises
        if s0 == 1 and s1 == 1 and d0 == 0 and d1 == 1:
            _finish(stopped=True)
            if len(transactions) >= max_transactions:
                break
            bit_buf = 0
            bit_cnt = 0
            continue

        # Data/ACK sampled on SCL rising edge while inside a transaction
        if cur is not None and s0 == 0 and s1 == 1:
            if bit_cnt < 8:
                bit_buf = (bit_buf << 1) | d1
                bit_cnt += 1
            else:
                ack = (d1 == 0)
                if cur["address_7bit"] is None:
                    cur["address_7bit"] = bit_buf >> 1
                    cur["address_hex"] = f"0x{bit_buf >> 1:02X}"
                    cur["rw"] = "R" if (bit_buf & 1) else "W"
                    cur["addr_ack"] = ack
                else:
                    cur["bytes"].append(bit_buf)
                    if not ack:
                        cur["nacks"].append(len(cur["bytes"]) - 1)
                bit_buf = 0
                bit_cnt = 0

    if cur is not None and len(transactions) < max_transactions:
        _finish(stopped=False)

    return {
        "protocol": "I2C",
        "scl_source": w_scl.source,
        "sda_source": w_sda.source,
        "threshold_scl_v": thr_scl,
        "threshold_sda_v": thr_sda,
        "transaction_count": len(transactions),
        "transactions": transactions,
    }


def decode_spi(
    w_clk: Waveform,
    *,
    w_mosi: Waveform | None = None,
    w_miso: Waveform | None = None,
    w_cs: Waveform | None = None,
    cpol: int = 0,
    cpha: int = 0,
    bits_per_word: int = 8,
    bit_order: str = "MSB",
    cs_active_low: bool = True,
    threshold_v: float | None = None,
    max_words: int = 256,
) -> dict:
    """Decode SPI MOSI/MISO transfers from aligned CLK (+ optional MOSI, MISO, CS) waveforms."""
    if w_mosi is None and w_miso is None:
        raise ScopeError("SPI decode requires at least one of MOSI or MISO")
    if cpol not in (0, 1) or cpha not in (0, 1):
        raise ScopeError("cpol and cpha must be 0 or 1")
    order = bit_order.upper()
    if order not in ("MSB", "LSB"):
        raise ScopeError("bit_order must be 'MSB' or 'LSB'")

    clk, thr_clk = _digitize(w_clk, threshold_v)
    n = len(clk)
    mosi = miso = cs = None
    thresholds = {w_clk.source: thr_clk}

    if w_mosi is not None:
        mosi, t = _digitize(w_mosi, threshold_v)
        thresholds[w_mosi.source] = t
        n = min(n, len(mosi))
    if w_miso is not None:
        miso, t = _digitize(w_miso, threshold_v)
        thresholds[w_miso.source] = t
        n = min(n, len(miso))
    if w_cs is not None:
        cs, t = _digitize(w_cs, threshold_v)
        thresholds[w_cs.source] = t
        n = min(n, len(cs))

    clk = clk[:n]
    if mosi is not None:
        mosi = mosi[:n]
    if miso is not None:
        miso = miso[:n]
    if cs is not None:
        cs = cs[:n]

    sample_rising = (cpol == cpha)
    if sample_rising:
        sample_edges = np.flatnonzero((clk[:-1] == 0) & (clk[1:] == 1)) + 1
    else:
        sample_edges = np.flatnonzero((clk[:-1] == 1) & (clk[1:] == 0)) + 1

    # Split into CS-active spans if CS is provided, else one continuous span
    spans: list[tuple[int, int]] = []
    if cs is not None:
        active = (cs == 0) if cs_active_low else (cs == 1)
        padded = np.concatenate([[False], active, [False]])
        starts = np.flatnonzero(~padded[:-1] & padded[1:])
        ends = np.flatnonzero(padded[:-1] & ~padded[1:])
        spans = [(int(s), int(e)) for s, e in zip(starts, ends)]
    else:
        spans = [(0, n)]

    hex_w = max(2, (bits_per_word + 3) // 4)
    transactions: list[dict] = []
    total_words = 0

    for s0, s1 in spans:
        if total_words >= max_words:
            break
        lo = int(np.searchsorted(sample_edges, s0, side="left"))
        hi = int(np.searchsorted(sample_edges, s1, side="left"))
        edges = sample_edges[lo:hi]
        if len(edges) < bits_per_word:
            continue

        mosi_words: list[int] = []
        miso_words: list[int] = []
        word_times: list[float] = []
        n_words = min(len(edges) // bits_per_word, max_words - total_words)
        for wi in range(n_words):
            e_slice = edges[wi * bits_per_word:(wi + 1) * bits_per_word]
            word_times.append(float(w_clk.xorg + int(e_slice[0]) * w_clk.xinc))
            if mosi is not None:
                v = 0
                for b, ei in enumerate(e_slice):
                    bit = int(mosi[ei])
                    v = (v << 1) | bit if order == "MSB" else v | (bit << b)
                mosi_words.append(v)
            if miso is not None:
                v = 0
                for b, ei in enumerate(e_slice):
                    bit = int(miso[ei])
                    v = (v << 1) | bit if order == "MSB" else v | (bit << b)
                miso_words.append(v)

        tx: dict = {
            "time_s": float(w_clk.xorg + s0 * w_clk.xinc),
            "word_count": n_words,
            "word_times_s": word_times[:16],
        }
        if mosi is not None:
            tx["mosi"] = mosi_words
            tx["mosi_hex"] = " ".join(f"{x:0{hex_w}X}" for x in mosi_words)
        if miso is not None:
            tx["miso"] = miso_words
            tx["miso_hex"] = " ".join(f"{x:0{hex_w}X}" for x in miso_words)
        transactions.append(tx)
        total_words += n_words

    return {
        "protocol": "SPI",
        "mode": (cpol << 1) | cpha,
        "cpol": cpol,
        "cpha": cpha,
        "bits_per_word": bits_per_word,
        "bit_order": order,
        "thresholds_v": thresholds,
        "transaction_count": len(transactions),
        "word_count": total_words,
        "transactions": transactions,
    }


def find_events(
    w: Waveform,
    *,
    kind: str = "threshold",
    above_v: float | None = None,
    below_v: float | None = None,
    min_width_s: float | None = None,
    max_width_s: float | None = None,
    sigma: float = 4.0,
    max_events: int = 50,
) -> dict:
    """Search a waveform for voltage threshold excursions, narrow glitches/runts, or statistical outliers."""
    v = w.volts
    n = len(v)
    if n < 4 or w.xinc <= 0:
        raise ScopeError("waveform too short for event search")
    k = kind.lower()
    if k not in ("threshold", "glitch", "outlier"):
        raise ScopeError(f"unsupported event kind: {kind!r} (expected threshold/glitch/outlier)")

    events: list[dict] = []
    meta: dict = {
        "source": w.source,
        "mode": w.mode,
        "kind": k,
        "points": n,
        "record_s": n * w.xinc,
    }

    def _collect_runs(mask: np.ndarray, polarity: str) -> list[dict]:
        padded = np.concatenate([[False], mask, [False]])
        starts = np.flatnonzero(~padded[:-1] & padded[1:])
        ends = np.flatnonzero(padded[:-1] & ~padded[1:])
        found = []
        for s, e in zip(starts, ends):
            dur = float((e - s) * w.xinc)
            if min_width_s is not None and dur < min_width_s:
                continue
            if max_width_s is not None and dur > max_width_s:
                continue
            seg = v[s:e]
            peak = float(seg.max()) if polarity == "high" else float(seg.min())
            found.append({
                "start_s": float(w.xorg + s * w.xinc),
                "end_s": float(w.xorg + e * w.xinc),
                "duration_s": dur,
                "samples": int(e - s),
                "peak_v": peak,
                "polarity": polarity,
            })
        return found

    if k == "outlier":
        med = float(np.median(v))
        mad = float(np.median(np.abs(v - med)))
        rob_sigma = 1.4826 * mad if mad > 0 else float(np.std(v))
        if rob_sigma <= 0:
            rob_sigma = 1e-12
        hi = med + sigma * rob_sigma
        lo = med - sigma * rob_sigma
        meta.update({"median_v": med, "robust_sigma_v": rob_sigma, "above_v": hi, "below_v": lo})
        events = _collect_runs(v > hi, "high") + _collect_runs(v < lo, "low")
    elif k == "threshold":
        if above_v is None and below_v is None:
            mean = float(v.mean())
            std = float(v.std())
            above_v = mean + sigma * std
            below_v = mean - sigma * std
        meta.update({"above_v": above_v, "below_v": below_v})
        if above_v is not None:
            events.extend(_collect_runs(v > above_v, "high"))
        if below_v is not None:
            events.extend(_collect_runs(v < below_v, "low"))
    else:  # glitch
        thr = above_v if above_v is not None else below_v
        bits, thr_used = _digitize(w, thr)
        meta["threshold_v"] = thr_used
        # Find all high and low pulses (excluding partial pulses touching record edges)
        high_runs = _collect_runs(bits == 1, "high")
        low_runs = _collect_runs(bits == 0, "low")
        # Exclude boundary runs that start at sample 0 or end at n
        t_start = w.xorg
        t_end = w.xorg + n * w.xinc
        interior = [
            ev for ev in (high_runs + low_runs)
            if abs(ev["start_s"] - t_start) > w.xinc * 0.5 and abs(ev["end_s"] - t_end) > w.xinc * 0.5
        ]
        if min_width_s is None and max_width_s is None and interior:
            med_w = float(np.median([ev["duration_s"] for ev in interior]))
            auto_max = med_w * 0.25
            meta["median_pulse_width_s"] = med_w
            meta["auto_max_width_s"] = auto_max
            events = [ev for ev in interior if ev["duration_s"] <= auto_max]
        else:
            events = interior

    events.sort(key=lambda e: e["start_s"])
    meta["total_events"] = len(events)
    if events:
        durs = [e["duration_s"] for e in events]
        meta["min_duration_s"] = min(durs)
        meta["max_duration_s"] = max(durs)
    meta["events"] = events[:max_events]
    if len(events) > max_events:
        meta["truncated"] = True
    return meta
