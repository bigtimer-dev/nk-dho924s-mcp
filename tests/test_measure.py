import math
import unittest

import numpy as np

from nk_dho924s_mcp.scope import (
    Waveform,
    compare_channels,
    is_dangerous,
    is_query,
)


def make_word(f, amp, n=1000, xinc=1e-5, shape="sine", phase=0.4, dc=0.0, xorg=0.0, source="CHAN1"):
    t = np.arange(n) * xinc
    ph = 2 * np.pi * f * t + phase
    if shape == "sine":
        v = dc + amp * np.sin(ph)
    elif shape == "tri":
        v = dc + amp * (2 / np.pi * np.arcsin(np.sin(ph)))
    else:
        raise ValueError(shape)
    yinc = 1.3333e-4
    yref = 32768
    raw = np.clip(np.round(yref + v / yinc), 0, 65535).astype(np.uint16)
    return Waveform(source, (raw.astype(np.float64) - yref) * yinc, raw, xinc, xorg, bits=16)


def make_pwm(freq=10_000.0, duty=0.3, v_low=0.0, v_high=3.3, rise_s=2e-6, fall_s=3e-6,
             overshoot=0.33, n=4000, xinc=1e-7, source="CHAN1"):
    """Synthesize a clean trapezoidal PWM waveform with controlled rise/fall times and optional overshoot."""
    t = np.arange(n) * xinc
    period = 1.0 / freq
    pos = np.mod(t, period)
    high_end = duty * period
    v = np.full(n, v_low, dtype=np.float64)
    amp = v_high - v_low

    for i, p in enumerate(pos):
        if p < rise_s:
            v[i] = v_low + amp * (p / rise_s)
        elif p < high_end:
            v[i] = v_high
            # Add a brief overshoot spike just after the rising edge
            if overshoot and (p - rise_s) < rise_s * 0.5:
                v[i] = v_high + overshoot * math.sin(math.pi * (p - rise_s) / (rise_s * 0.5))
        elif p < high_end + fall_s:
            v[i] = v_high - amp * ((p - high_end) / fall_s)
        else:
            v[i] = v_low

    yinc = 1.3333e-4
    yref = 32768
    raw = np.clip(np.round(yref + v / yinc), 0, 65535).astype(np.uint16)
    return Waveform(source, (raw.astype(np.float64) - yref) * yinc, raw, xinc, 0.0, bits=16)


class TestMeasureAndAnalysis(unittest.TestCase):
    def test_sine_word(self):
        m = make_word(1234.0, 0.5).measure()
        self.assertAlmostEqual(m["frequency_hz"], 1234.0, delta=2.0)
        self.assertAlmostEqual(m["fundamental_vpp"], 1.0, delta=0.005)
        self.assertAlmostEqual(m["crest_factor"], 1.414, delta=0.04)
        self.assertLess(m["thd_n_pct"], 0.2)
        self.assertEqual(m["bits"], 16)
        self.assertEqual(m["clipped_samples"], 0)

    def test_triangle_fundamental_is_81pct(self):
        m = make_word(1000.0, 0.5, shape="tri").measure(1000.0)
        self.assertAlmostEqual(m["vpp"], 1.0, delta=0.025)
        self.assertAlmostEqual(m["fundamental_vpp"], 8 / np.pi ** 2, delta=0.01)
        self.assertAlmostEqual(m["crest_factor"], 1.732, delta=0.03)

    def test_asymmetric_negative_crest_factor(self):
        # Negative-going pulse from 0V down to -3V (short negative dip -> large negative crest factor)
        n = 1000
        v = np.zeros(n, dtype=np.float64)
        v[100:120] = -3.0
        raw = np.full(n, 32768, dtype=np.uint16)
        m = Waveform("CHAN1", v, raw, 1e-6, 0.0, bits=16).measure()
        # Positive peak above mean is tiny (~0.06V), negative peak below mean is ~2.94V
        self.assertGreater(m["crest_factor"], 5.0)

    def test_flat_dc_suppresses_bogus_frequency(self):
        rng = np.random.default_rng(42)
        v = 2.5 + rng.normal(0.0, 0.001, size=1000)
        raw = np.full(1000, 32768, dtype=np.uint16)
        m = Waveform("CHAN1", v, raw, 1e-6, 0.0, bits=16).measure()
        self.assertIsNone(m["frequency_hz"])
        self.assertNotIn("fundamental_vpp", m)
        self.assertAlmostEqual(m["vmean"], 2.5, delta=0.002)

    def test_pwm_pulse_timing_and_overshoot(self):
        w = make_pwm(freq=10_000.0, duty=0.30, v_low=0.0, v_high=3.3, rise_s=2e-6, fall_s=3e-6, overshoot=0.33)
        m = w.measure()
        self.assertAlmostEqual(m["top_v"], 3.3, delta=0.06)
        self.assertAlmostEqual(m["base_v"], 0.0, delta=0.06)
        self.assertAlmostEqual(m["overshoot_pct"], 10.0, delta=2.0)
        self.assertAlmostEqual(m["period_s"], 100e-6, delta=1e-6)
        # 10-90% of linear 2us rise = 1.6us; 90-10% of 3us fall = 2.4us
        self.assertAlmostEqual(m["rise_time_s"], 1.6e-6, delta=0.25e-6)
        self.assertAlmostEqual(m["fall_time_s"], 2.4e-6, delta=0.25e-6)
        # Duty cycle at 50% threshold ~ (30us - 1us + 1.5us) / 100us = 30.5%
        self.assertAlmostEqual(m["duty_cycle_pct"], 30.5, delta=1.5)
        self.assertGreaterEqual(m["edge_count_rising"], 3)

    def test_spectrum_sine_and_triangle_harmonics(self):
        w_tri = make_word(1000.0, 1.0, n=4000, xinc=1e-5, shape="tri")
        sp = w_tri.spectrum(top_n=5)
        self.assertAlmostEqual(sp["fundamental_hz"], 1000.0, delta=1.0)
        # Triangle wave H3/H1 = 1/9 => -19.08 dBc, H5/H1 = 1/25 => -27.96 dBc, THD = ~12.1%
        h_map = {h["harmonic"]: h for h in sp["harmonics"]}
        self.assertAlmostEqual(h_map[3]["dbc"], -19.08, delta=0.3)
        self.assertAlmostEqual(h_map[5]["dbc"], -27.96, delta=0.5)
        self.assertAlmostEqual(sp["thd_pct"], 12.1, delta=0.5)
        self.assertGreater(sp["sfdr_db"], 18.0)

    def test_compare_channels_shared_freq_phase_gain_delay(self):
        # CH2 lags CH1 by 90 degrees (250 us at 1 kHz) and is half amplitude (-6.02 dB)
        w1 = make_word(1000.0, 1.0, n=2000, xinc=5e-6, phase=0.2, source="CHAN1")
        w2 = make_word(1000.0, 0.5, n=2000, xinc=5e-6, phase=0.2 - math.pi / 2, source="CHAN2")
        per_ch, cross = compare_channels([w1, w2])
        self.assertAlmostEqual(cross["phase_vs_first_deg"]["CHAN2"], -90.0, delta=0.5)
        self.assertAlmostEqual(cross["gain_vs_first"]["CHAN2"], 0.5, delta=0.005)
        self.assertAlmostEqual(cross["gain_vs_first_db"]["CHAN2"], -6.02, delta=0.1)
        self.assertAlmostEqual(cross["delay_vs_first_s"]["CHAN2"], 250e-6, delta=5e-6)
        self.assertEqual(per_ch["CHAN1"]["analysis_frequency_hz"], per_ch["CHAN2"]["analysis_frequency_hz"])

    def test_compare_channels_different_xorg(self):
        # Same physical sine sampled at shifted xorg should report 0 deg phase difference
        f = 1000.0
        dt = 50e-6
        w1 = make_word(f, 1.0, n=1000, xinc=1e-5, phase=0.3, xorg=0.0, source="CHAN1")
        w2 = make_word(f, 1.0, n=1000, xinc=1e-5, phase=0.3 + 2 * math.pi * f * dt, xorg=dt, source="CHAN2")
        _, cross = compare_channels([w1, w2], freq_hint=f)
        self.assertAlmostEqual(cross["phase_vs_first_deg"]["CHAN2"], 0.0, delta=0.5)

    def test_blocklist_and_query_detection(self):
        self.assertTrue(is_dangerous(":MEAS:ITEM? VPP,CHAN1"))
        self.assertTrue(is_dangerous("meas:item? freq,chan2"))
        self.assertTrue(is_dangerous(":MEASU:ITEM? VPP,CHAN1"))
        self.assertTrue(is_dangerous("*IDN?; :MEAS:STAT:ITEM? CURR,VPP,CHAN1"))
        self.assertTrue(is_dangerous(":CURS:MAN:YDEL?"))
        self.assertTrue(is_dangerous(":CURSor:MANual:YDELta?"))
        self.assertFalse(is_dangerous(":MEAS:ITEM VPP,CHAN1"))
        self.assertFalse(is_dangerous(":CHAN1:SCAL?"))
        self.assertFalse(is_dangerous(":CURS:MAN:CAX?"))

        self.assertTrue(is_query("*IDN?"))
        self.assertTrue(is_query(":DISP:DATA? PNG"))
        self.assertTrue(is_query(":SYST:OPT:STAT? BND"))
        self.assertTrue(is_query(":WAV:SOUR CHAN1; :WAV:PRE?"))
        self.assertFalse(is_query(":CHAN1:SCAL 1.0"))
        self.assertFalse(is_query(":STOP"))


if __name__ == "__main__":
    unittest.main()
