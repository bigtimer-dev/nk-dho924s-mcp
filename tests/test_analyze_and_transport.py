import socket
import threading
import unittest

import numpy as np

from nk_dho924s_mcp.analyze import decode_i2c, decode_spi, decode_uart, find_events
from nk_dho924s_mcp.scope import Scope, ScopeError, Waveform


def _logic_wave(bits: list[int], samples_per_step: int, xinc: float, v_hi=3.3, v_lo=0.0, source="CHAN1") -> Waveform:
    v = np.repeat(np.array([v_hi if b else v_lo for b in bits], dtype=np.float64), samples_per_step)
    raw = np.clip(np.round(32768 + v / 1.3333e-4), 0, 65535).astype(np.uint16)
    return Waveform(source, v, raw, xinc, 0.0, bits=16, mode="RAW")


class TestSerialDecodersAndEvents(unittest.TestCase):
    def test_uart_decode_and_autobaud(self):
        # 115200 8N1 encoding of b"Hi!"
        payload = b"Hi!"
        bits = [1] * 20  # idle high
        for b in payload:
            bits.append(0)  # start
            for k in range(8):
                bits.append((b >> k) & 1)
            bits.append(1)  # stop
            bits.extend([1] * 3)  # inter-byte idle
        bits.extend([1] * 20)
        spb = 10
        xinc = 1.0 / (115200.0 * spb)
        w = _logic_wave(bits, spb, xinc, source="CHAN1")

        # Auto-baud
        res = decode_uart(w)
        self.assertTrue(res["baud_auto"])
        self.assertEqual(res["baud_hz"], 115200.0)
        self.assertEqual(res["ascii"], "Hi!")
        self.assertEqual(res["hex"], "48 69 21")
        self.assertEqual(res["framing_errors"], 0)

        # Explicit baud + even parity check
        bits_p = [1] * 10 + [0] + [1, 0, 1, 0, 0, 0, 0, 0] + [0] + [1] + [1] * 10  # 0x05 (2 ones -> even parity 0)
        w_p = _logic_wave(bits_p, spb, xinc)
        res_p = decode_uart(w_p, baud=115200, parity="E")
        self.assertEqual(res_p["hex"], "05")
        self.assertEqual(res_p["parity_errors"], 0)

    def test_i2c_write_repeated_start_read(self):
        # Build SCL/SDA steps:
        # Idle -> START -> 0x50 W (ACK) -> 0x0A (ACK) -> ReSTART -> 0x50 R (ACK) -> 0xCD (NACK) -> STOP
        scl_seq: list[int] = [1, 1]
        sda_seq: list[int] = [1, 1]

        def start():
            scl_seq.extend([1, 1, 0])
            sda_seq.extend([1, 0, 0])

        def restart():
            scl_seq.extend([0, 1, 1, 0])
            sda_seq.extend([1, 1, 0, 0])

        def stop():
            scl_seq.extend([0, 1, 1, 1])
            sda_seq.extend([0, 0, 1, 1])

        def send_byte(val: int, ack: bool):
            for k in range(7, -1, -1):
                bit = (val >> k) & 1
                scl_seq.extend([0, 1, 0])
                sda_seq.extend([bit, bit, bit])
            ack_bit = 0 if ack else 1
            scl_seq.extend([0, 1, 0])
            sda_seq.extend([ack_bit, ack_bit, ack_bit])

        start()
        send_byte((0x50 << 1) | 0, ack=True)
        send_byte(0x0A, ack=True)
        restart()
        send_byte((0x50 << 1) | 1, ack=True)
        send_byte(0xCD, ack=False)
        stop()

        w_scl = _logic_wave(scl_seq, 6, 1e-7, source="CHAN1")
        w_sda = _logic_wave(sda_seq, 6, 1e-7, source="CHAN2")
        res = decode_i2c(w_scl, w_sda)
        self.assertEqual(res["transaction_count"], 2)
        tx0, tx1 = res["transactions"]
        self.assertEqual(tx0["address_hex"], "0x50")
        self.assertEqual(tx0["rw"], "W")
        self.assertTrue(tx0["addr_ack"])
        self.assertEqual(tx0["data_hex"], "0A")
        self.assertFalse(tx0["stopped"])

        self.assertTrue(tx1["repeated_start"])
        self.assertEqual(tx1["address_hex"], "0x50")
        self.assertEqual(tx1["rw"], "R")
        self.assertEqual(tx1["data_hex"], "CD")
        self.assertEqual(tx1["nacks"], [0])
        self.assertTrue(tx1["stopped"])

    def test_spi_mode0_and_mode3_with_cs(self):
        for cpol, cpha in ((0, 0), (1, 1)):
            idle_clk = cpol
            active_clk = 1 - cpol
            clk = [idle_clk] * 4
            cs = [1] * 4
            mosi = [0] * 4
            miso = [0] * 4
            tx_mosi = [0x9F, 0xA5]
            tx_miso = [0xEF, 0x40]

            # Assert CS low
            clk.extend([idle_clk] * 2)
            cs.extend([0] * 2)
            mosi.extend([0] * 2)
            miso.extend([0] * 2)

            for mo, mi in zip(tx_mosi, tx_miso):
                for k in range(7, -1, -1):
                    b_mo = (mo >> k) & 1
                    b_mi = (mi >> k) & 1
                    if cpha == 0:
                        clk.extend([idle_clk, active_clk])
                        cs.extend([0, 0])
                        mosi.extend([b_mo, b_mo])
                        miso.extend([b_mi, b_mi])
                    else:
                        clk.extend([active_clk, idle_clk])
                        cs.extend([0, 0])
                        mosi.extend([b_mo, b_mo])
                        miso.extend([b_mi, b_mi])

            clk.extend([idle_clk] * 4)
            cs.extend([1] * 4)
            mosi.extend([0] * 4)
            miso.extend([0] * 4)

            w_clk = _logic_wave(clk, 5, 1e-7, source="CHAN1")
            w_mosi = _logic_wave(mosi, 5, 1e-7, source="CHAN2")
            w_miso = _logic_wave(miso, 5, 1e-7, source="CHAN3")
            w_cs = _logic_wave(cs, 5, 1e-7, source="CHAN4")

            res = decode_spi(w_clk, w_mosi=w_mosi, w_miso=w_miso, w_cs=w_cs, cpol=cpol, cpha=cpha)
            self.assertEqual(res["transaction_count"], 1)
            self.assertEqual(res["transactions"][0]["mosi_hex"], "9F A5")
            self.assertEqual(res["transactions"][0]["miso_hex"], "EF 40")

    def test_find_events_outlier_and_glitch(self):
        # Outlier: 3.3V rail with one brief 0.8V dropout
        n = 2000
        rng = np.random.default_rng(7)
        v = 3.3 + rng.normal(0.0, 0.005, size=n)
        v[700:710] = 2.5
        raw = np.full(n, 32768, dtype=np.uint16)
        w = Waveform("CHAN1", v, raw, 1e-6, 0.0, bits=16, mode="RAW")
        res = find_events(w, kind="outlier", sigma=6.0)
        self.assertEqual(res["total_events"], 1)
        self.assertEqual(res["events"][0]["polarity"], "low")
        self.assertAlmostEqual(res["events"][0]["duration_s"], 10e-6, delta=2e-6)

        # Glitch: regular 100-sample square wave with one narrow 5-sample runt glitch
        bits = [0] * 100 + [1] * 100 + [0] * 40 + [1] * 5 + [0] * 55 + [1] * 100 + [0] * 100
        w_g = _logic_wave(bits, 2, 1e-6)
        res_g = find_events(w_g, kind="glitch")
        self.assertEqual(res_g["total_events"], 1)
        self.assertAlmostEqual(res_g["events"][0]["duration_s"], 10e-6, delta=2e-6)


class TestScopeTransportMock(unittest.TestCase):
    def test_idle_reconnect_and_disabled_channel_guard(self):
        """Verify Scope transparently reconnects on idle EOF drop and rejects disabled channels."""
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", 0))
        port = srv.getsockname()[1]
        srv.listen(5)

        stop_evt = threading.Event()
        conn_count = [0]

        def serve():
            while not stop_evt.is_set():
                srv.settimeout(0.2)
                try:
                    c, _ = srv.accept()
                except socket.timeout:
                    continue
                conn_count[0] += 1
                idx = conn_count[0]
                f = c.makefile("rb")
                try:
                    while True:
                        line = f.readline()
                        if not line:
                            break
                        cmd = line.decode().strip()
                        if idx == 1 and cmd == "*IDN?":
                            # Simulate idle peer drop on first connection
                            break
                        if cmd == "*IDN?":
                            c.sendall(b"NK TECHNOLOGIES,DHO924S,MOCK,00.05.02\n")
                        elif cmd == ":CHAN2:DISP?":
                            c.sendall(b"0\n")
                        elif cmd == ":CHAN1:DISP?":
                            c.sendall(b"1\n")
                finally:
                    f.close()
                    c.close()

        t = threading.Thread(target=serve, daemon=True)
        t.start()
        try:
            sc = Scope(host="127.0.0.1", port=port, timeout=2.0)
            # First query drops on conn 1, transparently reconnects on conn 2!
            self.assertIn("DHO924S", sc.idn())
            self.assertEqual(conn_count[0], 2)
            # Disabled channel guard raises ScopeError cleanly
            with self.assertRaises(ScopeError):
                sc.waveform("CHAN2")
            sc.close()
        finally:
            stop_evt.set()
            t.join(timeout=2.0)
            srv.close()


if __name__ == "__main__":
    unittest.main()
