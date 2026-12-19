#!/usr/bin/env python3
# Copyright (c) 2026 Mike Brown
# SPDX-License-Identifier: MIT
"""End-to-end test suite for gr-inmarsat on real I-4 F3 Aero-L 600 off-air IQ."""

from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from typing import List

ROOT = Path(__file__).resolve().parents[1]
DATA_FILE = ROOT / "tests" / "data" / "aerol600-i4f3-12k5.cs8"
CLI_BIN = Path.home() / "inmarsat-rx" / "build" / "inmarsat-rx"
CLI_META = Path.home() / "inmarsat-rx" / "tests" / "data" / "aerol600-i4f3-12k5.sigmf-meta"

sys.path.insert(0, str(ROOT / "python"))

import pmt
from gnuradio import blocks, gr, network
from gnuradio import inmarsat


class _Collector(gr.basic_block):
    def __init__(self) -> None:
        super().__init__(name="collector", in_sig=None, out_sig=None)
        self.messages: List = []
        self._lock = threading.Lock()
        self.message_port_register_in(pmt.intern("in"))
        self.set_msg_handler(pmt.intern("in"), self._handle)

    def _handle(self, msg) -> None:
        with self._lock:
            self.messages.append(msg)


def _run_capture_flowgraph(
    plan: str = "i4f3",
    channels: str = "",
    auto_scan: bool = False,
    output_format: str = "json_pdu",
    hide_acks: bool = False,
    stats_interval_s: float = 0.0,
    udp_port: int = 0,
):
    tb = gr.top_block("test_inmarsat")
    src = blocks.file_source(gr.sizeof_char, str(DATA_FILE), False, 0, 0)
    conv = blocks.interleaved_char_to_complex(False, 128.0)
    dec = inmarsat.inmarsat_decoder(
        samp_rate=12500.0,
        center_freq=1545.0625e6,
        plan=plan,
        channels=channels,
        auto_scan=auto_scan,
        output_format=output_format,
        hide_acks=hide_acks,
        live_mode=False,
        stats_interval_s=stats_interval_s,
        start_ms=1791157122000.0,
    )
    out_col = _Collector()
    diag_col = _Collector()
    tb.connect(src, conv, dec)
    tb.msg_connect((dec, "out"), (out_col, "in"))
    tb.msg_connect((dec, "diag"), (diag_col, "in"))

    if udp_port > 0:
        udp = network.socket_pdu("UDP_CLIENT", "127.0.0.1", str(udp_port), 16384, False)
        tb.msg_connect((dec, "out"), (udp, "pdus"))

    tb.run()
    time.sleep(0.05)
    return out_col.messages, diag_col.messages, dec.get_stats()


class TestGrInmarsat(unittest.TestCase):
    def test_config_validation_and_offset_channels(self) -> None:
        with self.assertRaises(ValueError):
            inmarsat.InmarsatEngine(sample_rate=1000.0)
        with self.assertRaises(ValueError):
            inmarsat.InmarsatEngine(plan="none", channels="", auto_scan=False)
        with self.assertRaises(ValueError):
            inmarsat.InmarsatEngine(plan="bogus_sat")

        # Baseband offset syntax ("+2500:aerol600, -2500:aerol600")
        msgs, _, st = _run_capture_flowgraph(
            plan="none",
            channels="-2500:aerol600, +2500:aerol600",
            output_format="json_pdu",
            hide_acks=True,
        )
        self.assertEqual(st.num_channels, 2)
        self.assertEqual(st.synced_channels, 2)
        self.assertEqual(len(msgs), 3)

    def test_json_pdu_real_i4f3_and_cli_parity(self) -> None:
        msgs, diag, stats = _run_capture_flowgraph(
            plan="i4f3",
            output_format="json_pdu",
            hide_acks=False,
            stats_interval_s=15.0,
        )
        self.assertEqual(len(msgs), 5)
        self.assertGreaterEqual(len(diag), 2)
        self.assertEqual(stats.num_channels, 2)
        self.assertEqual(stats.locked_channels, 2)
        self.assertEqual(stats.synced_channels, 2)

        recs = []
        for m in msgs:
            self.assertTrue(pmt.is_pair(m))
            self.assertTrue(pmt.is_dict(pmt.car(m)))
            self.assertTrue(pmt.is_u8vector(pmt.cdr(m)))
            recs.append(json.loads(bytes(pmt.u8vector_elements(pmt.cdr(m))).decode("utf-8")))

        addrs = [r["aircraft"]["address"] for r in recs]
        self.assertEqual(addrs, ["C0584F", "E485B2", "C051E6", "C051E6", "C0584F"])
        labels = [r["label"] for r in recs]
        self.assertEqual(labels, ["_d", "H1", "AA", "A0", "_d"])

        # Verify CPDLC decode when libacars-2 is linked
        if stats.has_libacars:
            cpdlc = recs[2]
            self.assertEqual(cpdlc["app"]["kind"], "CPDLC")
            self.assertIn("CZQX", cpdlc["decode"]["text"])

        # Exact parity against inmarsat-rx CLI if present on host
        if CLI_BIN.is_file() and CLI_META.is_file():
            proc = subprocess.run(
                [str(CLI_BIN), "-i", str(CLI_META), "--plan", "i4f3"],
                capture_output=True,
                text=True,
                check=True,
            )
            cli_recs = [json.loads(ln) for ln in proc.stdout.splitlines() if ln.strip().startswith("{")]
            self.assertEqual(len(cli_recs), len(recs))
            for c_r, g_r in zip(cli_recs, recs):
                self.assertEqual(g_r["key"], c_r["key"])
                self.assertEqual(g_r["aircraft"], c_r["aircraft"])
                self.assertEqual(g_r["label"], c_r["label"])
                self.assertEqual(g_r["text"], c_r["text"])

    def test_pmt_dict_and_pretty_text_modes(self) -> None:
        pmt_msgs, _, _ = _run_capture_flowgraph(plan="i4f3", output_format="pmt_dict", hide_acks=True)
        self.assertEqual(len(pmt_msgs), 3)
        for m in pmt_msgs:
            self.assertTrue(pmt.is_dict(m))
            obj = pmt.to_python(m)
            self.assertEqual(obj["decoder"], "aero")
            self.assertEqual(obj["type"], "acars")
            self.assertNotEqual(obj["label"], "_d")

        txt_msgs, diag_msgs, stats = _run_capture_flowgraph(
            plan="i4f3",
            output_format="text",
            hide_acks=True,
            stats_interval_s=30.0,
        )
        self.assertEqual(len(txt_msgs), 3)
        self.assertGreaterEqual(len(diag_msgs), 1)
        joined = "\n".join(pmt.symbol_to_string(m) for m in txt_msgs)
        self.assertIn("PT-TME", joined)
        self.assertIn("C-GFAJ", joined)
        self.assertIn("TAM3668", joined)
        if stats.has_libacars:
            self.assertIn("CPDLC", joined)
            self.assertIn("CZQX", joined)
        diag_txt = pmt.symbol_to_string(diag_msgs[0])
        self.assertIn("STAT", diag_txt)
        self.assertIn("LOCK SYNC", diag_txt)

    def test_socket_pdu_udp_pipeline(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", 0))
        sock.settimeout(0.2)
        port = sock.getsockname()[1]

        received: List[dict] = []
        stop = threading.Event()

        def _rx() -> None:
            while not stop.is_set():
                try:
                    data, _ = sock.recvfrom(65535)
                    received.append(json.loads(data.decode("utf-8")))
                except socket.timeout:
                    continue
                except OSError:
                    break

        t = threading.Thread(target=_rx, daemon=True)
        t.start()
        try:
            msgs, _, _ = _run_capture_flowgraph(
                plan="i4f3",
                output_format="json_pdu",
                hide_acks=True,
                udp_port=port,
            )
            time.sleep(0.15)
        finally:
            stop.set()
            sock.close()
            t.join(timeout=1.0)

        self.assertEqual(len(received), 3)
        self.assertEqual(len(received), len(msgs))
        self.assertEqual([r["aircraft"]["reg"] for r in received], ["PT-TME", "C-GFAJ", "C-GFAJ"])

    def test_grc_examples_compile(self) -> None:
        env = os.environ.copy()
        env["GRC_BLOCKS_PATH"] = str(ROOT / "grc")
        env["PYTHONPATH"] = str(ROOT / "python") + (
            ":" + env["PYTHONPATH"] if env.get("PYTHONPATH") else ""
        )
        with tempfile.TemporaryDirectory() as tmpdir:
            for name in ("inmarsat_rtlsdr_soapy.grc", "inmarsat_udp_soapy.grc", "inmarsat_file_sample.grc"):
                res = subprocess.run(
                    ["grcc", "-o", tmpdir, str(ROOT / "examples" / name)],
                    env=env,
                    capture_output=True,
                    text=True,
                )
                self.assertEqual(res.returncode, 0, f"grcc failed for {name}:\n{res.stderr}")
                gen = (Path(tmpdir) / (Path(name).stem + ".py")).read_text(encoding="utf-8")
                self.assertIn("from gnuradio import inmarsat", gen)
                self.assertIn("inmarsat.inmarsat_decoder(", gen)


if __name__ == "__main__":
    unittest.main(verbosity=2)
