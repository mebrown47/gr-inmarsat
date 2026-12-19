#!/usr/bin/env python3
# Copyright (c) 2026 Mike Brown
# SPDX-License-Identifier: MIT
"""Headless GNU Radio flowgraph demo: IQ recording -> Inmarsat L-Band Decoder -> stdout / UDP."""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
_REPO_PY = str(_REPO_ROOT / "python")
_DEFAULT_SAMPLE = str(_REPO_ROOT / "tests" / "data" / "aerol600-i4f3-12k5.cs8")
if _REPO_PY not in sys.path:
    sys.path.insert(0, _REPO_PY)

import pmt
from gnuradio import blocks, gr, network
from gnuradio import inmarsat


class _PrintSink(gr.basic_block):
    def __init__(self, output_format: str) -> None:
        super().__init__(name="print_sink", in_sig=None, out_sig=None)
        self._fmt = output_format
        self.count = 0
        self.message_port_register_in(pmt.intern("in"))
        self.set_msg_handler(pmt.intern("in"), self._on_msg)

    def _on_msg(self, msg) -> None:
        self.count += 1
        if self._fmt == "json_pdu":
            data = bytes(pmt.u8vector_elements(pmt.cdr(msg))).decode("utf-8", errors="replace")
            print(data, flush=True)
        elif self._fmt == "text":
            print(pmt.symbol_to_string(msg), flush=True)
            print("-" * 68, flush=True)
        else:
            print(pmt.write_string(msg), flush=True)


def main() -> int:
    ap = argparse.ArgumentParser(description="GNU Radio Inmarsat L-band file decoder demo")
    ap.add_argument(
        "iq_file",
        nargs="?",
        default=_DEFAULT_SAMPLE,
        help="Path to raw cs8, cs16, or cf32 IQ recording (default: bundled I-4 F3 Aero-L sample)",
    )
    ap.add_argument("--format", choices=["cs8", "cs16", "cf32"], default="cs8")
    ap.add_argument("--samp-rate", type=float, default=12500.0)
    ap.add_argument("--center-freq", type=float, default=1545.0625e6)
    ap.add_argument("--plan", default="i4f3")
    ap.add_argument("--channels", default="")
    ap.add_argument("--auto-scan", action="store_true")
    ap.add_argument("--hide-acks", action="store_true")
    ap.add_argument("--output-format", choices=["text", "json_pdu", "pmt_dict"], default="text")
    ap.add_argument("--udp", default="", help="Optional UDP destination HOST:PORT (json_pdu mode)")
    args = ap.parse_args()

    if not os.path.isfile(args.iq_file):
        print(f"File not found: {args.iq_file}", file=sys.stderr)
        return 1

    tb = gr.top_block("inmarsat_file_demo")

    if args.format == "cs8":
        src = blocks.file_source(gr.sizeof_char, args.iq_file, False, 0, 0)
        conv = blocks.interleaved_char_to_complex(False, 128.0)
        tb.connect(src, conv)
        iq_out = conv
    elif args.format == "cs16":
        src = blocks.file_source(gr.sizeof_short, args.iq_file, False, 0, 0)
        conv = blocks.interleaved_short_to_complex(False, False, 32768.0)
        tb.connect(src, conv)
        iq_out = conv
    else:
        src = blocks.file_source(gr.sizeof_gr_complex, args.iq_file, False, 0, 0)
        iq_out = src

    dec = inmarsat.inmarsat_decoder(
        samp_rate=args.samp_rate,
        center_freq=args.center_freq,
        plan=args.plan,
        channels=args.channels,
        auto_scan=args.auto_scan,
        output_format=args.output_format,
        hide_acks=args.hide_acks,
        live_mode=False,
        stats_interval_s=0.0,
    )
    sink = _PrintSink(args.output_format)

    tb.connect(iq_out, dec)
    tb.msg_connect((dec, "out"), (sink, "in"))

    if args.udp and args.output_format == "json_pdu":
        host, port = args.udp.rsplit(":", 1)
        udp = network.socket_pdu("UDP_CLIENT", host, port, 16384, False)
        tb.msg_connect((dec, "out"), (udp, "pdus"))

    tb.run()
    st = dec.get_stats()
    print(
        f"# done: {st.processed_s:.1f}s processed across {st.num_channels} ch "
        f"({st.locked_channels} locked, {st.synced_channels} synced), "
        f"messages={sink.count}, libacars={'ON' if st.has_libacars else 'OFF'}",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
