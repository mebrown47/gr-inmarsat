# Copyright (c) 2026 Mike Brown
# SPDX-License-Identifier: MIT
"""Quick installation self-test: python3 -m gnuradio.inmarsat.selftest"""

from __future__ import annotations

import numpy as np
from gnuradio import blocks, gr
from gnuradio import inmarsat


def main() -> int:
    print("gr-inmarsat self-test")
    print(f"  GNU Radio  : {gr.version()}")
    lib_path = inmarsat.find_inmarsat_library()
    print(f"  libinmarsat: {lib_path}")

    eng = inmarsat.InmarsatEngine(
        sample_rate=2.56e6,
        center_hz=1545.5e6,
        plan="i4f3",
        auto_scan=False,
        live=False,
        stats_s=0.0,
    )
    try:
        st = eng.stats()
        assert st.num_channels > 0 and st.num_clusters > 0
        print(
            f"  engine OK  : i4f3 @ 1545.5 MHz / 2.56 MS/s -> {st.num_channels} channels "
            f"in {st.num_clusters} clusters (libacars={'ON' if st.has_libacars else 'OFF'})"
        )
    finally:
        eng.close()

    tb = gr.top_block("inmarsat_selftest")
    zeros = np.zeros(12500, dtype=np.complex64)
    src = blocks.vector_source_c(zeros.tolist(), repeat=False)
    dec = inmarsat.inmarsat_decoder(
        samp_rate=12500.0,
        center_freq=1545.0625e6,
        plan="i4f3",
        output_format="text",
        live_mode=False,
        stats_interval_s=0.0,
    )
    dbg = blocks.message_debug(False, gr.log_levels.warn)
    tb.connect(src, dec)
    tb.msg_connect((dec, "out"), (dbg, "store"))
    tb.run()
    st2 = dec.get_stats()
    assert st2.samples_in == 12500 and st2.num_channels == 2
    print(f"  GR block   : OK ({st2.samples_in} complex samples across {st2.num_channels} channels)")
    print("ALL CHECKS PASSED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
