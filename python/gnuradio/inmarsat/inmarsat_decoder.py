# Copyright (c) 2026 Mike Brown
# SPDX-License-Identifier: MIT
"""GNU Radio sync_block wrapping libinmarsat's multi-channel L-band decoder."""

from __future__ import annotations

import datetime as _dt
import json
import threading
from typing import Any, Dict, Optional

import numpy as np
import pmt
from gnuradio import gr

from ._native import (
    CHAN_DIAG,
    CHAN_OUT,
    InmarsatEngine,
    InmarsatStats,
    find_inmarsat_library,
)

OUTPUT_JSON_PDU = "json_pdu"
OUTPUT_PMT_DICT = "pmt_dict"
OUTPUT_TEXT = "text"
_VALID_OUTPUT_FORMATS = (OUTPUT_JSON_PDU, OUTPUT_PMT_DICT, OUTPUT_TEXT)


def _ms_to_iso(ms: Optional[float]) -> str:
    if not ms or ms <= 0:
        return ""
    try:
        dt = _dt.datetime.fromtimestamp(float(ms) / 1000.0, tz=_dt.timezone.utc)
        return dt.strftime("%Y-%m-%dT%H:%M:%S.") + f"{dt.microsecond // 1000:03d}Z"
    except Exception:
        return ""


def _py_to_pmt(val: Any) -> Any:
    """Recursively convert JSON-decoded Python values into GNU Radio PMT."""
    if val is None:
        return pmt.PMT_NIL
    if isinstance(val, bool):
        return pmt.from_bool(val)
    if isinstance(val, int):
        return pmt.from_long(val)
    if isinstance(val, float):
        return pmt.from_double(val)
    if isinstance(val, str):
        return pmt.intern(val)
    if isinstance(val, list):
        vec = pmt.make_vector(len(val), pmt.PMT_NIL)
        for i, item in enumerate(val):
            pmt.vector_set(vec, i, _py_to_pmt(item))
        return vec
    if isinstance(val, dict):
        d = pmt.make_dict()
        for k, v in val.items():
            d = pmt.dict_add(d, pmt.intern(str(k)), _py_to_pmt(v))
        return d
    return pmt.intern(str(val))


def format_pretty_record(obj: Dict[str, Any]) -> str:
    """Format an Inmarsat JSON record (ACARS/CPDLC/EGC/diag) as human-readable text."""
    kind = obj.get("kind")
    if kind == "stat":
        ts = _ms_to_iso(obj.get("t_ms")) or f"t={obj.get('t', 0.0):.1f}s"
        chans = obj.get("channels") or []
        n_lock = sum(1 for c in chans if c.get("locked"))
        n_sync = sum(1 for c in chans if c.get("synced"))
        lines = [
            f"[{ts}] STAT | msgs={obj.get('messages', 0)} dropped={obj.get('dropped_s', 0.0):.2f}s "
            f"| {len(chans)} ch ({n_lock} locked, {n_sync} synced)"
        ]
        for c in chans:
            f_mhz = float(c.get("freqHz", 0.0)) / 1e6
            state = "REST" if c.get("resting") else ("LOCK" if c.get("locked") else "SRCH")
            sync = "SYNC" if c.get("synced") else "----"
            extra = f" ({c['station']})" if c.get("station") else ""
            lines.append(
                f"  {c.get('sat', '?'):8s} {f_mhz:9.4f} MHz {c.get('type', ''):9s} "
                f"{state} {sync} snr={float(c.get('snr_db', 0.0)):4.1f}dB "
                f"off={float(c.get('offset_hz', 0.0)):+6.1f}Hz "
                f"ber={float(c.get('ber', 0.0)) * 100:4.1f}% "
                f"frames={c.get('frames', 0)} msgs={c.get('messages', 0)}{extra}"
            )
        return "\n".join(lines)

    if kind in ("scan_add", "scan_drop"):
        ts = _ms_to_iso(obj.get("t_ms"))
        f_mhz = float(obj.get("freqHz", 0.0)) / 1e6
        return (
            f"[{ts}] {kind.upper()} | {f_mhz:.4f} MHz {obj.get('type', '')} "
            f"sat={obj.get('sat', '?')} ({obj.get('reason', '')})"
        )

    ts = _ms_to_iso(obj.get("firstSeen"))
    meta = obj.get("meta") or {}
    sat = str(meta.get("sat") or "?").upper()
    f_mhz = float(obj.get("freqHz", 0.0)) / 1e6
    rec_type = obj.get("type", "")

    if rec_type == "acars":
        ch_type = str(meta.get("channel") or f"aero{meta.get('rate', '')}").upper()
        ac = obj.get("aircraft") or {}
        reg = ac.get("reg") or ""
        addr = ac.get("address") or ""
        ac_str = f"{reg} ({addr})" if reg and addr else (reg or addr or "?")
        hdr = f"[{ts}] {sat} {f_mhz:.4f} MHz | {ch_type} | {obj.get('from', '')} -> {ac_str} | Label {obj.get('label', '')}"
        lines = [hdr]
        app = obj.get("app")
        if isinstance(app, dict):
            lines.append(f"  {app.get('kind', 'APP')}: {app.get('summary', '')}")
        pos = obj.get("position")
        if isinstance(pos, dict) and "lat" in pos and "lon" in pos:
            alt_s = f" alt={pos['alt']:.0f}ft" if "alt" in pos else ""
            lines.append(f"  Position: {pos['lat']:.5f}, {pos['lon']:.5f}{alt_s}")
        dec = obj.get("decode")
        if isinstance(dec, dict) and dec.get("text"):
            for ln in str(dec["text"]).strip().splitlines():
                lines.append(f"  {ln}")
        elif obj.get("text"):
            txt = str(obj["text"]).strip().replace("\r\n", "\n").replace("\r", "\n")
            for ln in txt.splitlines():
                lines.append(f"  {ln}")
        elif obj.get("link"):
            lines.append("  (link ACK)")
        return "\n".join(lines)

    if rec_type == "egc":
        svc = obj.get("service") or "EGC"
        prio = obj.get("priority") or ""
        src = obj.get("from") or ""
        hdr = f"[{ts}] {sat} {f_mhz:.4f} MHz | STD-C EGC | {svc} ({prio}) | ID {obj.get('egcId', '')}"
        if src:
            hdr += f" | {src}"
        lines = [hdr]
        txt = str(obj.get("text") or "").strip().replace("\r\n", "\n").replace("\r", "\n")
        for ln in txt.splitlines():
            lines.append(f"  {ln}")
        return "\n".join(lines)

    return f"[{ts}] {sat} {f_mhz:.4f} MHz | {obj.get('decoder', '')}/{rec_type}: {obj.get('text', '')}"


def _obj_to_json_pdu(obj: Dict[str, Any], append_newline: bool) -> Any:
    """Convert an Inmarsat record dict into a GNU Radio PDU: cons(meta_dict, u8vector)."""
    meta = pmt.make_dict()
    for key in ("kind", "decoder", "type", "freqHz", "from", "to", "label", "service", "priority"):
        if key in obj and obj[key] is not None:
            meta = pmt.dict_add(meta, pmt.intern(key), _py_to_pmt(obj[key]))
    m = obj.get("meta")
    if isinstance(m, dict) and "sat" in m:
        meta = pmt.dict_add(meta, pmt.intern("sat"), _py_to_pmt(m["sat"]))
    app = obj.get("app")
    if isinstance(app, dict) and app.get("kind"):
        meta = pmt.dict_add(meta, pmt.intern("app"), _py_to_pmt(app["kind"]))

    json_str = json.dumps(obj, ensure_ascii=False)
    raw = (json_str + "\n" if append_newline else json_str).encode("utf-8")
    u8vec = pmt.to_pmt(np.frombuffer(raw, dtype=np.uint8).copy())
    return pmt.cons(meta, u8vec)


class inmarsat_decoder(gr.sync_block):
    """Inmarsat L-Band Multi-Channel Decoder (Aero-H+, Aero-L 600/1200, STD-C EGC).

    Stream input:
      in0 (complex / fc32): Complex baseband IQ covering one or more Inmarsat L-band
                            carriers (Aero 1545-1546 MHz and/or STD-C 1537-1542 MHz).

    Message outputs:
      out  : Decoded Aero ACARS (with optional FANS-1/A CPDLC & ADS-C via libacars)
             and STD-C EGC (SafetyNET / FleetNET) messages.
      diag : Periodic per-channel lock/SNR/BER/frame telemetry and auto-scan events.
    """

    def __init__(
        self,
        samp_rate: float = 2.56e6,
        center_freq: float = 1545.5e6,
        plan: str = "i4f3",
        channels: str = "",
        auto_scan: bool = False,
        output_format: str = OUTPUT_TEXT,
        hide_acks: bool = False,
        live_mode: bool = True,
        append_newline: bool = False,
        emit_data: bool = False,
        emit_bulletins: bool = False,
        raw_blocks: bool = False,
        scan_period_s: float = 30.0,
        stats_interval_s: float = 30.0,
        threads: int = 0,
        start_ms: float = 0.0,
        source_name: str = "gnuradio",
        lib_path: str = "",
    ) -> None:
        if output_format not in _VALID_OUTPUT_FORMATS:
            raise ValueError(
                f"output_format must be one of {_VALID_OUTPUT_FORMATS}, got {output_format!r}"
            )
        if float(samp_rate) < 4000.0:
            raise ValueError(f"samp_rate must be >= 4000 Hz, got {samp_rate}")

        self._resolved_lib_path = find_inmarsat_library(lib_path or None)

        super().__init__(
            name="inmarsat_decoder",
            in_sig=[np.complex64],
            out_sig=None,
        )

        self._out_port = pmt.intern("out")
        self._diag_port = pmt.intern("diag")
        self.message_port_register_out(self._out_port)
        self.message_port_register_out(self._diag_port)

        self._output_format = output_format
        self._append_newline = bool(append_newline)
        self._live = bool(live_mode)

        self._cfg = dict(
            sample_rate=float(samp_rate),
            center_hz=float(center_freq),
            plan=str(plan),
            channels=str(channels),
            auto_scan=bool(auto_scan),
            scan_period_s=float(scan_period_s),
            hide_acks=bool(hide_acks),
            emit_data=bool(emit_data),
            emit_bulletins=bool(emit_bulletins),
            raw_blocks=bool(raw_blocks),
            threads=int(threads),
            live=bool(live_mode),
            start_ms=float(start_ms),
            stats_s=float(stats_interval_s),
            source_name=str(source_name),
            lib_path=self._resolved_lib_path,
        )

        self._engine: Optional[InmarsatEngine] = None
        self._last_stats: Optional[InmarsatStats] = None
        self._pub_stop = threading.Event()
        self._pub_thread: Optional[threading.Thread] = None
        self._drain_lock = threading.Lock()

    def set_output_format(self, output_format: str) -> None:
        if output_format not in _VALID_OUTPUT_FORMATS:
            raise ValueError(
                f"output_format must be one of {_VALID_OUTPUT_FORMATS}, got {output_format!r}"
            )
        self._output_format = output_format

    def get_stats(self) -> InmarsatStats:
        if self._engine is not None:
            return self._engine.stats()
        if self._last_stats is not None:
            return self._last_stats
        return InmarsatStats(0, 0, 0, 0.0, 0, 0, 0, 0, False)

    def _format_event(self, json_str: str) -> Any:
        obj = json.loads(json_str)
        if isinstance(obj, dict):
            if self._output_format == OUTPUT_TEXT:
                return pmt.intern(format_pretty_record(obj))
            if self._output_format == OUTPUT_PMT_DICT:
                return _py_to_pmt(obj)
            return _obj_to_json_pdu(obj, self._append_newline)
        return pmt.intern(json_str)

    def _drain_events(self) -> int:
        with self._drain_lock:
            if self._engine is None:
                return 0
            count = 0
            while True:
                ev = self._engine.poll()
                if ev is None:
                    break
                chan, json_str = ev
                msg = self._format_event(json_str)
                port = self._out_port if chan == CHAN_OUT else self._diag_port
                self.message_port_pub(port, msg)
                count += 1
            return count

    def _pub_loop(self) -> None:
        while not self._pub_stop.is_set():
            eng = self._engine
            if eng is None:
                break
            if eng.wait_event(100):
                self._drain_events()

    def start(self) -> bool:
        if self._engine is None:
            self._engine = InmarsatEngine(**self._cfg)
        if self._live and (self._pub_thread is None or not self._pub_thread.is_alive()):
            self._pub_stop.clear()
            self._pub_thread = threading.Thread(
                target=self._pub_loop, name="inmarsat-pub", daemon=True
            )
            self._pub_thread.start()
        return True

    def work(self, input_items, output_items) -> int:
        in0 = input_items[0]
        if self._engine is not None and len(in0) > 0:
            self._engine.push_cf32(in0)
            if not self._live:
                self._drain_events()
        return len(in0)

    def stop(self) -> bool:
        self._pub_stop.set()
        if self._engine is not None:
            if not self._live:
                self._engine.flush()
            else:
                self._engine.stop()
            if self._pub_thread is not None:
                self._pub_thread.join(timeout=1.0)
                self._pub_thread = None
            self._drain_events()
            self._last_stats = self._engine.stats()
            self._engine.close()
            self._engine = None
        return True
