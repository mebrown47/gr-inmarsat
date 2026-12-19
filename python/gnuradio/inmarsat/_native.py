# Copyright (c) 2026 Mike Brown
# SPDX-License-Identifier: MIT
"""ctypes bindings for libinmarsat's streaming C11 engine API (core/engine.h)."""

from __future__ import annotations

import ctypes
import ctypes.util
import os
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

CHAN_OUT = 0
CHAN_DIAG = 1


class _InmarsatEngineCfg(ctypes.Structure):
    _fields_ = [
        ("sample_rate", ctypes.c_double),
        ("center_hz", ctypes.c_double),
        ("plan", ctypes.c_char_p),
        ("channels", ctypes.c_char_p),
        ("auto_scan", ctypes.c_int),
        ("scan_period_s", ctypes.c_double),
        ("hide_acks", ctypes.c_int),
        ("emit_data", ctypes.c_int),
        ("emit_bulletins", ctypes.c_int),
        ("raw_blocks", ctypes.c_int),
        ("threads", ctypes.c_int),
        ("live", ctypes.c_int),
        ("start_ms", ctypes.c_double),
        ("stats_s", ctypes.c_double),
        ("source_name", ctypes.c_char_p),
    ]


class _InmarsatEngineStats(ctypes.Structure):
    _fields_ = [
        ("samples_in", ctypes.c_longlong),
        ("dropped_samples", ctypes.c_longlong),
        ("messages_out", ctypes.c_longlong),
        ("processed_s", ctypes.c_double),
        ("num_channels", ctypes.c_int),
        ("num_clusters", ctypes.c_int),
        ("locked_channels", ctypes.c_int),
        ("synced_channels", ctypes.c_int),
        ("has_libacars", ctypes.c_int),
    ]


@dataclass(frozen=True)
class InmarsatStats:
    samples_in: int
    dropped_samples: int
    messages_out: int
    processed_s: float
    num_channels: int
    num_clusters: int
    locked_channels: int
    synced_channels: int
    has_libacars: bool


def find_inmarsat_library(explicit_path: Optional[str] = None) -> str:
    """Locate libinmarsat.so (or .dylib/.dll)."""
    candidates: List[Path] = []
    if explicit_path:
        candidates.append(Path(explicit_path).expanduser())
    env_path = os.environ.get("INMARSAT_LIB_PATH")
    if env_path:
        candidates.append(Path(env_path).expanduser())

    here = Path(__file__).resolve().parent
    lib_names = ("libinmarsat.so", "libinmarsat.dylib", "inmarsat.dll")

    for base in (here, *here.parents[:6]):
        for name in lib_names:
            candidates.append(base / name)
            candidates.append(base / "build" / name)
            candidates.append(base / "lib" / name)

    local_lib = Path.home() / ".local" / "lib"
    for name in lib_names:
        candidates.append(local_lib / name)

    for cand in candidates:
        if cand.is_file():
            return str(cand)

    sys_lib = ctypes.util.find_library("inmarsat")
    if sys_lib:
        return sys_lib

    raise FileNotFoundError(
        "Could not locate libinmarsat.so. Build gr-inmarsat (./install.sh or cmake --build build) "
        "or set INMARSAT_LIB_PATH=/path/to/libinmarsat.so."
    )


def _load_lib(lib_path: Optional[str] = None) -> ctypes.CDLL:
    path = find_inmarsat_library(lib_path)
    lib = ctypes.CDLL(path)

    lib.inmarsat_engine_has_libacars.argtypes = []
    lib.inmarsat_engine_has_libacars.restype = ctypes.c_int

    lib.inmarsat_engine_cfg_default.argtypes = [ctypes.POINTER(_InmarsatEngineCfg)]
    lib.inmarsat_engine_cfg_default.restype = None

    lib.inmarsat_engine_new.argtypes = [
        ctypes.POINTER(_InmarsatEngineCfg),
        ctypes.c_char_p,
        ctypes.c_size_t,
    ]
    lib.inmarsat_engine_new.restype = ctypes.c_void_p

    lib.inmarsat_engine_push_cf32.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_size_t,
    ]
    lib.inmarsat_engine_push_cf32.restype = ctypes.c_int

    lib.inmarsat_engine_poll.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_int),
        ctypes.c_char_p,
        ctypes.c_size_t,
        ctypes.POINTER(ctypes.c_size_t),
    ]
    lib.inmarsat_engine_poll.restype = ctypes.c_int

    lib.inmarsat_engine_wait_event.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.inmarsat_engine_wait_event.restype = ctypes.c_int

    lib.inmarsat_engine_flush.argtypes = [ctypes.c_void_p]
    lib.inmarsat_engine_flush.restype = None

    lib.inmarsat_engine_stop.argtypes = [ctypes.c_void_p]
    lib.inmarsat_engine_stop.restype = None

    lib.inmarsat_engine_stats.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(_InmarsatEngineStats),
    ]
    lib.inmarsat_engine_stats.restype = None

    lib.inmarsat_engine_free.argtypes = [ctypes.c_void_p]
    lib.inmarsat_engine_free.restype = None

    return lib


class InmarsatEngine:
    """High-level Python wrapper over libinmarsat's streaming C engine."""

    def __init__(
        self,
        sample_rate: float = 2.56e6,
        center_hz: float = 1545.5e6,
        plan: str = "i4f3",
        channels: str = "",
        auto_scan: bool = False,
        scan_period_s: float = 30.0,
        hide_acks: bool = False,
        emit_data: bool = False,
        emit_bulletins: bool = False,
        raw_blocks: bool = False,
        threads: int = 0,
        live: bool = True,
        start_ms: float = 0.0,
        stats_s: float = 30.0,
        source_name: str = "gnuradio",
        lib_path: Optional[str] = None,
    ) -> None:
        self._lib = _load_lib(lib_path)
        self._handle: Optional[int] = None
        self._poll_buf = ctypes.create_string_buffer(65536)

        cfg = _InmarsatEngineCfg()
        self._lib.inmarsat_engine_cfg_default(ctypes.byref(cfg))

        self._plan_bytes = (plan or "").encode("utf-8")
        self._chan_bytes = (channels or "").encode("utf-8")
        self._src_bytes = (source_name or "gnuradio").encode("utf-8")

        cfg.sample_rate = float(sample_rate)
        cfg.center_hz = float(center_hz)
        cfg.plan = self._plan_bytes
        cfg.channels = self._chan_bytes
        cfg.auto_scan = 1 if auto_scan else 0
        cfg.scan_period_s = float(scan_period_s)
        cfg.hide_acks = 1 if hide_acks else 0
        cfg.emit_data = 1 if emit_data else 0
        cfg.emit_bulletins = 1 if emit_bulletins else 0
        cfg.raw_blocks = 1 if raw_blocks else 0
        cfg.threads = int(threads)
        cfg.live = 1 if live else 0
        cfg.start_ms = float(start_ms)
        cfg.stats_s = float(stats_s)
        cfg.source_name = self._src_bytes

        err = ctypes.create_string_buffer(512)
        handle = self._lib.inmarsat_engine_new(ctypes.byref(cfg), err, len(err))
        if not handle:
            msg = err.value.decode("utf-8", errors="replace") or "failed to initialize Inmarsat engine"
            raise ValueError(msg)
        self._handle = handle

    def push_cf32(self, samples: np.ndarray) -> int:
        if not self._handle:
            return -1
        arr = np.ascontiguousarray(samples, dtype=np.complex64)
        if arr.size == 0:
            return 0
        ptr = arr.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
        return int(self._lib.inmarsat_engine_push_cf32(self._handle, ptr, arr.size))

    def poll(self) -> Optional[Tuple[int, str]]:
        if not self._handle:
            return None
        chan = ctypes.c_int(0)
        length = ctypes.c_size_t(0)
        rc = self._lib.inmarsat_engine_poll(
            self._handle,
            ctypes.byref(chan),
            self._poll_buf,
            len(self._poll_buf),
            ctypes.byref(length),
        )
        if rc == 0:
            return None
        if rc < 0:
            self._poll_buf = ctypes.create_string_buffer(max(int(length.value), len(self._poll_buf) * 2))
            rc = self._lib.inmarsat_engine_poll(
                self._handle,
                ctypes.byref(chan),
                self._poll_buf,
                len(self._poll_buf),
                ctypes.byref(length),
            )
            if rc <= 0:
                return None
        raw = self._poll_buf.raw[: int(length.value)]
        return int(chan.value), raw.decode("utf-8")

    def wait_event(self, timeout_ms: int = 100) -> bool:
        if not self._handle:
            return False
        return bool(self._lib.inmarsat_engine_wait_event(self._handle, int(timeout_ms)))

    def flush(self) -> None:
        if self._handle:
            self._lib.inmarsat_engine_flush(self._handle)

    def stop(self) -> None:
        if self._handle:
            self._lib.inmarsat_engine_stop(self._handle)

    def stats(self) -> InmarsatStats:
        if not self._handle:
            return InmarsatStats(0, 0, 0, 0.0, 0, 0, 0, 0, False)
        st = _InmarsatEngineStats()
        self._lib.inmarsat_engine_stats(self._handle, ctypes.byref(st))
        return InmarsatStats(
            samples_in=int(st.samples_in),
            dropped_samples=int(st.dropped_samples),
            messages_out=int(st.messages_out),
            processed_s=float(st.processed_s),
            num_channels=int(st.num_channels),
            num_clusters=int(st.num_clusters),
            locked_channels=int(st.locked_channels),
            synced_channels=int(st.synced_channels),
            has_libacars=bool(st.has_libacars),
        )

    def close(self) -> None:
        if self._handle:
            handle = self._handle
            self._handle = None
            self._lib.inmarsat_engine_free(handle)

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass
