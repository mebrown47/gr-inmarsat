#!/usr/bin/env bash
# Copyright (c) 2026 Mike Brown
# SPDX-License-Identifier: MIT
# One-command user install for gr-inmarsat (no sudo required).
# Works with system GNU Radio 3.10+ (apt/dnf/pacman) and conda/radioconda environments.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$SCRIPT_DIR/build"
NATIVE="${NATIVE:-ON}"
PYTHON="${PYTHON:-python3}"

fail() { echo "ERROR: $*" >&2; exit 1; }

echo "==> Checking prerequisites..."
command -v cmake >/dev/null 2>&1 || fail "cmake not found. On Debian/Ubuntu: sudo apt install build-essential cmake"
command -v "$PYTHON" >/dev/null 2>&1 || fail "$PYTHON not found."
"$PYTHON" -c "import numpy" >/dev/null 2>&1 || fail "numpy not found for $PYTHON."
"$PYTHON" -c "from gnuradio import gr; print('    GNU Radio', gr.version())" 2>/dev/null \
    || fail "GNU Radio Python bindings not found for $PYTHON. Install gnuradio (>= 3.10) or activate radioconda."

echo "==> Building libinmarsat (NATIVE=$NATIVE)..."
cmake -S "$SCRIPT_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release -DNATIVE="$NATIVE"
if command -v nproc >/dev/null 2>&1; then
    JOBS="$(nproc)"
else
    JOBS="$(sysctl -n hw.ncpu 2>/dev/null || echo 4)"
fi
cmake --build "$BUILD_DIR" -j"$JOBS"

LIB_FILE=""
for cand in "$BUILD_DIR/libinmarsat.so" "$BUILD_DIR/libinmarsat.dylib"; do
    if [ -f "$cand" ]; then LIB_FILE="$cand"; break; fi
done
[ -n "$LIB_FILE" ] || fail "Built shared library not found in $BUILD_DIR"

if [ -n "${CONDA_PREFIX:-}" ] || [ -n "${VIRTUAL_ENV:-}" ]; then
    TARGET_SITE="$("$PYTHON" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
else
    TARGET_SITE="$("$PYTHON" -c 'import site; print(site.getusersitepackages())')"
fi

PKG_DIR="$TARGET_SITE/gnuradio/inmarsat"
echo "==> Installing Python package into $PKG_DIR..."
mkdir -p "$TARGET_SITE/gnuradio"
rm -rf "$PKG_DIR"
cp -R "$SCRIPT_DIR/python/gnuradio/inmarsat" "$PKG_DIR"
cp -f "$LIB_FILE" "$PKG_DIR/"

mkdir -p "$HOME/.grc_gnuradio"
cp -f "$SCRIPT_DIR/grc/inmarsat_decoder.block.yml" "$HOME/.grc_gnuradio/inmarsat_decoder.block.yml"
if [ -n "${CONDA_PREFIX:-}" ] && [ -d "$CONDA_PREFIX/share/gnuradio/grc/blocks" ]; then
    cp -f "$SCRIPT_DIR/grc/inmarsat_decoder.block.yml" "$CONDA_PREFIX/share/gnuradio/grc/blocks/inmarsat_decoder.block.yml"
fi

echo "==> Running self-test..."
"$PYTHON" -m gnuradio.inmarsat.selftest

echo ""
echo "Installed gr-inmarsat successfully!"
echo "  Python package : $PKG_DIR"
echo "  GRC block YAML : $HOME/.grc_gnuradio/inmarsat_decoder.block.yml"
echo ""
echo "Next steps:"
echo "  1. Launch gnuradio-companion and find 'Inmarsat L-Band Decoder' under [Inmarsat]"
echo "  2. Or open an example flowgraph:"
echo "       gnuradio-companion $SCRIPT_DIR/examples/inmarsat_rtlsdr_soapy.grc"
echo "       gnuradio-companion $SCRIPT_DIR/examples/inmarsat_udp_soapy.grc"
