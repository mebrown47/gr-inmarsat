#!/usr/bin/env bash
# Copyright (c) 2026 Mike Brown
# SPDX-License-Identifier: MIT
# Cleanly uninstalls gr-inmarsat from user site-packages / active environment and ~/.grc_gnuradio.
set -euo pipefail

PYTHON="${PYTHON:-python3}"

if [ -n "${CONDA_PREFIX:-}" ] || [ -n "${VIRTUAL_ENV:-}" ]; then
    TARGET_SITE="$("$PYTHON" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
else
    TARGET_SITE="$("$PYTHON" -c 'import site; print(site.getusersitepackages())')"
fi

rm -rf "$TARGET_SITE/gnuradio/inmarsat"
rm -f "$HOME/.grc_gnuradio/inmarsat_decoder.block.yml"
rm -f "$HOME/.local/lib/libinmarsat.so" "$HOME/.local/lib/libinmarsat.dylib"

if [ -n "${CONDA_PREFIX:-}" ]; then
    rm -f "$CONDA_PREFIX/share/gnuradio/grc/blocks/inmarsat_decoder.block.yml"
fi

echo "Uninstalled gr-inmarsat."
