# gr-inmarsat

**GNU Radio 3.10 Out-Of-Tree (OOT) multi-channel decoder block for Inmarsat L-band downlinks** — MIT-licensed C11 DSP core with zero FFTW3 or external DSP dependencies (optional `libacars-2` for FANS-1/A CPDLC & ADS-C).

Replace an entire chain of JAERO / Scytale-C instances with a single GNU Radio Companion block:

```text
[Any SDR / File Source (complex)] ---> [Inmarsat L-Band Decoder] --out---> [Message Debug / Socket PDU / ZMQ / File]
                                                                 --diag--> [Channel Lock / SNR / BER & Auto-Scan]
```

## Supported Services (All Simultaneously)

| Channel Type | Service | Modulation / Rate | Bandwidth |
| --- | --- | --- | --- |
| `aero` | Aero-H+ P-channel (ACARS, CPDLC, ADS-C) | 10.5 kbit/s OQPSK | ~10 kHz |
| `aerol1200` | Aero-L P-channel (ACARS, CPDLC, ADS-C) | 1200 bit/s MSK | ~1.8 kHz |
| `aerol600` | Aero-L P-channel (ACARS, CPDLC, ADS-C) | 600 bit/s MSK | ~0.9 kHz |
| `stdc` | STD-C NCS TDM (SafetyNET / FleetNET EGC) | 1200 Bd BPSK | ~2.5 kHz |

## Features

- **Satellite Plans + Manual Channels + Auto-Scan:**
  - Pick a built-in satellite plan (`i4f3` 98°W Americas, `i3f5` 54°W Atlantic, `alphasat` 25°E Europe/Africa, or `all`), enter manual carriers (`"1545.1697:aerol600, 1546.005:aero"`), tune a single baseband channel (`"0:aerol600"`), or enable **Auto-Scan Carriers** to discover active signals automatically.
- **Clustered multi-channel DSP:** Nearby carriers share a single first-stage decimating front end, keeping CPU low even with 15+ simultaneous channels.
- **Optional `libacars-2` integration:** Automatically detected at build time to decode FANS-1/A CPDLC, ADS-C (with lat/lon/altitude), and ARINC 622 applications. Without `libacars-2`, plain ACARS text and STD-C EGC still decode with zero third-party dependencies (`libm` + `libc` only).
- **Three output formats (GRC dropdown):**
  - **`Pretty Text`** — clean human-readable ACARS / CPDLC / EGC cards for `Message Debug` (`print`).
  - **`PMT Dict`** — native GNU Radio PMT dictionaries for custom Python/GR message blocks.
  - **`JSON PDU`** — UTF-8 JSON `u8vector` PDU (`cons(meta, u8vector)`) ready for `Socket PDU` (UDP/TCP), `ZMQ PUB Message Sink`, or `PDU to Tagged Stream -> File Sink`.

## Quick Install (Linux / Raspberry Pi / radioconda)

Requires GNU Radio `>= 3.10`, `cmake`, a C11 compiler (`gcc`/`clang`), and `numpy`. Optional: `libacars-2` (`pkg-config libacars-2`) for CPDLC/ADS-C expansion.

```bash
sudo apt install build-essential cmake gnuradio
```

Build and install for your user (no `sudo` needed):
```bash
git clone https://github.com/mebrown47/gr-inmarsat.git
cd gr-inmarsat
./install.sh
```

Verify installation (including real off-air I-4 F3 Aero-L 600 + CPDLC decoding):
```bash
python3 -m gnuradio.inmarsat.selftest
python3 tests/test_inmarsat_oot.py
```

Uninstall cleanly at any time:
```bash
./uninstall.sh
```

## Quick Start in GNU Radio Companion

```bash
# Offline demo (no SDR needed! Plays bundled 34 s I-4 F3 Aero-L 600 + CPDLC capture)
gnuradio-companion examples/inmarsat_file_sample.grc

# Live RTL-SDR -> Pretty Text printed straight to console
gnuradio-companion examples/inmarsat_rtlsdr_soapy.grc

# Live SDR -> JSON PDU over UDP (listen with: nc -ul 5555)
gnuradio-companion examples/inmarsat_udp_soapy.grc
```

Or run the headless file demo script directly (defaults to the bundled sample recording [aerol600-i4f3-12k5.cs8](tests/data/aerol600-i4f3-12k5.cs8)):
```bash
python3 examples/inmarsat_file_demo.py --hide-acks
```

## Recommended Center Frequencies (2.56 MS/s RTL-SDR / 2.5+ MS/s SDR)

| Target | Center Freq | Plan | Notes |
| --- | --- | --- | --- |
| I-4 F3 Aero-L + Aero-H+ (Americas) | `1545.5 MHz` | `i4f3` | Covers `1545.0–1545.2` (Aero-L) and `1546.0–1546.1 MHz` (Aero-H+) at once |
| I-4 F3 STD-C EGC (Americas) | `1538.5 MHz` | `i4f3` | Covers `1537.700` NCS + `1539.5–1539.7 MHz` LES TDMs |
| I-3 F5 Aero-H+ (Atlantic) | `1546.0 MHz` | `i3f5` | `1546.055` and `1546.070 MHz` |
| I-3 F5 STD-C EGC (Atlantic) | `1540.5 MHz` | `i3f5` | Covers `1541.450` NCS + `1539.5–1539.7 MHz` LES TDMs |
| Alphasat STD-C EGC (Europe/Africa) | `1537.5 MHz` | `alphasat` | `1537.100 MHz` NCS (kept 400 kHz off SDR DC spike) |

## License

MIT License — see [LICENSE](LICENSE) and [NOTICE](NOTICE).
