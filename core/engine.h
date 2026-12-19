// Copyright (c) 2026 Mike Brown
// SPDX-License-Identifier: MIT
// Streaming C11 engine API for libinmarsat: push interleaved float32 IQ (fc32),
// poll decoded Inmarsat Aero ACARS/CPDLC/ADS-C, STD-C EGC, and channel telemetry events.
#ifndef INMARSAT_ENGINE_H
#define INMARSAT_ENGINE_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct inmarsat_engine inmarsat_engine_t;

// Event channel IDs returned by inmarsat_engine_poll().
#define INMARSAT_CHAN_OUT  0   // Decoded ACARS / CPDLC / ADS-C / STD-C EGC / data / bulletin JSON
#define INMARSAT_CHAN_DIAG 1   // Periodic per-channel lock/SNR/BER telemetry & scan add/drop events

typedef struct {
	double sample_rate;      // Input IQ sample rate in Hz (default 2.56e6)
	double center_hz;        // Input SDR centre frequency in Hz (default 1545.5e6)
	const char *plan;        // Satellite plan: "", "none", "i4f3", "i3f5", "alphasat", "all" (default "i4f3")
	const char *channels;    // Extra/manual channels: "1545.1697:aerol600,1546.005:aero" or "0:aerol600"
	int auto_scan;           // Enable automatic spectrum carrier discovery (--scan, default 0)
	double scan_period_s;    // Spectrum averaging period for auto_scan in seconds (default 30.0)
	int hide_acks;           // Hide empty ACARS _d link ACKs (default 0)
	int emit_data;           // Emit Aero user data packets (default 0)
	int emit_bulletins;      // Emit STD-C bulletin board frames (default 0)
	int raw_blocks;          // Emit raw Aero ACARS blocks without multi-block reassembly (default 0)
	int threads;             // Worker threads (0 = auto)
	int live;                // 1 = non-blocking live SDR ring buffer; 0 = synchronous file playback (default 1)
	double start_ms;         // Epoch ms of sample 0 (0 = current wall clock)
	double stats_s;          // Periodic telemetry interval on DIAG channel in seconds (0 = disabled, default 30.0)
	const char *source_name; // Source label in JSON records (default "gnuradio")
} inmarsat_engine_cfg_t;

typedef struct {
	long long samples_in;
	long long dropped_samples;
	long long messages_out;
	double processed_s;
	int num_channels;
	int num_clusters;
	int locked_channels;
	int synced_channels;
	int has_libacars;
} inmarsat_engine_stats_t;

// Returns 1 if built with libacars-2 (CPDLC / ADS-C decoding), 0 otherwise.
int inmarsat_engine_has_libacars(void);

// Populate cfg with defaults.
void inmarsat_engine_cfg_default(inmarsat_engine_cfg_t *cfg);

// Create and start a streaming Inmarsat L-band decoder engine.
// Returns NULL on invalid configuration (writes reason into errbuf if non-NULL).
inmarsat_engine_t *inmarsat_engine_new(const inmarsat_engine_cfg_t *cfg, char *errbuf, size_t errcap);

// Push n_complex interleaved float32 IQ samples (2 * n_complex floats: I0, Q0, I1, Q1, ...).
// Matches GNU Radio gr_complex / NumPy complex64 memory layout.
// Returns 0 on success, 1 if samples were dropped in live mode, -1 on error/stopped.
int inmarsat_engine_push_cf32(inmarsat_engine_t *e, const float *iq, size_t n_complex);

// Pop the oldest pending JSON event into buf (NUL-terminated).
// Returns 1 if popped, 0 if empty, -1 if buf_cap is too small (*len_out receives required size).
int inmarsat_engine_poll(inmarsat_engine_t *e, int *channel_out, char *buf, size_t buf_cap, size_t *len_out);

// Wait up to timeout_ms ms for an event (or stop/flush). Returns 1 if an event is queued, 0 otherwise.
int inmarsat_engine_wait_event(inmarsat_engine_t *e, int timeout_ms);

// Drain buffered samples and flush all channels (e.g. final reassembled STD-C EGC packets).
void inmarsat_engine_flush(inmarsat_engine_t *e);

// Stop live worker thread promptly.
void inmarsat_engine_stop(inmarsat_engine_t *e);

// Snapshot engine counters.
void inmarsat_engine_stats(inmarsat_engine_t *e, inmarsat_engine_stats_t *out);

// Stop (if running) and free all engine resources.
void inmarsat_engine_free(inmarsat_engine_t *e);

#ifdef __cplusplus
}
#endif

#endif
