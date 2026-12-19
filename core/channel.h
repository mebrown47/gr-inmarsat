// Copyright (c) 2026 Mike Brown
// SPDX-License-Identifier: MIT
// A decoded Inmarsat L-band channel: one carrier, its demodulator/decoder, and JSON emit callback.
#ifndef INMARSAT_CHANNEL_H
#define INMARSAT_CHANNEL_H

typedef enum { CH_STDC, CH_AERO_H, CH_AERO_L600, CH_AERO_L1200 } channel_kind_t;

typedef struct {
	double freq;
	const char *sat;
	const char *type;
	int found;
	int acquired;
	int locked;
	int synced;
	int resting;
	double snr_db;
	double offset_hz;
	double ber;
	long frames;
	long units_ok;
	long units_bad;
	long messages;
	int les;
	char station[48];
} channel_info_t;

typedef void (*channel_emit_fn)(void *user, const char *json);

typedef struct {
	const char *source_kind;
	const char *source_name;
	int hide_acks;
	int emit_data;
	int emit_bulletins;
	int raw_blocks;
	channel_emit_fn emit_fn;
	void *emit_user;
} channel_opts_t;

typedef struct channel channel_t;

// Parses "stdc", "aero" (Aero-H+ 10.5k), "aerol600", "aerol1200"; -1 if unknown.
int channel_kind_parse(const char *name);
const char *channel_kind_name(channel_kind_t k);

channel_t *channel_new(channel_kind_t kind, double freq_hz, const char *sat, int found,
                       double center_hz, double rate, const channel_opts_t *opts);
void channel_free(channel_t *c);
void channel_process(channel_t *c, const float *iq, int n, double now_ms);
void channel_flush(channel_t *c);
void channel_info(const channel_t *c, channel_info_t *info);
double channel_freq(const channel_t *c);
channel_kind_t channel_kind(const channel_t *c);

// LES TDM downlinks discovered from STD-C signalling channels.
typedef struct { char sat[24]; int les; double mhz; } les_tdm_t;
int channel_les_tdms(les_tdm_t *out, int max);

#endif
