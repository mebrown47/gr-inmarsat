// Copyright (c) 2026 Mike Brown
// SPDX-License-Identifier: MIT
// Inmarsat L-band channel wrapper: Aero-H+ 10.5k OQPSK, Aero-L 600/1200 MSK, STD-C BPSK EGC.
// Decoupled from global I/O sinks via channel_opts_t.emit_fn for re-entrant library use.
#include "channel.h"
#include "aero.h"
#include "apps.h"
#include "demod.h"
#include "jbuf.h"
#include "stdc.h"

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RECENT 256
#define RECENT_MS (60 * 60 * 1000.0)

struct channel {
	channel_kind_t kind;
	double freq_hz;
	channel_opts_t opts;
	char sat[24];
	int found;
	psk_t *psk;
	msk_t *msk;
	aero_t *aero;
	stdc_t *stdc_diff, *stdc_coh;
	float prev_re, prev_im;
	float *tmp;
	size_t tmpcap;
	double now;
	int have_station, les;
	char station[48];
	struct { char key[96]; double at; } recent[RECENT];
	int recent_next;
	long egc_count;
	long last_frames;
	double progress_ms;
	int fails;
	double rest_until;
	double tally_frame_ms;
	struct { char sat[24]; int n; } votes[4];
	int nvotes, total_votes;
	char last_voter[8];
};

static pthread_mutex_t apps_lock = PTHREAD_MUTEX_INITIALIZER;

// Satellite attribution across channels (for --scan discovered carriers).
#define SAT_VOTES 3
#define AES_RECENT_MS (60 * 60 * 1000.0)
#define AES_SLOTS 4096
static pthread_mutex_t sat_lock = PTHREAD_MUTEX_INITIALIZER;
static struct { char region[16], sat[24]; } regions[16];
static int nregions;
static struct { char aes[8], sat[24]; double t; } aes_sat[AES_SLOTS];

static int unknown_sat(const channel_t *c) { return !strcmp(c->sat, "?"); }

static void set_sat(channel_t *c, const char *sat) {
	char tmp[24];
	snprintf(tmp, sizeof tmp, "%s", sat);
	memcpy(c->sat, tmp, sizeof tmp);
}

static void learn_region(channel_t *c, const char *region) {
	pthread_mutex_lock(&sat_lock);
	int i;
	for (i = 0; i < nregions; i++) if (!strcmp(regions[i].region, region)) break;
	if (!unknown_sat(c) && !c->found) {
		if (i == nregions && nregions < 16) nregions++;
		if (i < 16) {
			snprintf(regions[i].region, sizeof regions[i].region, "%s", region);
			snprintf(regions[i].sat, sizeof regions[i].sat, "%s", c->sat);
		}
	} else if (unknown_sat(c) && i < nregions) {
		set_sat(c, regions[i].sat);
	}
	pthread_mutex_unlock(&sat_lock);
}

static unsigned aes_slot(const char *aes) {
	unsigned h = 2166136261u;
	for (; *aes; aes++) h = (h ^ (unsigned char)*aes) * 16777619u;
	return h % AES_SLOTS;
}

static void learn_aircraft(channel_t *c, const char *aes) {
	pthread_mutex_lock(&sat_lock);
	unsigned k = aes_slot(aes);
	if (!unknown_sat(c) && !c->found) {
		snprintf(aes_sat[k].aes, sizeof aes_sat[k].aes, "%s", aes);
		snprintf(aes_sat[k].sat, sizeof aes_sat[k].sat, "%s", c->sat);
		aes_sat[k].t = c->now;
	} else if (unknown_sat(c) && !strcmp(aes_sat[k].aes, aes) &&
	           c->now - aes_sat[k].t < AES_RECENT_MS && strcmp(c->last_voter, aes)) {
		snprintf(c->last_voter, sizeof c->last_voter, "%s", aes);
		int i;
		for (i = 0; i < c->nvotes; i++) if (!strcmp(c->votes[i].sat, aes_sat[k].sat)) break;
		if (i == c->nvotes && c->nvotes < 4) {
			snprintf(c->votes[i].sat, sizeof c->votes[i].sat, "%s", aes_sat[k].sat);
			c->votes[i].n = 0;
			c->nvotes++;
		}
		if (i < 4) c->votes[i].n++;
		c->total_votes++;
		for (i = 0; i < c->nvotes; i++) {
			if (c->votes[i].n >= SAT_VOTES && c->votes[i].n * 5 >= c->total_votes * 4) {
				set_sat(c, c->votes[i].sat);
				break;
			}
		}
	}
	pthread_mutex_unlock(&sat_lock);
}

static les_tdm_t les_tdms[128];
static int nles_tdms;
static pthread_mutex_t les_lock = PTHREAD_MUTEX_INITIALIZER;

int channel_les_tdms(les_tdm_t *out, int max) {
	pthread_mutex_lock(&les_lock);
	int n = nles_tdms < max ? nles_tdms : max;
	memcpy(out, les_tdms, (size_t)n * sizeof *out);
	pthread_mutex_unlock(&les_lock);
	return n;
}

static void note_les_tdm(const channel_t *c, const stdc_sig_t *g) {
	if (g->dl_mhz < 1525 || g->dl_mhz > 1560 || g->les < 0) return;
	pthread_mutex_lock(&les_lock);
	int seen = 0;
	for (int i = 0; i < nles_tdms && !seen; i++)
		seen = !strcmp(les_tdms[i].sat, c->sat) && les_tdms[i].les == g->les &&
		       fabs(les_tdms[i].mhz - g->dl_mhz) < 0.0005;
	if (!seen && nles_tdms < (int)(sizeof les_tdms / sizeof les_tdms[0])) {
		les_tdm_t *t = &les_tdms[nles_tdms++];
		snprintf(t->sat, sizeof t->sat, "%s", c->sat);
		t->les = g->les;
		t->mhz = g->dl_mhz;
	}
	pthread_mutex_unlock(&les_lock);
}

static void emit_json(const channel_t *c, const char *json) {
	if (c->opts.emit_fn && json) c->opts.emit_fn(c->opts.emit_user, json);
}

int channel_kind_parse(const char *s) {
	if (!s) return -1;
	if (!strcmp(s, "stdc")) return CH_STDC;
	if (!strcmp(s, "aero") || !strcmp(s, "aeroh") || !strcmp(s, "aero10500")) return CH_AERO_H;
	if (!strcmp(s, "aerol600") || !strcmp(s, "aerol")) return CH_AERO_L600;
	if (!strcmp(s, "aerol1200")) return CH_AERO_L1200;
	return -1;
}

const char *channel_kind_name(channel_kind_t k) {
	static const char *names[] = {"stdc", "aero", "aerol600", "aerol1200"};
	return names[k];
}

static int aero_rate(channel_kind_t k) {
	return k == CH_AERO_L600 ? 600 : k == CH_AERO_L1200 ? 1200 : 10500;
}

static void record_head(jbuf_t *b, const channel_t *c, const char *key,
                        const char *decoder, const char *type, int link) {
	jb_raw(b, "{\"v\":1");
	jb_key(b, "key"); jb_str(b, key);
	jb_key(b, "decoder"); jb_str(b, decoder);
	jb_key(b, "type"); jb_str(b, type);
	jb_key(b, "link"); jb_raw(b, link ? "true" : "false");
	jb_key(b, "firstSeen"); jb_printf(b, "%.0f", c->now);
	jb_key(b, "lastSeen"); jb_printf(b, "%.0f", c->now);
	jb_key(b, "count"); jb_raw(b, "1");
	jb_key(b, "source"); jb_raw(b, "{");
	jb_key(b, "kind"); jb_str(b, c->opts.source_kind ? c->opts.source_kind : "sdr");
	jb_key(b, "name"); jb_str(b, c->opts.source_name ? c->opts.source_name : "gnuradio");
	jb_raw(b, "}");
	jb_key(b, "freqHz"); jb_printf(b, "%.0f", c->freq_hz);
}

static void on_acars(const aero_acars_t *m, void *user) {
	channel_t *c = user;
	int ack = !strcmp(m->label, "_d");
	learn_aircraft(c, m->aes);
	if (ack && c->opts.hide_acks) return;

	apps_t apps;
	int has_app = 0;
	if (m->text[0]) {
		pthread_mutex_lock(&apps_lock);
		has_app = apps_decode(m->label, m->text, 1, &apps);
		pthread_mutex_unlock(&apps_lock);
	}
	const char *reg = m->reg;
	while (*reg == '.') reg++;
	char block[2] = {m->block, 0};
	char key[96], h[8], to[32], from[16];
	fnv36(m->text, h);
	snprintf(key, sizeof key, "aero:%s:%s:%c:%s", m->aes, m->label, m->block, h);
	snprintf(from, sizeof from, "GES %s", m->ges);
	if (*reg) snprintf(to, sizeof to, "%s", reg);
	else snprintf(to, sizeof to, "AES %s", m->aes);

	jbuf_t b = {0};
	record_head(&b, c, key, "aero", "acars", ack || (!m->text[0] && !has_app));
	jb_key(&b, "aircraft"); jb_raw(&b, "{");
	jb_key(&b, "reg"); jb_str(&b, *reg ? reg : NULL);
	jb_key(&b, "flight"); jb_raw(&b, "null");
	jb_key(&b, "address"); jb_str(&b, m->aes);
	jb_raw(&b, "}");
	jb_key(&b, "ground"); jb_raw(&b, "{");
	jb_key(&b, "id"); jb_str(&b, m->ges);
	jb_key(&b, "name"); jb_raw(&b, "null}");
	jb_key(&b, "from"); jb_str(&b, from);
	jb_key(&b, "to"); jb_str(&b, to);
	jb_key(&b, "label"); jb_str(&b, m->label);
	jb_key(&b, "block"); jb_str(&b, block);
	jb_key(&b, "app");
	if (has_app) {
		jb_raw(&b, "{");
		jb_key(&b, "kind"); jb_str(&b, apps.kind);
		jb_key(&b, "summary"); jb_str(&b, apps.summary);
		jb_key(&b, "error"); jb_raw(&b, apps.error ? "true}" : "false}");
	} else {
		jb_raw(&b, "null");
	}
	jb_key(&b, "position");
	if (has_app && apps.has_pos) {
		jb_printf(&b, "{\"lat\":%.6f,\"lon\":%.6f", apps.lat, apps.lon);
		if (apps.has_alt) jb_printf(&b, ",\"alt\":%.0f", apps.alt);
		jb_raw(&b, "}");
	} else {
		jb_raw(&b, "null");
	}
	jb_key(&b, "text"); jb_str(&b, m->text);
	jb_key(&b, "decode");
	if (has_app) {
		jb_raw(&b, "{");
		jb_key(&b, "tree"); jb_raw(&b, apps.json);
		jb_key(&b, "text"); jb_str(&b, apps.text);
		jb_raw(&b, "}");
	} else {
		jb_raw(&b, "null");
	}
	char mode[2] = {m->mode, 0}, tak[2] = {m->tak, 0};
	jb_key(&b, "meta"); jb_raw(&b, "{");
	jb_key(&b, "mode"); jb_str(&b, mode);
	jb_key(&b, "tak"); jb_str(&b, tak);
	jb_key(&b, "rate"); jb_printf(&b, "%d", aero_rate(c->kind));
	jb_key(&b, "sat"); jb_str(&b, c->sat);
	jb_key(&b, "channel"); jb_str(&b, channel_kind_name(c->kind));
	jb_key(&b, "more"); jb_raw(&b, m->more ? "true" : "false");
	jb_raw(&b, "}}");

	emit_json(c, b.s);
	jb_free(&b);
	if (has_app) apps_free(&apps);
}

static void on_aero_data(const char *aes, const char *ges, const uint8_t *d, int len, void *user) {
	channel_t *c = user;
	if (!c->opts.emit_data) return;
	char *hex = malloc((size_t)len * 3 + 1);
	if (!hex) return;
	int n = 0;
	for (int i = 0; i < len; i++) n += sprintf(hex + n, "%s%02x", i ? " " : "", d[i]);
	char key[64], h[8];
	fnv36(hex, h);
	snprintf(key, sizeof key, "aero:data:%s:%s", aes, h);
	jbuf_t b = {0};
	record_head(&b, c, key, "aero", "data", 0);
	jb_key(&b, "aircraft"); jb_raw(&b, "{\"reg\":null,\"flight\":null,\"address\":");
	jb_str(&b, aes); jb_raw(&b, "}");
	jb_key(&b, "ground"); jb_raw(&b, "{\"id\":"); jb_str(&b, ges); jb_raw(&b, ",\"name\":null}");
	jb_key(&b, "text"); jb_str(&b, hex);
	jb_key(&b, "meta"); jb_printf(&b, "{\"rate\":%d,\"sat\":", aero_rate(c->kind));
	jb_str(&b, c->sat); jb_raw(&b, "}}");
	emit_json(c, b.s);
	jb_free(&b);
	free(hex);
}

static void on_egc(const stdc_egc_t *e, void *user) {
	channel_t *c = user;
	char key[64], h[8], dedupe[96];
	snprintf(key, sizeof key, "stdc:egc:%d:%d", e->service, e->id);
	fnv36(e->text, h);
	snprintf(dedupe, sizeof dedupe, "%s:%s", key, h);
	for (int i = 0; i < RECENT; i++)
		if (c->recent[i].at && c->now - c->recent[i].at < RECENT_MS && !strcmp(c->recent[i].key, dedupe))
			return;
	snprintf(c->recent[c->recent_next].key, sizeof c->recent[0].key, "%s", dedupe);
	c->recent[c->recent_next].at = c->now;
	c->recent_next = (c->recent_next + 1) % RECENT;
	c->egc_count++;

	jbuf_t b = {0};
	record_head(&b, c, key, "stdc", "egc", 0);
	jb_key(&b, "aircraft"); jb_raw(&b, "null");
	jb_key(&b, "ground");
	if (c->have_station) {
		jb_printf(&b, "{\"id\":%d", c->les);
		jb_key(&b, "name"); jb_str(&b, c->station);
		jb_raw(&b, "}");
	} else {
		jb_raw(&b, "null");
	}
	jb_key(&b, "from"); jb_str(&b, c->have_station ? c->station : "");
	jb_key(&b, "to"); jb_str(&b, "");
	jb_key(&b, "label"); jb_str(&b, "");
	jb_key(&b, "block"); jb_str(&b, "");
	jb_key(&b, "service"); jb_str(&b, e->service_name);
	jb_key(&b, "priority"); jb_str(&b, e->priority);
	jb_key(&b, "egcId"); jb_printf(&b, "%d", e->id);
	jb_key(&b, "parts"); jb_printf(&b, "%d", e->parts);
	jb_key(&b, "complete"); jb_raw(&b, e->complete ? "true" : "false");
	jb_key(&b, "app"); jb_raw(&b, "null");
	jb_key(&b, "position"); jb_raw(&b, "null");
	jb_key(&b, "text"); jb_str(&b, e->text);
	jb_key(&b, "decode"); jb_raw(&b, "null");
	jb_key(&b, "meta"); jb_printf(&b, "{\"serviceCode\":%d,\"repetition\":%d,\"sat\":",
	                              e->service, e->repetition);
	jb_str(&b, c->sat); jb_raw(&b, "}}");
	emit_json(c, b.s);
	jb_free(&b);
}

static void on_stdc_frame(const unsigned *counts, const unsigned *bytes,
                          const stdc_sig_t *sigs, int nsigs,
                          const stdc_msgpkt_t *msgs, int nmsgs, void *user) {
	(void)counts; (void)bytes; (void)msgs; (void)nmsgs;
	channel_t *c = user;
	if (c->tally_frame_ms && c->now - c->tally_frame_ms < 4000) return;
	c->tally_frame_ms = c->now;
	for (int i = 0; i < nsigs; i++) {
		if (sigs[i].dl_mhz > 0) note_les_tdm(c, &sigs[i]);
	}
}

static void on_bulletin(const stdc_bulletin_t *e, void *user) {
	channel_t *c = user;
	c->have_station = 1;
	c->les = e->les;
	snprintf(c->station, sizeof c->station, "%s · LES %d", e->satellite, e->les);
	learn_region(c, e->satellite);
	if (!c->opts.emit_bulletins) return;
	char key[48];
	snprintf(key, sizeof key, "stdc:bb:%d", e->frame_number);
	jbuf_t b = {0};
	record_head(&b, c, key, "stdc", "bulletin", 1);
	jb_key(&b, "ground"); jb_printf(&b, "{\"id\":%d", e->les);
	jb_key(&b, "name"); jb_str(&b, c->station); jb_raw(&b, "}");
	jb_key(&b, "meta");
	jb_printf(&b, "{\"frameNumber\":%d,\"utcSeconds\":%.2f,\"satellite\":",
	          e->frame_number, e->utc_seconds);
	jb_str(&b, e->satellite);
	jb_printf(&b, ",\"version\":%d,\"sat\":", e->version);
	jb_str(&b, c->sat);
	jb_raw(&b, "}}");
	emit_json(c, b.s);
	jb_free(&b);
}

channel_t *channel_new(channel_kind_t kind, double freq_hz, const char *sat, int found,
                       double center_hz, double rate, const channel_opts_t *opts) {
	channel_t *c = calloc(1, sizeof *c);
	if (!c) return NULL;
	c->kind = kind;
	c->freq_hz = freq_hz;
	if (opts) c->opts = *opts;
	c->found = found;
	snprintf(c->sat, sizeof c->sat, "%s", sat && *sat ? sat : "?");
	double offset = freq_hz - center_hz;
	switch (kind) {
	case CH_STDC:
		c->psk = psk_new(PSK_BPSK, 1200, rate, offset, 1);
		c->stdc_diff = stdc_new(on_egc, on_bulletin, c);
		c->stdc_coh = stdc_new(on_egc, on_bulletin, c);
		stdc_set_frame_cb(c->stdc_diff, on_stdc_frame);
		stdc_set_frame_cb(c->stdc_coh, on_stdc_frame);
		stdc_set_content(c->stdc_diff, 0);
		stdc_set_content(c->stdc_coh, 0);
		break;
	case CH_AERO_H:
		c->psk = psk_new(PSK_OQPSK, 5250, rate, offset, 0);
		c->aero = aero_new(10500, on_acars, on_aero_data, c);
		break;
	case CH_AERO_L600:
	case CH_AERO_L1200:
		c->msk = msk_new(aero_rate(kind), rate, offset, 0);
		c->aero = aero_new(aero_rate(kind), on_acars, on_aero_data, c);
		break;
	}
	if (c->aero) aero_set_raw_blocks(c->aero, c->opts.raw_blocks);
	return c;
}

void channel_free(channel_t *c) {
	if (!c) return;
	psk_free(c->psk);
	msk_free(c->msk);
	aero_free(c->aero);
	stdc_free(c->stdc_diff);
	stdc_free(c->stdc_coh);
	free(c->tmp);
	free(c);
}

#define AERO_H_RESEARCH_MS 20000.0
#define AERO_L_RESEARCH_MS 40000.0
#define AERO_FAILS_BEFORE_REST 3
#define AERO_REST_MS 60000.0
#define AERO_REST_MAX_MS 300000.0

void channel_process(channel_t *c, const float *iq, int n, double now_ms) {
	if (!c->progress_ms) c->progress_ms = now_ms;
	c->now = now_ms;
	if (c->aero) {
		if (now_ms < c->rest_until) return;
		long frames = aero_stats(c->aero).frames;
		demod_status_t d = c->msk ? msk_status(c->msk) : psk_status(c->psk);
		if (frames != c->last_frames) {
			c->last_frames = frames;
			c->progress_ms = now_ms;
			c->fails = 0;
		} else if (!d.acquired) {
			c->progress_ms = now_ms;
		} else if (now_ms - c->progress_ms > (c->msk ? AERO_L_RESEARCH_MS : AERO_H_RESEARCH_MS)) {
			if (c->msk) msk_restart(c->msk);
			else psk_restart(c->psk);
			c->progress_ms = now_ms;
			if (++c->fails >= AERO_FAILS_BEFORE_REST) {
				int sh = c->fails - AERO_FAILS_BEFORE_REST;
				if (sh > 8) sh = 8;
				double rest = AERO_REST_MS * (double)(1 << sh);
				if (rest > AERO_REST_MAX_MS) rest = AERO_REST_MAX_MS;
				c->rest_until = now_ms + rest;
				c->progress_ms = c->rest_until;
				return;
			}
		}
	}
	const float *s;
	if (c->msk) {
		int k = msk_process(c->msk, iq, n, &s);
		if (k) aero_feed_bits(c->aero, s, k);
	} else if (c->aero) {
		int k = psk_process(c->psk, iq, n, &s);
		if (k) aero_feed_symbols(c->aero, s, k);
	} else {
		int k = psk_process(c->psk, iq, n, &s);
		if (!k) return;
		c->tmp = dsp_reserve(c->tmp, &c->tmpcap, (size_t)2 * (size_t)k, sizeof(float));
		float *diff = c->tmp, *coh = c->tmp + k;
		for (int i = 0; i < k; i++) {
			float r = s[2 * i], q = s[2 * i + 1];
			diff[i] = r * c->prev_re + q * c->prev_im;
			coh[i] = r;
			c->prev_re = r;
			c->prev_im = q;
		}
		stdc_feed(c->stdc_diff, diff, k, now_ms);
		stdc_feed(c->stdc_coh, coh, k, now_ms);
	}
}

void channel_flush(channel_t *c) {
	if (c && c->stdc_diff) {
		stdc_flush(c->stdc_diff);
		stdc_flush(c->stdc_coh);
	}
}

double channel_freq(const channel_t *c) { return c->freq_hz; }
channel_kind_t channel_kind(const channel_t *c) { return c->kind; }

void channel_info(const channel_t *c, channel_info_t *i) {
	demod_status_t d = c->msk ? msk_status(c->msk) : psk_status(c->psk);
	*i = (channel_info_t){
		.freq = c->freq_hz,
		.sat = c->sat,
		.type = channel_kind_name(c->kind),
		.found = c->found,
		.acquired = d.acquired,
		.locked = d.locked,
		.snr_db = d.snr_db,
		.offset_hz = d.offset_hz,
		.les = -1,
		.resting = c->now < c->rest_until,
	};
	if (c->aero) {
		aero_stats_t a = aero_stats(c->aero);
		i->synced = a.synced;
		i->ber = a.ber;
		i->frames = a.frames;
		i->units_ok = a.su_ok;
		i->units_bad = a.su_bad;
		i->messages = a.messages;
	} else {
		stdc_stats_t a = stdc_stats(c->stdc_diff), b = stdc_stats(c->stdc_coh);
		const stdc_stats_t *best = a.synced || (!b.synced && a.frames >= b.frames) ? &a : &b;
		i->synced = best->synced;
		i->ber = best->ber;
		i->frames = best->frames;
		i->units_ok = best->packets_ok;
		i->units_bad = best->packets_bad;
		i->messages = c->egc_count;
		if (c->have_station) {
			i->les = c->les;
			snprintf(i->station, sizeof i->station, "%s", c->station);
		}
	}
}
