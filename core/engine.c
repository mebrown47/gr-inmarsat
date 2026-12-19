// Copyright (c) 2026 Mike Brown
// SPDX-License-Identifier: MIT
// Self-contained streaming Inmarsat L-band engine: multi-channel cluster decimation,
// Aero-H+/Aero-L/STD-C decoding, optional --scan carrier discovery, and lock-free-friendly
// GNU Radio push/poll interface.
#define _GNU_SOURCE
#include "engine.h"

#include <ctype.h>
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "apps.h"
#include "channel.h"
#include "cluster.h"
#include "jbuf.h"
#include "plans.h"
#include "scan.h"

#define MAX_CHANNELS 64
#define MAX_CLUSTERS 32
#define MAX_TRIALS   4
#define IDLE_DROP_S  900.0
#define IGNORE_S     1800.0
#define MAX_EVENTS   16384

static double wall_ms(void) {
	struct timespec ts;
	clock_gettime(CLOCK_REALTIME, &ts);
	return ts.tv_sec * 1e3 + ts.tv_nsec * 1e-6;
}

static void set_err(char *errbuf, size_t errcap, const char *fmt, ...) {
	if (!errbuf || errcap == 0) return;
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(errbuf, errcap, fmt, ap);
	va_end(ap);
}

static double trial_seconds(int kind) {
	return kind == CH_STDC ? 30.0 : kind == CH_AERO_H ? 10.0 : kind == CH_AERO_L1200 ? 20.0 : 40.0;
}

static long trial_frames(int kind) {
	return kind == CH_STDC ? 2 : 3;
}

// ---- Portable worker thread pool (works on Linux and macOS without pthread_barrier_t) ----
typedef struct {
	pthread_t th[MAX_CHANNELS];
	int nth, quit, gen, busy, njobs;
	atomic_int next;
	void (*fn)(void *ctx, int job);
	void *ctx;
	pthread_mutex_t mu;
	pthread_cond_t go, done;
} ipool_t;

static void ipool_jobs(ipool_t *p) {
	for (int j; (j = atomic_fetch_add(&p->next, 1)) < p->njobs;) p->fn(p->ctx, j);
}

static void *ipool_main(void *arg) {
	ipool_t *p = arg;
	int seen = 0;
	pthread_mutex_lock(&p->mu);
	for (;;) {
		while (!p->quit && p->gen == seen) pthread_cond_wait(&p->go, &p->mu);
		if (p->quit) break;
		seen = p->gen;
		pthread_mutex_unlock(&p->mu);
		ipool_jobs(p);
		pthread_mutex_lock(&p->mu);
		if (--p->busy == 0) pthread_cond_signal(&p->done);
	}
	pthread_mutex_unlock(&p->mu);
	return NULL;
}

static void ipool_init(ipool_t *p, int nthreads) {
	memset(p, 0, sizeof *p);
	pthread_mutex_init(&p->mu, NULL);
	pthread_cond_init(&p->go, NULL);
	pthread_cond_init(&p->done, NULL);
	if (nthreads > MAX_CHANNELS) nthreads = MAX_CHANNELS;
	for (int i = 0; i < nthreads - 1; i++) {
		if (!pthread_create(&p->th[p->nth], NULL, ipool_main, p)) p->nth++;
	}
}

static void ipool_run(ipool_t *p, void (*fn)(void *, int), void *ctx, int njobs) {
	if (njobs <= 0) return;
	if (p->nth == 0 || njobs == 1) {
		for (int j = 0; j < njobs; j++) fn(ctx, j);
		return;
	}
	pthread_mutex_lock(&p->mu);
	p->fn = fn;
	p->ctx = ctx;
	p->njobs = njobs;
	atomic_store(&p->next, 0);
	p->busy = p->nth;
	p->gen++;
	pthread_cond_broadcast(&p->go);
	pthread_mutex_unlock(&p->mu);
	ipool_jobs(p);
	pthread_mutex_lock(&p->mu);
	while (p->busy > 0) pthread_cond_wait(&p->done, &p->mu);
	pthread_mutex_unlock(&p->mu);
}

static void ipool_free(ipool_t *p) {
	pthread_mutex_lock(&p->mu);
	p->quit = 1;
	pthread_cond_broadcast(&p->go);
	pthread_mutex_unlock(&p->mu);
	for (int i = 0; i < p->nth; i++) pthread_join(p->th[i], NULL);
	pthread_mutex_destroy(&p->mu);
	pthread_cond_destroy(&p->go);
	pthread_cond_destroy(&p->done);
}

// ---- Engine state ----
typedef struct {
	channel_t *ch;
	int cl;
	int trial, types[3], ntypes, ti;
	double trial_start, progress_s;
	long seen_frames;
} slot_t;

typedef struct ev_node {
	int channel;
	char *json;
	size_t len;
	struct ev_node *next;
} ev_node_t;

typedef struct {
	inmarsat_engine_t *e;
	const float *iq;
	int n;
	double now_ms;
} job_ctx_t;

struct inmarsat_engine {
	inmarsat_engine_cfg_t cfg;
	char plan_copy[128];
	char channels_copy[1024];
	char source_copy[64];
	char sat_default[24];
	channel_opts_t ch_opts;

	double fs, fc, usable, start_ms;
	int block_samples;

	cluster_t clusters[MAX_CLUSTERS];
	int nclusters;
	slot_t slots[MAX_CHANNELS];
	int nslots;

	scan_t *scanner;
	struct { double freq, until; } ignore[256];
	int nignore;

	ipool_t pool;
	double next_stats_s;

	// Live-mode IQ ring buffer (interleaved floats: 2 * ring_cap floats)
	float *ring;
	size_t ring_cap;    // complex frames
	size_t ring_rd, ring_wr, ring_len;
	pthread_mutex_t ring_mu;
	pthread_cond_t ring_cv;
	int stop, eof;
	int live_th_started, live_th_joined;
	pthread_t live_th;

	// Processing mutex (serializes offline push/flush/stats)
	pthread_mutex_t proc_mu;

	// Event FIFO queue
	pthread_mutex_t ev_mu;
	pthread_cond_t ev_cv;
	ev_node_t *ev_head, *ev_tail;
	size_t ev_count;
	int ev_closed;

	// Stats (protected by stat_mu)
	pthread_mutex_t stat_mu;
	long long samples_in;
	long long dropped_samples;
	long long messages_out;
	long long consumed;
	int locked_channels;
	int synced_channels;
	int active_channels;
	int active_clusters;
};

static void enqueue_str(inmarsat_engine_t *e, int chan, const char *s) {
	if (!s || !s[0]) return;
	size_t len = strlen(s);
	ev_node_t *node = malloc(sizeof *node);
	if (!node) return;
	node->json = malloc(len + 1);
	if (!node->json) { free(node); return; }
	memcpy(node->json, s, len + 1);
	node->len = len;
	node->channel = chan;
	node->next = NULL;

	pthread_mutex_lock(&e->ev_mu);
	if (e->ev_count >= MAX_EVENTS && e->ev_head) {
		ev_node_t *old = e->ev_head;
		e->ev_head = old->next;
		if (!e->ev_head) e->ev_tail = NULL;
		free(old->json);
		free(old);
		e->ev_count--;
	}
	if (e->ev_tail) e->ev_tail->next = node;
	else e->ev_head = node;
	e->ev_tail = node;
	e->ev_count++;
	pthread_cond_broadcast(&e->ev_cv);
	pthread_mutex_unlock(&e->ev_mu);
}

static void on_channel_emit(void *user, const char *json) {
	inmarsat_engine_t *e = user;
	pthread_mutex_lock(&e->stat_mu);
	e->messages_out++;
	pthread_mutex_unlock(&e->stat_mu);
	enqueue_str(e, INMARSAT_CHAN_OUT, json);
}

static void emit_diag_scan(inmarsat_engine_t *e, double now_ms, const char *ev,
                           const channel_info_t *ci, const char *why) {
	jbuf_t b = {0};
	jb_printf(&b, "{\"kind\":\"scan_%s\",\"t_ms\":%.0f,\"freqHz\":%.0f", ev, now_ms, ci->freq);
	jb_key(&b, "type"); jb_str(&b, ci->type);
	jb_key(&b, "sat"); jb_str(&b, ci->sat);
	jb_key(&b, "frames"); jb_printf(&b, "%ld", ci->frames);
	jb_key(&b, "reason"); jb_str(&b, why);
	jb_raw(&b, "}");
	enqueue_str(e, INMARSAT_CHAN_DIAG, b.s);
	jb_free(&b);
}

static void emit_diag_stats(inmarsat_engine_t *e, double now_ms, double secs) {
	jbuf_t b = {0};
	pthread_mutex_lock(&e->stat_mu);
	long long dropped = e->dropped_samples;
	long long msgs = e->messages_out;
	pthread_mutex_unlock(&e->stat_mu);

	jb_printf(&b, "{\"kind\":\"stat\",\"t\":%.1f,\"t_ms\":%.0f,\"messages\":%lld,\"dropped_s\":%.2f,\"channels\":[",
	          secs, now_ms, msgs, (double)dropped / e->fs);
	int first = 1;
	for (int i = 0; i < e->nslots; i++) {
		if (e->slots[i].trial) continue;
		channel_info_t ci;
		channel_info(e->slots[i].ch, &ci);
		jb_printf(&b, "%s{\"freqHz\":%.0f", first ? "" : ",", ci.freq);
		first = 0;
		jb_key(&b, "type"); jb_str(&b, ci.type);
		jb_key(&b, "sat"); jb_str(&b, ci.sat);
		jb_key(&b, "locked"); jb_raw(&b, ci.locked ? "true" : "false");
		jb_key(&b, "synced"); jb_raw(&b, ci.synced ? "true" : "false");
		jb_key(&b, "resting"); jb_raw(&b, ci.resting ? "true" : "false");
		jb_key(&b, "snr_db"); jb_printf(&b, "%.1f", ci.snr_db);
		jb_key(&b, "offset_hz"); jb_printf(&b, "%.1f", ci.offset_hz);
		jb_key(&b, "ber"); jb_printf(&b, "%.4f", ci.ber < 0 ? 0.0 : ci.ber);
		jb_key(&b, "frames"); jb_printf(&b, "%ld", ci.frames);
		jb_key(&b, "messages"); jb_printf(&b, "%ld", ci.messages);
		if (ci.les >= 0) {
			jb_key(&b, "les"); jb_printf(&b, "%d", ci.les);
			jb_key(&b, "station"); jb_str(&b, ci.station);
		}
		jb_raw(&b, "}");
	}
	jb_raw(&b, "]}");
	enqueue_str(e, INMARSAT_CHAN_DIAG, b.s);
	jb_free(&b);
}

static int cluster_for(inmarsat_engine_t *e, double freq) {
	int i = cluster_find(e->clusters, e->nclusters, freq);
	if (i >= 0) return i;
	if (e->nclusters >= MAX_CLUSTERS) return 0;
	e->clusters[e->nclusters] = (cluster_t){.center = freq, .half = CLUSTER_MAX_SPAN / 2.0};
	cluster_init(&e->clusters[e->nclusters], e->fs, e->fc);
	return e->nclusters++;
}

static channel_t *make_channel(inmarsat_engine_t *e, slot_t *s, int kind, double freq,
                               const char *sat, int found) {
	s->cl = cluster_for(e, freq);
	const cluster_t *c = &e->clusters[s->cl];
	return channel_new((channel_kind_t)kind, freq, sat, found, c->center, c->rate, &e->ch_opts);
}

static void clusters_gc(inmarsat_engine_t *e) {
	for (int i = 0; i < e->nclusters;) {
		int used = 0;
		for (int k = 0; k < e->nslots; k++) used |= (e->slots[k].cl == i);
		if (used) { i++; continue; }
		cluster_free(&e->clusters[i]);
		e->clusters[i] = e->clusters[--e->nclusters];
		for (int k = 0; k < e->nslots; k++)
			if (e->slots[k].cl == e->nclusters) e->slots[k].cl = i;
	}
}

static void cluster_job(void *ctx, int ci) {
	job_ctx_t *j = ctx;
	cluster_process(&j->e->clusters[ci], j->iq, j->n);
}

static void channel_job(void *ctx, int si) {
	job_ctx_t *j = ctx;
	slot_t *s = &j->e->slots[si];
	const cluster_t *cl = &j->e->clusters[s->cl];
	channel_process(s->ch, cl->out, cl->n, j->now_ms);
}

static void update_channel_counters(inmarsat_engine_t *e) {
	int locked = 0, synced = 0, active = 0;
	for (int i = 0; i < e->nslots; i++) {
		if (e->slots[i].trial) continue;
		active++;
		channel_info_t ci;
		channel_info(e->slots[i].ch, &ci);
		if (ci.locked) locked++;
		if (ci.synced) synced++;
	}
	pthread_mutex_lock(&e->stat_mu);
	e->locked_channels = locked;
	e->synced_channels = synced;
	e->active_channels = active;
	e->active_clusters = e->nclusters;
	pthread_mutex_unlock(&e->stat_mu);
}

static void run_scanner_step(inmarsat_engine_t *e, double seconds, double now_ms) {
	if (!e->scanner) return;
	// 1. Settle active trials and drop idle found channels
	for (int i = 0; i < e->nslots;) {
		slot_t *s = &e->slots[i];
		channel_info_t ci;
		channel_info(s->ch, &ci);
		if (ci.frames != s->seen_frames) {
			s->seen_frames = ci.frames;
			s->progress_s = seconds;
		}
		int drop = 0;
		const char *why = "";
		if (s->trial && (ci.frames >= trial_frames(s->types[s->ti]) ||
		                 seconds - s->trial_start >= trial_seconds(s->types[s->ti]))) {
			if (ci.frames >= trial_frames(s->types[s->ti])) {
				s->trial = 0;
				s->progress_s = seconds;
				emit_diag_scan(e, now_ms, "add", &ci, "frame sync");
			} else if (++s->ti < s->ntypes) {
				double f = ci.freq;
				char satc[24];
				snprintf(satc, sizeof satc, "%s", ci.sat);
				channel_free(s->ch);
				s->ch = make_channel(e, s, s->types[s->ti], f, satc, 1);
				s->trial_start = seconds;
				s->seen_frames = 0;
			} else {
				drop = 1;
				why = "no frame sync";
			}
		} else if (!s->trial && ci.found && seconds - s->progress_s > IDLE_DROP_S) {
			drop = 1;
			why = "idle 15 min";
		}
		if (drop) {
			if (!s->trial) emit_diag_scan(e, now_ms, "drop", &ci, why);
			if (e->nignore < 256) {
				e->ignore[e->nignore].freq = ci.freq;
				e->ignore[e->nignore].until = seconds + IGNORE_S;
				e->nignore++;
			}
			channel_free(s->ch);
			e->slots[i] = e->slots[--e->nslots];
			continue;
		}
		i++;
	}

	// 2. Evaluate newly reported spectrum peaks
	carrier_t found[128];
	int nfound = scan_report(e->scanner, found, 128);
	for (int f = 0; f < nfound; f++) {
		const carrier_t *cr = &found[f];
		int trials = 0, covered = 0;
		for (int i = 0; i < e->nslots; i++) {
			channel_info_t ci;
			channel_info(e->slots[i].ch, &ci);
			trials += e->slots[i].trial;
			double tol = (e->slots[i].types[0] == CH_AERO_H || !strcmp(ci.type, "aero") || cr->width > 6000) ? 7000
				: !strcmp(ci.type, "stdc") ? 3000 : 1500;
			if (fabs(ci.freq - cr->freq) < tol) covered = 1;
		}
		for (int g = 0; g < e->nignore; g++)
			if (fabs(e->ignore[g].freq - cr->freq) < 1000 && seconds < e->ignore[g].until) covered = 1;
		if (covered || trials >= MAX_TRIALS || e->nslots >= MAX_CHANNELS) continue;
		if (fabs(cr->freq - e->fc) > e->usable) continue;

		int types[3], nt = 0;
		if (cr->width < 300) continue;
		if (cr->width < 1300) types[nt++] = CH_AERO_L600;
		else if (cr->width < 2400) { types[nt++] = CH_AERO_L1200; types[nt++] = CH_STDC; }
		else if (cr->width < 4500) types[nt++] = CH_STDC;
		else if (cr->width > 6000 && cr->width < 16000) types[nt++] = CH_AERO_H;
		if (!nt) continue;

		slot_t *s = &e->slots[e->nslots];
		memset(s, 0, sizeof *s);
		s->trial = 1;
		memcpy(s->types, types, sizeof types);
		s->ntypes = nt;
		s->ti = 0;
		s->trial_start = seconds;
		s->ch = make_channel(e, s, types[0], cr->freq, e->sat_default, 1);
		e->nslots++;
	}

	// 3. Also try LES TDMs announced by STD-C signalling channels
	les_tdm_t tdms[128];
	int ntdms = channel_les_tdms(tdms, 128);
	for (int t = 0; t < ntdms; t++) {
		double f = tdms[t].mhz * 1e6;
		int trials = 0, covered = 0;
		for (int i = 0; i < e->nslots; i++) {
			channel_info_t ci;
			channel_info(e->slots[i].ch, &ci);
			trials += e->slots[i].trial;
			if (fabs(ci.freq - f) < 1500) covered = 1;
		}
		for (int g = 0; g < e->nignore; g++)
			if (fabs(e->ignore[g].freq - f) < 1000 && seconds < e->ignore[g].until) covered = 1;
		if (covered || trials >= MAX_TRIALS || e->nslots >= MAX_CHANNELS || fabs(f - e->fc) > e->usable)
			continue;
		slot_t *s = &e->slots[e->nslots];
		memset(s, 0, sizeof *s);
		s->trial = 1;
		s->types[0] = CH_STDC;
		s->ntypes = 1;
		s->ti = 0;
		s->trial_start = seconds;
		s->ch = make_channel(e, s, CH_STDC, f, tdms[t].sat, 1);
		e->nslots++;
	}

	for (int g = 0; g < e->nignore;)
		if (seconds >= e->ignore[g].until) e->ignore[g] = e->ignore[--e->nignore];
		else g++;
	clusters_gc(e);
}

// Process an arbitrary-size IQ slice in ~50 ms blocks for accurate message timing.
static void process_iq(inmarsat_engine_t *e, const float *iq, size_t n_complex) {
	size_t off = 0;
	while (off < n_complex) {
		int chunk = (int)((n_complex - off) > (size_t)e->block_samples ? (size_t)e->block_samples : (n_complex - off));
		const float *ptr = iq + 2 * off;
		double now_ms = e->start_ms + (double)e->consumed / e->fs * 1000.0;

		job_ctx_t jctx = {.e = e, .iq = ptr, .n = chunk, .now_ms = now_ms};
		if (e->nclusters > 0) ipool_run(&e->pool, cluster_job, &jctx, e->nclusters);
		if (e->nslots > 0) ipool_run(&e->pool, channel_job, &jctx, e->nslots);
		if (e->scanner) scan_feed(e->scanner, ptr, chunk);

		e->consumed += chunk;
		double seconds = (double)e->consumed / e->fs;
		double after_ms = e->start_ms + seconds * 1000.0;

		if (e->scanner) run_scanner_step(e, seconds, after_ms);
		update_channel_counters(e);

		if (e->cfg.stats_s > 0 && seconds >= e->next_stats_s) {
			emit_diag_stats(e, after_ms, seconds);
			e->next_stats_s += e->cfg.stats_s * ceil((seconds - e->next_stats_s + 1e-9) / e->cfg.stats_s);
		}
		off += (size_t)chunk;
	}
}

static void *live_worker_main(void *arg) {
	inmarsat_engine_t *e = arg;
	float *tmp = malloc(sizeof(float) * 2 * (size_t)e->block_samples);
	if (!tmp) return NULL;
	for (;;) {
		pthread_mutex_lock(&e->ring_mu);
		while (!e->stop && !e->eof && e->ring_len == 0) {
			pthread_cond_wait(&e->ring_cv, &e->ring_mu);
		}
		if (e->stop || (e->eof && e->ring_len == 0)) {
			pthread_mutex_unlock(&e->ring_mu);
			break;
		}
		size_t take = e->ring_len > (size_t)e->block_samples ? (size_t)e->block_samples : e->ring_len;
		size_t first = e->ring_cap - e->ring_rd;
		if (first > take) first = take;
		memcpy(tmp, e->ring + 2 * e->ring_rd, first * 2 * sizeof(float));
		if (take > first) {
			memcpy(tmp + 2 * first, e->ring, (take - first) * 2 * sizeof(float));
		}
		e->ring_rd = (e->ring_rd + take) % e->ring_cap;
		e->ring_len -= take;
		pthread_mutex_unlock(&e->ring_mu);

		pthread_mutex_lock(&e->proc_mu);
		process_iq(e, tmp, take);
		pthread_mutex_unlock(&e->proc_mu);
	}
	free(tmp);
	return NULL;
}

// Parse a frequency token:
//   "+2500" / "-2500" / "0" -> offset in Hz from center_hz
//   ">= 1e6"                -> absolute frequency in Hz
//   otherwise               -> absolute frequency in MHz
static int parse_freq_spec(const char *s, double center_hz, double *freq_out) {
	while (isspace((unsigned char)*s)) s++;
	if (!*s) return -1;
	int is_offset = (*s == '+' || *s == '-');
	char *end = NULL;
	double v = strtod(s, &end);
	if (end == s || !isfinite(v)) return -1;
	if (is_offset || v == 0.0) *freq_out = center_hz + v;
	else if (v >= 1e6) *freq_out = v;
	else *freq_out = v * 1e6;
	return 0;
}

// ---- Public API ----
int inmarsat_engine_has_libacars(void) {
	return apps_available();
}

void inmarsat_engine_cfg_default(inmarsat_engine_cfg_t *cfg) {
	if (!cfg) return;
	memset(cfg, 0, sizeof *cfg);
	cfg->sample_rate = 2.56e6;
	cfg->center_hz = 1545.5e6;
	cfg->plan = "i4f3";
	cfg->channels = "";
	cfg->auto_scan = 0;
	cfg->scan_period_s = 30.0;
	cfg->hide_acks = 0;
	cfg->emit_data = 0;
	cfg->emit_bulletins = 0;
	cfg->raw_blocks = 0;
	cfg->threads = 0;
	cfg->live = 1;
	cfg->start_ms = 0.0;
	cfg->stats_s = 30.0;
	cfg->source_name = "gnuradio";
}

typedef struct { double freq; int kind; char sat[24]; int from_plan; } spec_t;

inmarsat_engine_t *inmarsat_engine_new(const inmarsat_engine_cfg_t *cfg_in, char *errbuf, size_t errcap) {
	inmarsat_engine_t *e = calloc(1, sizeof *e);
	if (!e) { set_err(errbuf, errcap, "out of memory"); return NULL; }

	if (cfg_in) e->cfg = *cfg_in;
	else inmarsat_engine_cfg_default(&e->cfg);

	if (e->cfg.sample_rate < 4000.0) {
		set_err(errbuf, errcap, "sample_rate %.0f Hz is too low (need >= 4000 Hz)", e->cfg.sample_rate);
		free(e);
		return NULL;
	}
	if (e->cfg.scan_period_s < 5.0) e->cfg.scan_period_s = 30.0;

	snprintf(e->plan_copy, sizeof e->plan_copy, "%s", e->cfg.plan ? e->cfg.plan : "");
	snprintf(e->channels_copy, sizeof e->channels_copy, "%s", e->cfg.channels ? e->cfg.channels : "");
	snprintf(e->source_copy, sizeof e->source_copy, "%s",
	         (e->cfg.source_name && e->cfg.source_name[0]) ? e->cfg.source_name : "gnuradio");
	e->cfg.plan = e->plan_copy;
	e->cfg.channels = e->channels_copy;
	e->cfg.source_name = e->source_copy;

	e->fs = e->cfg.sample_rate;
	e->fc = e->cfg.center_hz;
	e->usable = e->fs / 2.0 - fmin(5000.0, 0.15 * e->fs);
	e->start_ms = e->cfg.start_ms > 0.0 ? e->cfg.start_ms : wall_ms();
	e->block_samples = (int)fmin(65536.0, fmax(1024.0, e->fs / 20.0));
	e->next_stats_s = e->cfg.stats_s > 0 ? e->cfg.stats_s : 0.0;

	spec_t specs[MAX_CHANNELS];
	int nspecs = 0;

	// 1. Parse manual/extra channel specs: "FREQ:TYPE[:SAT], ..."
	if (e->channels_copy[0]) {
		char buf[1024];
		snprintf(buf, sizeof buf, "%s", e->channels_copy);
		char *save = NULL;
		for (char *tok = strtok_r(buf, ",; ", &save); tok; tok = strtok_r(NULL, ",; ", &save)) {
			if (!*tok) continue;
			char *colon = strchr(tok, ':');
			if (!colon) {
				set_err(errbuf, errcap, "invalid channel '%s': expected FREQ:TYPE[:SAT]", tok);
				free(e);
				return NULL;
			}
			*colon = '\0';
			double freq = 0;
			if (parse_freq_spec(tok, e->fc, &freq) != 0) {
				set_err(errbuf, errcap, "invalid frequency in channel '%s'", tok);
				free(e);
				return NULL;
			}
			char kind_name[24] = "", sat_name[24] = "";
			sscanf(colon + 1, "%23[^:]:%23s", kind_name, sat_name);
			int kind = channel_kind_parse(kind_name);
			if (kind < 0) {
				set_err(errbuf, errcap, "unknown channel type '%s' (valid: aero, aerol600, aerol1200, stdc)", kind_name);
				free(e);
				return NULL;
			}
			if (nspecs >= MAX_CHANNELS) {
				set_err(errbuf, errcap, "too many channels (max %d)", MAX_CHANNELS);
				free(e);
				return NULL;
			}
			const satellite_t *st = sat_name[0] ? satellite_find(sat_name) : NULL;
			specs[nspecs] = (spec_t){.freq = freq, .kind = kind, .from_plan = 0};
			snprintf(specs[nspecs].sat, sizeof specs[0].sat, "%s", st ? st->id : sat_name);
			nspecs++;
		}
	}

	// 2. Expand satellite plan(s)
	int nplan_sats = 0;
	const char *plan_sat = NULL;
	if (e->plan_copy[0] && strcasecmp(e->plan_copy, "none") != 0) {
		char list[128];
		snprintf(list, sizeof list, "%s", e->plan_copy);
		char *save = NULL;
		for (char *tok = strtok_r(list, ", ", &save); tok; tok = strtok_r(NULL, ", ", &save)) {
			int any = !strcasecmp(tok, "all");
			const satellite_t *st = any ? NULL : satellite_find(tok);
			if (!any && !st) {
				set_err(errbuf, errcap, "unknown satellite plan '%s' (valid: none, i4f3, i3f5, alphasat, all)", tok);
				free(e);
				return NULL;
			}
			for (int s = 0; s < NSATELLITES; s++) {
				if (!any && &SATELLITES[s] != st) continue;
				nplan_sats++;
				plan_sat = SATELLITES[s].id;
				for (int i = 0; i < NPLAN && nspecs < MAX_CHANNELS; i++) {
					if (strcmp(PLAN[i].sat, SATELLITES[s].id) != 0) continue;
					double f = PLAN[i].mhz * 1e6;
					int dup = 0;
					for (int k = 0; k < nspecs; k++)
						if (fabs(specs[k].freq - f) < 500.0 && specs[k].kind == channel_kind_parse(PLAN[i].type))
							dup = 1;
					if (dup) continue;
					specs[nspecs] = (spec_t){.freq = f, .kind = channel_kind_parse(PLAN[i].type), .from_plan = 1};
					snprintf(specs[nspecs].sat, sizeof specs[0].sat, "%s", PLAN[i].sat);
					nspecs++;
				}
			}
		}
	}

	snprintf(e->sat_default, sizeof e->sat_default, "%s", (nplan_sats == 1 && plan_sat) ? plan_sat : "?");
	for (int i = 0; i < nspecs; i++) {
		if (!specs[i].sat[0]) snprintf(specs[i].sat, sizeof specs[0].sat, "%s", e->sat_default);
	}

	if (nspecs == 0 && !e->cfg.auto_scan) {
		set_err(errbuf, errcap, "no channels configured (select a satellite plan, specify channels, or enable auto_scan)");
		free(e);
		return NULL;
	}

	e->ch_opts = (channel_opts_t){
		.source_kind = e->cfg.live ? "sdr" : "file",
		.source_name = e->source_copy,
		.hide_acks = e->cfg.hide_acks,
		.emit_data = e->cfg.emit_data,
		.emit_bulletins = e->cfg.emit_bulletins,
		.raw_blocks = e->cfg.raw_blocks,
		.emit_fn = on_channel_emit,
		.emit_user = e,
	};

	// Plan shared first-stage clusters for all in-band channels
	double freqs[MAX_CHANNELS];
	int nf = 0;
	for (int i = 0; i < nspecs; i++) {
		if (fabs(specs[i].freq - e->fc) <= e->usable) freqs[nf++] = specs[i].freq;
	}
	for (int i = 1; i < nf; i++) {
		for (int j = i; j > 0 && freqs[j - 1] > freqs[j]; j--) {
			double t = freqs[j]; freqs[j] = freqs[j - 1]; freqs[j - 1] = t;
		}
	}
	e->nclusters = cluster_plan(freqs, nf, e->clusters, MAX_CLUSTERS);
	for (int i = 0; i < e->nclusters; i++) cluster_init(&e->clusters[i], e->fs, e->fc);

	for (int i = 0; i < nspecs; i++) {
		if (fabs(specs[i].freq - e->fc) > e->usable) {
			if (specs[i].from_plan) continue;
			set_err(errbuf, errcap,
			        "channel %.4f MHz is outside input band [%.4f, %.4f] MHz (center=%.4f MHz, rate=%.0f S/s)",
			        specs[i].freq / 1e6, (e->fc - e->usable) / 1e6, (e->fc + e->usable) / 1e6,
			        e->fc / 1e6, e->fs);
			goto fail;
		}
		slot_t *s = &e->slots[e->nslots++];
		memset(s, 0, sizeof *s);
		s->ch = make_channel(e, s, specs[i].kind, specs[i].freq, specs[i].sat, 0);
	}

	if (e->nslots == 0 && !e->cfg.auto_scan) {
		set_err(errbuf, errcap,
		        "none of the %d planned channel(s) fall inside [%.4f, %.4f] MHz (center=%.4f MHz, rate=%.0f S/s); "
		        "adjust center_freq/samp_rate, specify manual channels, or enable auto_scan",
		        nspecs, (e->fc - e->usable) / 1e6, (e->fc + e->usable) / 1e6, e->fc / 1e6, e->fs);
		goto fail;
	}

	int threads = e->cfg.threads;
	if (threads <= 0) {
		long ncpu = sysconf(_SC_NPROCESSORS_ONLN);
		if (ncpu < 1) ncpu = 1;
		int want = e->cfg.auto_scan ? (int)ncpu : (e->nslots < ncpu ? e->nslots : (int)ncpu);
		threads = want < 1 ? 1 : want > 8 ? 8 : want;
	}
	ipool_init(&e->pool, threads);

	if (e->cfg.auto_scan) {
		e->scanner = scan_new(e->fs, e->fc, e->cfg.scan_period_s);
	}

	pthread_mutex_init(&e->ring_mu, NULL);
	pthread_cond_init(&e->ring_cv, NULL);
	pthread_mutex_init(&e->proc_mu, NULL);
	pthread_mutex_init(&e->ev_mu, NULL);
	pthread_cond_init(&e->ev_cv, NULL);
	pthread_mutex_init(&e->stat_mu, NULL);

	e->active_channels = e->nslots;
	e->active_clusters = e->nclusters;

	if (e->cfg.live) {
		// 2 seconds of IQ capacity (clamped to [65536, 8M] frames) so live SDR never stalls.
		size_t cap = (size_t)(e->fs * 2.0);
		if (cap < 65536) cap = 65536;
		if (cap > 8 * 1024 * 1024) cap = 8 * 1024 * 1024;
		e->ring_cap = cap;
		e->ring = malloc(sizeof(float) * 2 * cap);
		if (!e->ring) {
			set_err(errbuf, errcap, "failed to allocate IQ ring buffer");
			goto fail_post_pool;
		}
		if (pthread_create(&e->live_th, NULL, live_worker_main, e) != 0) {
			set_err(errbuf, errcap, "failed to start live worker thread");
			goto fail_post_pool;
		}
		e->live_th_started = 1;
	}
	return e;

fail_post_pool:
	free(e->ring);
	scan_free(e->scanner);
	ipool_free(&e->pool);
	pthread_mutex_destroy(&e->ring_mu);
	pthread_cond_destroy(&e->ring_cv);
	pthread_mutex_destroy(&e->proc_mu);
	pthread_mutex_destroy(&e->ev_mu);
	pthread_cond_destroy(&e->ev_cv);
	pthread_mutex_destroy(&e->stat_mu);
fail:
	for (int i = 0; i < e->nslots; i++) channel_free(e->slots[i].ch);
	for (int i = 0; i < e->nclusters; i++) cluster_free(&e->clusters[i]);
	free(e);
	return NULL;
}

int inmarsat_engine_push_cf32(inmarsat_engine_t *e, const float *iq, size_t n_complex) {
	if (!e || !iq) return -1;
	if (n_complex == 0) return 0;

	if (!e->cfg.live) {
		pthread_mutex_lock(&e->stat_mu);
		e->samples_in += (long long)n_complex;
		pthread_mutex_unlock(&e->stat_mu);

		pthread_mutex_lock(&e->proc_mu);
		process_iq(e, iq, n_complex);
		pthread_mutex_unlock(&e->proc_mu);
		return 0;
	}

	pthread_mutex_lock(&e->ring_mu);
	if (e->stop || e->eof) {
		pthread_mutex_unlock(&e->ring_mu);
		return -1;
	}
	size_t free_space = e->ring_cap - e->ring_len;
	if (n_complex > free_space) {
		pthread_mutex_unlock(&e->ring_mu);
		pthread_mutex_lock(&e->stat_mu);
		e->dropped_samples += (long long)n_complex;
		pthread_mutex_unlock(&e->stat_mu);
		return 1;
	}
	size_t first = e->ring_cap - e->ring_wr;
	if (first > n_complex) first = n_complex;
	memcpy(e->ring + 2 * e->ring_wr, iq, first * 2 * sizeof(float));
	if (n_complex > first) {
		memcpy(e->ring, iq + 2 * first, (n_complex - first) * 2 * sizeof(float));
	}
	e->ring_wr = (e->ring_wr + n_complex) % e->ring_cap;
	e->ring_len += n_complex;
	pthread_cond_signal(&e->ring_cv);
	pthread_mutex_unlock(&e->ring_mu);

	pthread_mutex_lock(&e->stat_mu);
	e->samples_in += (long long)n_complex;
	pthread_mutex_unlock(&e->stat_mu);
	return 0;
}

int inmarsat_engine_poll(inmarsat_engine_t *e, int *channel_out, char *buf, size_t buf_cap, size_t *len_out) {
	if (!e) return 0;
	pthread_mutex_lock(&e->ev_mu);
	ev_node_t *node = e->ev_head;
	if (!node) {
		pthread_mutex_unlock(&e->ev_mu);
		return 0;
	}
	if (!buf || buf_cap < node->len + 1) {
		if (len_out) *len_out = node->len + 1;
		pthread_mutex_unlock(&e->ev_mu);
		return -1;
	}
	e->ev_head = node->next;
	if (!e->ev_head) e->ev_tail = NULL;
	e->ev_count--;
	pthread_mutex_unlock(&e->ev_mu);

	memcpy(buf, node->json, node->len + 1);
	if (channel_out) *channel_out = node->channel;
	if (len_out) *len_out = node->len;
	free(node->json);
	free(node);
	return 1;
}

int inmarsat_engine_wait_event(inmarsat_engine_t *e, int timeout_ms) {
	if (!e) return 0;
	pthread_mutex_lock(&e->ev_mu);
	if (e->ev_head) {
		pthread_mutex_unlock(&e->ev_mu);
		return 1;
	}
	if (e->ev_closed || timeout_ms <= 0) {
		pthread_mutex_unlock(&e->ev_mu);
		return 0;
	}
	struct timespec ts;
	clock_gettime(CLOCK_REALTIME, &ts);
	ts.tv_sec += timeout_ms / 1000;
	ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
	if (ts.tv_nsec >= 1000000000L) {
		ts.tv_sec += 1;
		ts.tv_nsec -= 1000000000L;
	}
	while (!e->ev_head && !e->ev_closed) {
		if (pthread_cond_timedwait(&e->ev_cv, &e->ev_mu, &ts) != 0) break;
	}
	int has = e->ev_head != NULL;
	pthread_mutex_unlock(&e->ev_mu);
	return has;
}

void inmarsat_engine_flush(inmarsat_engine_t *e) {
	if (!e) return;
	if (e->live_th_started && !e->live_th_joined) {
		pthread_mutex_lock(&e->ring_mu);
		e->eof = 1;
		pthread_cond_broadcast(&e->ring_cv);
		pthread_mutex_unlock(&e->ring_mu);
		pthread_join(e->live_th, NULL);
		e->live_th_joined = 1;
	}
	pthread_mutex_lock(&e->proc_mu);
	for (int i = 0; i < e->nslots; i++) channel_flush(e->slots[i].ch);
	pthread_mutex_unlock(&e->proc_mu);

	pthread_mutex_lock(&e->ev_mu);
	e->ev_closed = 1;
	pthread_cond_broadcast(&e->ev_cv);
	pthread_mutex_unlock(&e->ev_mu);
}

void inmarsat_engine_stop(inmarsat_engine_t *e) {
	if (!e) return;
	if (e->live_th_started && !e->live_th_joined) {
		pthread_mutex_lock(&e->ring_mu);
		e->stop = 1;
		pthread_cond_broadcast(&e->ring_cv);
		pthread_mutex_unlock(&e->ring_mu);
		pthread_join(e->live_th, NULL);
		e->live_th_joined = 1;
	}
	pthread_mutex_lock(&e->ev_mu);
	e->ev_closed = 1;
	pthread_cond_broadcast(&e->ev_cv);
	pthread_mutex_unlock(&e->ev_mu);
}

void inmarsat_engine_stats(inmarsat_engine_t *e, inmarsat_engine_stats_t *out) {
	if (!e || !out) return;
	pthread_mutex_lock(&e->stat_mu);
	out->samples_in = e->samples_in;
	out->dropped_samples = e->dropped_samples;
	out->messages_out = e->messages_out;
	out->processed_s = (double)e->consumed / e->fs;
	out->num_channels = e->active_channels;
	out->num_clusters = e->active_clusters;
	out->locked_channels = e->locked_channels;
	out->synced_channels = e->synced_channels;
	out->has_libacars = apps_available();
	pthread_mutex_unlock(&e->stat_mu);
}

void inmarsat_engine_free(inmarsat_engine_t *e) {
	if (!e) return;
	inmarsat_engine_stop(e);

	pthread_mutex_lock(&e->ev_mu);
	ev_node_t *n = e->ev_head;
	while (n) {
		ev_node_t *next = n->next;
		free(n->json);
		free(n);
		n = next;
	}
	e->ev_head = e->ev_tail = NULL;
	e->ev_count = 0;
	pthread_mutex_unlock(&e->ev_mu);

	scan_free(e->scanner);
	for (int i = 0; i < e->nslots; i++) channel_free(e->slots[i].ch);
	for (int i = 0; i < e->nclusters; i++) cluster_free(&e->clusters[i]);
	ipool_free(&e->pool);
	free(e->ring);

	pthread_mutex_destroy(&e->ring_mu);
	pthread_cond_destroy(&e->ring_cv);
	pthread_mutex_destroy(&e->proc_mu);
	pthread_mutex_destroy(&e->ev_mu);
	pthread_cond_destroy(&e->ev_cv);
	pthread_mutex_destroy(&e->stat_mu);
	free(e);
}
