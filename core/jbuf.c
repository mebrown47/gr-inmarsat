// Copyright (c) 2026 Mike Brown
// SPDX-License-Identifier: MIT
#include "jbuf.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void reserve(jbuf_t *b, size_t extra) {
	if (b->len + extra + 1 <= b->cap) return;
	size_t n = b->cap ? b->cap : 256;
	while (n < b->len + extra + 1) n *= 2;
	char *p = realloc(b->s, n);
	if (!p) return;
	b->s = p;
	b->cap = n;
}

void jb_rawn(jbuf_t *b, const char *s, size_t n) {
	reserve(b, n);
	if (!b->s) return;
	memcpy(b->s + b->len, s, n);
	b->len += n;
	b->s[b->len] = '\0';
}

void jb_raw(jbuf_t *b, const char *s) { jb_rawn(b, s, strlen(s)); }

void jb_printf(jbuf_t *b, const char *fmt, ...) {
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(NULL, 0, fmt, ap);
	va_end(ap);
	if (n < 0) return;
	reserve(b, (size_t)n);
	if (!b->s) return;
	va_start(ap, fmt);
	vsnprintf(b->s + b->len, (size_t)n + 1, fmt, ap);
	va_end(ap);
	b->len += (size_t)n;
}

void jb_str(jbuf_t *b, const char *s) {
	if (!s) { jb_raw(b, "null"); return; }
	jb_raw(b, "\"");
	for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
		switch (*p) {
		case '"': jb_raw(b, "\\\""); break;
		case '\\': jb_raw(b, "\\\\"); break;
		case '\n': jb_raw(b, "\\n"); break;
		case '\r': jb_raw(b, "\\r"); break;
		case '\t': jb_raw(b, "\\t"); break;
		default:
			if (*p < 0x20 || *p == 0x7f) jb_printf(b, "\\u%04x", *p);
			else jb_rawn(b, (const char *)p, 1);
		}
	}
	jb_raw(b, "\"");
}

void jb_key(jbuf_t *b, const char *k) {
	if (b->len && b->s[b->len - 1] != '{') jb_raw(b, ",");
	jb_str(b, k);
	jb_raw(b, ":");
}

void jb_free(jbuf_t *b) {
	free(b->s);
	b->s = NULL;
	b->len = b->cap = 0;
}

void fnv36(const char *s, char out[8]) {
	uint32_t h = 0x811c9dc5u;
	for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
		h ^= *p;
		h *= 0x01000193u;
	}
	char tmp[8];
	int n = 0;
	do {
		int d = (int)(h % 36u);
		tmp[n++] = (char)(d < 10 ? '0' + d : 'a' + d - 10);
		h /= 36u;
	} while (h);
	for (int i = 0; i < n; i++) out[i] = tmp[n - 1 - i];
	out[n] = '\0';
}
