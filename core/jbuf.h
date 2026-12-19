// Copyright (c) 2026 Mike Brown
// SPDX-License-Identifier: MIT
// Lightweight dynamic JSON string builder and FNV-1a base-36 key hash.
#ifndef INMARSAT_JBUF_H
#define INMARSAT_JBUF_H

#include <stddef.h>
#include <stdint.h>

typedef struct { char *s; size_t len, cap; } jbuf_t;

void jb_raw(jbuf_t *b, const char *s);
void jb_rawn(jbuf_t *b, const char *s, size_t n);
void jb_printf(jbuf_t *b, const char *fmt, ...);
void jb_str(jbuf_t *b, const char *s);
void jb_key(jbuf_t *b, const char *k);
void jb_free(jbuf_t *b);
void fnv36(const char *s, char out[8]);

#endif
