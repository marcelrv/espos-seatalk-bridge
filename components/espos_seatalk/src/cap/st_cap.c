/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bus capture buffer (#56). See st_cap.h.
 */
#include "st_cap.h"

#include <ctype.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "st_codec.h"

static const char *const KIND_NAMES[ST_CAP_KIND_COUNT] = {
    [ST_CAP_RX] = "RX",     [ST_CAP_TX] = "TX",     [ST_CAP_COL] = "COL",   [ST_CAP_NOECHO] = "NOECHO",
    [ST_CAP_FLAG] = "FLAG", [ST_CAP_INC] = "INC",   [ST_CAP_MARK] = "MARK",
};

void st_cap_init(st_cap_t *c, void *mem, uint32_t size, bool ring)
{
    memset(c, 0, sizeof *c);
    c->mem = (uint8_t *)mem;
    c->size = mem ? size : 0;
    c->ring = ring;
}

void st_cap_reset(st_cap_t *c)
{
    c->head = c->used = c->records = c->dropped = 0;
}

/* Byte access modulo the buffer size: a record may wrap around the end. */
static void put(st_cap_t *c, uint32_t off, const uint8_t *src, uint32_t n)
{
    off %= c->size;
    const uint32_t first = n < c->size - off ? n : c->size - off;
    memcpy(c->mem + off, src, first);
    memcpy(c->mem, src + first, n - first);
}

static void get(const st_cap_t *c, uint32_t off, uint8_t *dst, uint32_t n)
{
    off %= c->size;
    const uint32_t first = n < c->size - off ? n : c->size - off;
    memcpy(dst, c->mem + off, first);
    memcpy(dst + first, c->mem, n - first);
}

static uint32_t rec_size_at(const st_cap_t *c, uint32_t off)
{
    uint8_t len;
    get(c, off + 1, &len, 1);
    return ST_CAP_HDR + len;
}

bool st_cap_add(st_cap_t *c, st_cap_kind_t kind, uint32_t t_ms, const uint8_t *b, uint8_t len)
{
    const uint32_t need = ST_CAP_HDR + len;
    if (kind < ST_CAP_RX || kind >= ST_CAP_KIND_COUNT || (len && !b) || need > c->size) {
        return false;
    }
    if (c->size - c->used < need) {
        if (!c->ring) {
            c->dropped++;
            return false;
        }
        while (c->size - c->used < need) { /* the oldest whole records make room */
            const uint32_t sz = rec_size_at(c, c->head);
            c->head = (c->head + sz) % c->size;
            c->used -= sz;
            c->records--;
            c->dropped++;
        }
    }
    const uint8_t hdr[ST_CAP_HDR] = {(uint8_t)kind, len, (uint8_t)t_ms, (uint8_t)(t_ms >> 8), (uint8_t)(t_ms >> 16),
                                     (uint8_t)(t_ms >> 24)};
    const uint32_t tail = c->head + c->used;
    put(c, tail, hdr, ST_CAP_HDR);
    if (len) {
        put(c, tail + ST_CAP_HDR, b, len);
    }
    c->used += need;
    c->records++;
    return true;
}

void st_cap_iter_begin(const st_cap_t *c, st_cap_iter_t *it)
{
    it->off = c->head;
    it->left = c->records;
}

bool st_cap_iter_next(const st_cap_t *c, st_cap_iter_t *it, st_cap_rec_t *out)
{
    if (!it->left || !c->size) {
        return false;
    }
    uint8_t hdr[ST_CAP_HDR];
    get(c, it->off, hdr, ST_CAP_HDR);
    out->kind = hdr[0];
    out->len = hdr[1];
    out->t_ms = (uint32_t)hdr[2] | (uint32_t)hdr[3] << 8 | (uint32_t)hdr[4] << 16 | (uint32_t)hdr[5] << 24;
    get(c, it->off + ST_CAP_HDR, out->b, out->len);
    it->off = (it->off + ST_CAP_HDR + out->len) % c->size;
    it->left--;
    return true;
}

const char *st_cap_kind_name(uint8_t kind)
{
    return kind < ST_CAP_KIND_COUNT && KIND_NAMES[kind] ? KIND_NAMES[kind] : "?";
}

bool st_cap_is_position(uint8_t cmd)
{
    switch (cmd) {
    case 0x50: /* latitude */
    case 0x51: /* longitude */
    case 0x58: /* raw position */
    case 0x82: /* target waypoint name */
    case 0x9E: /* waypoint definition: name and position */
    case 0xA1: /* destination name */
    case 0xA2: /* arrival: waypoint name */
        return true;
    default: return false;
    }
}

const char *st_cap_columns(void)
{
    return "# ms      dir    bytes                          note\n";
}

static const char *note_of(const st_cap_rec_t *r)
{
    switch (r->kind) {
    case ST_CAP_COL: return "collision";
    case ST_CAP_NOECHO: return "no echo";
    case ST_CAP_FLAG: return "doubtful byte";
    case ST_CAP_INC: return "incomplete (cut off)";
    default: break;
    }
    const st_dgram_info_t *info = r->len ? st_codec_info(r->b[0]) : NULL;
    return info && info->name ? info->name : "unknown";
}

size_t st_cap_format(const st_cap_rec_t *r, char *buf, size_t n)
{
    char line[ST_CAP_LINE_MAX];
    int o = snprintf(line, sizeof line, "%-9" PRIu32 " %-6s ", r->t_ms, st_cap_kind_name(r->kind));
    if (r->kind == ST_CAP_MARK) {
        /* The note as text; anything not printable becomes '?' so the line stays one line. */
        for (uint8_t i = 0; i < r->len && o < (int)sizeof line - 2; i++) {
            const uint8_t ch = r->b[i];
            line[o++] = ch >= 0x20 && ch < 0x7F ? (char)ch : '?';
        }
        line[o++] = '\n';
        line[o] = '\0';
    } else {
        const int start = o;
        for (uint8_t i = 0; i < r->len; i++) {
            o += snprintf(line + o, sizeof line - (size_t)o, i ? " %02X" : "%02X", r->b[i]);
        }
        /* Pad the bytes column; always at least two spaces before the note (st_cap_parse). */
        int pad = 30 - (o - start);
        if (pad < 2) {
            pad = 2;
        }
        o += snprintf(line + o, sizeof line - (size_t)o, "%*s%s\n", pad, "", note_of(r));
    }
    if (o < 0 || (size_t)o >= n) {
        if (n) {
            buf[0] = '\0';
        }
        return 0;
    }
    memcpy(buf, line, (size_t)o + 1);
    return (size_t)o;
}

static int hexval(char ch)
{
    if (ch >= '0' && ch <= '9') {
        return ch - '0';
    }
    ch = (char)toupper((unsigned char)ch);
    return ch >= 'A' && ch <= 'F' ? ch - 'A' + 10 : -1;
}

bool st_cap_parse(const char *line, st_cap_rec_t *out)
{
    const char *p = line;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (!isdigit((unsigned char)*p)) {
        return false; /* comment, empty or not a record */
    }
    char *end;
    const unsigned long ms = strtoul(p, &end, 10);
    if (end == p || (*end != ' ' && *end != '\t')) {
        return false;
    }
    p = end;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    uint8_t kind = 0;
    size_t klen = 0;
    while (p[klen] && p[klen] != ' ' && p[klen] != '\t' && p[klen] != '\n' && p[klen] != '\r') {
        klen++;
    }
    for (uint8_t k = ST_CAP_RX; k < ST_CAP_KIND_COUNT; k++) {
        if (strlen(KIND_NAMES[k]) == klen && strncmp(p, KIND_NAMES[k], klen) == 0) {
            kind = k;
        }
    }
    if (!kind) {
        return false;
    }
    p += klen;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    out->kind = kind;
    out->t_ms = (uint32_t)ms;
    out->len = 0;
    if (kind == ST_CAP_MARK) {
        size_t l = strcspn(p, "\r\n");
        if (l > ST_CAP_NOTE_MAX) {
            l = ST_CAP_NOTE_MAX;
        }
        memcpy(out->b, p, l);
        out->len = (uint8_t)l;
        return true;
    }
    /* Hex bytes separated by one space; two spaces (or the end) start the note. */
    for (;;) {
        const int hi = hexval(p[0]);
        const int lo = hi < 0 ? -1 : hexval(p[1]);
        if (lo < 0 || (p[2] != ' ' && p[2] != '\0' && p[2] != '\n' && p[2] != '\r')) {
            break;
        }
        if (out->len >= ST_CAP_MAX_BYTES) {
            return false;
        }
        out->b[out->len++] = (uint8_t)(hi << 4 | lo);
        p += 2;
        if (p[0] != ' ' || p[1] == ' ') {
            break;
        }
        p++;
    }
    return out->len > 0;
}
