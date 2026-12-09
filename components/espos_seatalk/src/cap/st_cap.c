/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bus capture buffer (#56). See st_cap.h.
 */
#include "st_cap.h"

#include <ctype.h>
#include <inttypes.h>
#include <stdarg.h>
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

/* The note of a line that is not a whole datagram. */
static const char *note_of(const st_cap_rec_t *r)
{
    switch (r->kind) {
    case ST_CAP_COL: return "collision";
    case ST_CAP_NOECHO: return "no echo";
    case ST_CAP_FLAG: return "doubtful byte";
    case ST_CAP_INC: return "incomplete (cut off)";
    default: return "";
    }
}

/* Bounded writer into the caller's buffer: once something does not fit,
 * the line is lost (st_cap_format() returns 0). */
typedef struct {
    char *buf;
    size_t n, o;
    bool full;
} out_t;

#if defined(__GNUC__)
static void put_s(out_t *w, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#endif
static void put_s(out_t *w, const char *fmt, ...)
{
    if (w->full) {
        return;
    }
    va_list ap;
    va_start(ap, fmt);
    const int k = vsnprintf(w->buf + w->o, w->n - w->o, fmt, ap);
    va_end(ap);
    if (k < 0 || (size_t)k >= w->n - w->o) {
        w->full = true;
        return;
    }
    w->o += (size_t)k;
}

/* One decoded value in a unit people read off an instrument: angles in
 * degrees, speeds in knots, logs and distances in nautical miles,
 * temperatures in degrees C (the codec's values are SI). */
static void put_value(out_t *w, const st_value_t *v)
{
    put_s(w, "%s=", st_quantity_name(v->q));
    switch (v->kind) {
    case ST_V_CODE: put_s(w, "%" PRId32, v->code); return;
    case ST_V_TEXT: put_s(w, "\"%s\"", v->text); return;
    case ST_V_DATE: put_s(w, "%04u-%02u-%02u", v->date.year, v->date.month, v->date.day); return;
    case ST_V_TIME: put_s(w, "%02u:%02u:%02u", v->time.hour, v->time.min, v->time.sec); return;
    default: break;
    }
    const double x = v->value;
    switch (v->q) {
    case ST_Q_WIND_ANGLE_APPARENT:
    case ST_Q_COURSE_OVER_GROUND_MAGNETIC:
    case ST_Q_HEADING_MAGNETIC:
    case ST_Q_RUDDER_ANGLE:
    case ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC:
    case ST_Q_MAGNETIC_VARIATION:
    case ST_Q_WAYPOINT_BEARING_TRUE:
    case ST_Q_WAYPOINT_BEARING_MAGNETIC: put_s(w, "%.1f deg", x * (180.0 / 3.14159265358979323846)); return;
    case ST_Q_WIND_SPEED_APPARENT:
    case ST_Q_SPEED_THROUGH_WATER:
    case ST_Q_SPEED_OVER_GROUND: put_s(w, "%.2f kn", x * 3600.0 / 1852.0); return;
    case ST_Q_TRIP_LOG:
    case ST_Q_TOTAL_LOG:
    case ST_Q_CROSS_TRACK_ERROR:
    case ST_Q_WAYPOINT_DISTANCE: put_s(w, "%.3f nm", x / 1852.0); return;
    case ST_Q_DEPTH_BELOW_TRANSDUCER: put_s(w, "%.2f m", x); return;
    case ST_Q_WATER_TEMPERATURE: put_s(w, "%.1f C", x - 273.15); return;
    case ST_Q_LATITUDE:
    case ST_Q_LONGITUDE:
    case ST_Q_LATITUDE_RAW:
    case ST_Q_LONGITUDE_RAW:
    case ST_Q_WAYPOINT_DEF_LATITUDE:
    case ST_Q_WAYPOINT_DEF_LONGITUDE: put_s(w, "%.5f deg", x); return;
    default: put_s(w, "%g", x); return;
    }
}

/* The note of a datagram that went through (RX, TX): the type's name and
 * what the codec decodes from it. */
static void put_decoded(out_t *w, const st_cap_rec_t *r)
{
    const st_dgram_info_t *info = st_codec_info(r->b[0]);
    put_s(w, "%s", info && info->name ? info->name : "unknown");
    st_decoded_t dec;
    const st_dec_status_t ds = st_codec_decode(r->b, r->len, &dec);
    if (ds == ST_DEC_BAD_LENGTH) {
        put_s(w, ": bad length");
        return;
    }
    if (ds != ST_DEC_OK) {
        return;
    }
    for (uint8_t i = 0; i < dec.n && i < ST_DEC_MAX_VALUES; i++) {
        put_s(w, i ? ", " : ": ");
        put_value(w, &dec.v[i]);
    }
    if (dec.flags) {
        put_s(w, "%sflags=0x%04" PRIX32, dec.n ? ", " : ": ", dec.flags);
    }
}

size_t st_cap_format(const st_cap_rec_t *r, char *buf, size_t n)
{
    out_t w = {.buf = buf, .n = n};
    if (!n) {
        return 0;
    }
    buf[0] = '\0';
    put_s(&w, "%-9" PRIu32 " %-6s ", r->t_ms, st_cap_kind_name(r->kind));
    if (r->kind == ST_CAP_MARK) {
        /* The note as text; anything not printable becomes '?' so the line stays one line. */
        for (uint8_t i = 0; i < r->len; i++) {
            const uint8_t ch = r->b[i];
            put_s(&w, "%c", ch >= 0x20 && ch < 0x7F ? (char)ch : '?');
        }
    } else {
        const size_t start = w.o;
        for (uint8_t i = 0; i < r->len; i++) {
            put_s(&w, i ? " %02X" : "%02X", r->b[i]);
        }
        /* Pad the bytes column; always at least two spaces before the note (st_cap_parse). */
        const size_t used = w.o - start;
        put_s(&w, "%*s", used < 28 ? (int)(30 - used) : 2, "");
        if ((r->kind == ST_CAP_RX || r->kind == ST_CAP_TX) && r->len) {
            put_decoded(&w, r);
        } else {
            put_s(&w, "%s", note_of(r));
        }
    }
    put_s(&w, "\n");
    if (w.full) {
        buf[0] = '\0';
        return 0;
    }
    return w.o;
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
            return false; /* not a byte where one belongs */
        }
        if (out->len >= ST_CAP_MAX_BYTES) {
            return false;
        }
        out->b[out->len++] = (uint8_t)(hi << 4 | lo);
        p += 2;
        if (p[0] != ' ' || p[1] == ' ' || p[1] == '\0' || p[1] == '\n' || p[1] == '\r') {
            break; /* end of line, a trailing space, or two spaces before the note */
        }
        p++;
    }
    return out->len > 0;
}
