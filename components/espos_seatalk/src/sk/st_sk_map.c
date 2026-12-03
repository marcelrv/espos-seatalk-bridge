/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 */
#include "st_sk_map.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const st_sk_qpath_t k_qpaths[] = {
    {ST_Q_DEPTH_BELOW_TRANSDUCER, "environment.depth.belowTransducer", "depth"},
    {ST_Q_WIND_ANGLE_APPARENT, "environment.wind.angleApparent", "awa"},
    {ST_Q_WIND_SPEED_APPARENT, "environment.wind.speedApparent", "aws"},
    {ST_Q_SPEED_THROUGH_WATER, "navigation.speedThroughWater", "stw"},
    {ST_Q_TRIP_LOG, "navigation.trip.log", "trip"},
    {ST_Q_TOTAL_LOG, "navigation.log", "log"},
    {ST_Q_WATER_TEMPERATURE, "environment.water.temperature", "wtemp"},
    {ST_Q_SPEED_OVER_GROUND, "navigation.speedOverGround", "sog"},
    {ST_Q_COURSE_OVER_GROUND_MAGNETIC, "navigation.courseOverGroundMagnetic", "cog"},
    {ST_Q_HEADING_MAGNETIC, "navigation.headingMagnetic", "hdg"},
    {ST_Q_RUDDER_ANGLE, "steering.rudderAngle", "rudder"},
    /* Decode-only: no source to choose, no config key. */
    {ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC, "steering.autopilot.target.headingMagnetic", NULL},
    {ST_Q_AUTOPILOT_STATE, "steering.autopilot.state", NULL},
    {ST_Q_MAGNETIC_VARIATION, "navigation.magneticVariation", NULL},
    {ST_Q_CROSS_TRACK_ERROR, "navigation.courseRhumbline.crossTrackError", NULL},
    {ST_Q_WAYPOINT_BEARING_TRUE, "navigation.courseRhumbline.nextPoint.bearingTrue", NULL},
    {ST_Q_WAYPOINT_BEARING_MAGNETIC, "navigation.courseRhumbline.nextPoint.bearingMagnetic", NULL},
    {ST_Q_WAYPOINT_DISTANCE, "navigation.courseRhumbline.nextPoint.distance", NULL},
    {ST_Q_WAYPOINT_NAME, "navigation.courseRhumbline.nextPoint.ID", NULL},
    {ST_Q_SATELLITES, "navigation.gnss.satellites", NULL},
};
#define N_QPATHS (sizeof k_qpaths / sizeof k_qpaths[0])
_Static_assert(N_QPATHS == ST_SK_N_QPATHS, "update ST_SK_N_QPATHS");

static const st_sk_sub_t k_subs[] = {
    {"environment.depth.belowTransducer", ST_Q_DEPTH_BELOW_TRANSDUCER, ST_SK_ROLE_DIRECT, 1000},
    {"environment.wind.angleApparent", ST_Q_WIND_ANGLE_APPARENT, ST_SK_ROLE_DIRECT, 500},
    {"environment.wind.speedApparent", ST_Q_WIND_SPEED_APPARENT, ST_SK_ROLE_DIRECT, 500},
    {"navigation.speedThroughWater", ST_Q_SPEED_THROUGH_WATER, ST_SK_ROLE_DIRECT, 1000},
    {"navigation.trip.log", ST_Q_TRIP_LOG, ST_SK_ROLE_DIRECT, 1000},
    {"navigation.log", ST_Q_TOTAL_LOG, ST_SK_ROLE_DIRECT, 1000},
    {"environment.water.temperature", ST_Q_WATER_TEMPERATURE, ST_SK_ROLE_DIRECT, 1000},
    {"navigation.speedOverGround", ST_Q_SPEED_OVER_GROUND, ST_SK_ROLE_DIRECT, 1000},
    {"navigation.courseOverGroundMagnetic", ST_Q_COURSE_OVER_GROUND_MAGNETIC, ST_SK_ROLE_DIRECT, 1000},
    {"navigation.headingMagnetic", ST_Q_HEADING_MAGNETIC, ST_SK_ROLE_DIRECT, 1000},
    {"steering.rudderAngle", ST_Q_RUDDER_ANGLE, ST_SK_ROLE_DIRECT, 1000},
    {"navigation.headingTrue", ST_Q_HEADING_MAGNETIC, ST_SK_ROLE_TRUE_HDG, 1000},
    {"navigation.courseOverGroundTrue", ST_Q_COURSE_OVER_GROUND_MAGNETIC, ST_SK_ROLE_TRUE_COG, 1000},
    {"navigation.magneticVariation", ST_Q_NONE, ST_SK_ROLE_VARIATION, 1000},
    {"navigation.position", ST_Q_LATITUDE, ST_SK_ROLE_POSITION, 1000},
    {"navigation.datetime", ST_Q_TIME, ST_SK_ROLE_DATETIME, 1000},
};
#define N_SUBS (sizeof k_subs / sizeof k_subs[0])
_Static_assert(N_SUBS == ST_SK_N_SUBS, "update ST_SK_N_SUBS");

const st_sk_qpath_t *st_sk_qpaths(size_t *count)
{
    if (count) {
        *count = N_QPATHS;
    }
    return k_qpaths;
}

const st_sk_sub_t *st_sk_subs(size_t *count)
{
    if (count) {
        *count = N_SUBS;
    }
    return k_subs;
}

static const st_sk_qpath_t *find_q(st_quantity_t q)
{
    for (size_t i = 0; i < N_QPATHS; i++) {
        if (k_qpaths[i].q == q) {
            return &k_qpaths[i];
        }
    }
    return NULL;
}

const char *st_sk_path_of(st_quantity_t q)
{
    const st_sk_qpath_t *p = find_q(q);
    return p ? p->path : NULL;
}

const char *st_sk_src_name_of(st_quantity_t q)
{
    const st_sk_qpath_t *p = find_q(q);
    return p ? p->src : NULL;
}

const char *st_sk_out_path(size_t i)
{
    if (i < N_QPATHS) {
        return k_qpaths[i].path;
    }
    if (i == N_QPATHS) {
        return ST_SK_PATH_POSITION;
    }
    if (i == N_QPATHS + 1) {
        return ST_SK_PATH_DATETIME;
    }
    return NULL;
}

int st_sk_out_index(const char *path)
{
    if (!path) {
        return -1;
    }
    for (size_t i = 0; i < ST_SK_N_OUT; i++) {
        const char *p = st_sk_out_path(i);
        if (p == path || strcmp(p, path) == 0) { /* the callers pass table pointers: usually the first test */
            return (int)i;
        }
    }
    return -1;
}

int st_sk_src_index(st_quantity_t q)
{
    int idx = 0;
    for (size_t i = 0; i < N_QPATHS; i++) {
        if (!k_qpaths[i].src) {
            continue;
        }
        if (k_qpaths[i].q == q) {
            return idx < ST_SK_N_SRC ? idx : -1;
        }
        idx++;
    }
    return -1;
}

const char *st_sk_code_name(st_quantity_t q, int32_t code)
{
    if (q == ST_Q_AUTOPILOT_STATE) {
        switch (code) {
        case ST_AP_STANDBY: return "standby";
        case ST_AP_AUTO: return "auto";
        case ST_AP_WIND: return "wind";
        case ST_AP_ROUTE: return "route";
        default: break;
        }
    }
    return NULL;
}

size_t st_sk_format_json(const st_value_t *v, char *buf, size_t size)
{
    if (!buf || size == 0) {
        return 0;
    }
    buf[0] = '\0';
    if (!v) {
        return 0;
    }
    const char *s = NULL;
    size_t max = 0;
    if (v->kind == ST_V_TEXT) {
        s = v->text;
        max = ST_TEXT_MAX;
    } else if (v->kind == ST_V_CODE) {
        s = st_sk_code_name(v->q, v->code);
        max = s ? strlen(s) : 0;
    }
    if (!s) {
        return 0;
    }
    size_t len = 0;
    while (len <= max && s[len] != '\0') {
        len++;
    }
    if (len > max) { /* unterminated */
        return 0;
    }
    /* The text comes from the bus: it can hold quotes and backslashes (82's
     * characters are 0x30..0x6F) or, when malformed, any byte. */
    size_t n = 0;
    if (size < 3) {
        return 0;
    }
    buf[n++] = '"';
    for (size_t i = 0; i < len; i++) {
        const unsigned char c = (unsigned char)s[i];
        const bool esc = c == '"' || c == '\\';
        if (c < 0x20 || c > 0x7E || n + (esc ? 2u : 1u) + 2u > size) {
            buf[0] = '\0';
            return 0;
        }
        if (esc) {
            buf[n++] = '\\';
        }
        buf[n++] = (char)c;
    }
    buf[n++] = '"';
    buf[n] = '\0';
    return n;
}

bool st_sk_is_own_source(const char *source, const char *hostname)
{
    if (!source || !hostname || !*hostname) {
        return false;
    }
    const size_t n = strlen(hostname);
    if (strncmp(source, hostname, n) != 0) {
        return false;
    }
    return source[n] == '\0' || source[n] == '.';
}

double st_sk_wrap_2pi(double x)
{
    const double twopi = 6.283185307179586;
    if (!isfinite(x)) {
        return x;
    }
    x = fmod(x, twopi);
    if (x < 0) {
        x += twopi;
    }
    if (x >= twopi) { /* a tiny negative value plus 2pi rounds up to 2pi */
        x = 0;
    }
    return x;
}

const char *st_sk_defective_path(uint8_t cmd)
{
    switch (cmd) {
    case 0x00: return st_sk_path_of(ST_Q_DEPTH_BELOW_TRANSDUCER);
    case 0x23: return st_sk_path_of(ST_Q_WATER_TEMPERATURE);
    default: return NULL;
    }
}

static bool is_ws(char c)
{
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

st_sk_val_t st_sk_parse_value(const char *s, double *out)
{
    if (!s) {
        return ST_SK_VAL_BAD;
    }
    while (is_ws(*s)) {
        s++;
    }
    if (strncmp(s, "null", 4) == 0) {
        const char *t = s + 4;
        while (is_ws(*t)) {
            t++;
        }
        return *t == '\0' ? ST_SK_VAL_NULL : ST_SK_VAL_BAD;
    }
    /* Only JSON number characters: strtod would also take hex, inf, nan. */
    if (*s != '-' && !isdigit((unsigned char)*s)) {
        return ST_SK_VAL_BAD;
    }
    for (const char *c = s; *c; c++) {
        if (!isdigit((unsigned char)*c) && !is_ws(*c) && !strchr("+-.eE", *c)) {
            return ST_SK_VAL_BAD;
        }
    }
    char *end = NULL;
    const double v = strtod(s, &end);
    if (end == s) {
        return ST_SK_VAL_BAD;
    }
    while (is_ws(*end)) {
        end++;
    }
    if (*end != '\0' || !isfinite(v)) {
        return ST_SK_VAL_BAD;
    }
    *out = v;
    return ST_SK_VAL_NUMBER;
}

/* n digits at *s as a number, or -1; advances *s. */
static int digits(const char **s, int n)
{
    int v = 0;
    for (int i = 0; i < n; i++) {
        if (!isdigit((unsigned char)**s)) {
            return -1;
        }
        v = v * 10 + (**s - '0');
        (*s)++;
    }
    return v;
}

static bool skip_char(const char **s, char c)
{
    if (**s != c) {
        return false;
    }
    (*s)++;
    return true;
}

bool st_sk_parse_time(const char *iso, int64_t *ms)
{
    if (!iso || !ms) {
        return false;
    }
    const char *s = iso;
    int y, mo, d, h, mi, sec;
    if ((y = digits(&s, 4)) < 0 || !skip_char(&s, '-') || (mo = digits(&s, 2)) < 0 || !skip_char(&s, '-') ||
        (d = digits(&s, 2)) < 0 || !(skip_char(&s, 'T') || skip_char(&s, 't')) || (h = digits(&s, 2)) < 0 ||
        !skip_char(&s, ':') ||
        (mi = digits(&s, 2)) < 0 || !skip_char(&s, ':') || (sec = digits(&s, 2)) < 0) {
        return false;
    }
    static const uint8_t mdays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (y < 1970 || mo < 1 || mo > 12 || h > 23 || mi > 59 || sec > 59) {
        return false;
    }
    const bool leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    if (d < 1 || d > mdays[mo - 1] + (mo == 2 && leap ? 1 : 0)) {
        return false;
    }
    int frac = 0;
    if (*s == '.') {
        s++;
        if (!isdigit((unsigned char)*s)) {
            return false;
        }
        for (int scale = 100; isdigit((unsigned char)*s); s++) {
            frac += (*s - '0') * scale;
            scale /= 10;
        }
    }
    int off_min = 0;
    if (*s == 'Z' || *s == 'z') {
        s++;
    } else if (*s == '+' || *s == '-') {
        const int sign = *s++ == '-' ? -1 : 1;
        const int oh = digits(&s, 2);
        if (oh < 0 || oh > 23 || !skip_char(&s, ':')) {
            return false;
        }
        const int om = digits(&s, 2);
        if (om < 0 || om > 59) {
            return false;
        }
        off_min = sign * (oh * 60 + om);
    } else {
        return false;
    }
    if (*s != '\0') {
        return false;
    }
    /* Days since 1970-01-01, counting years from March. */
    const int yy = mo <= 2 ? y - 1 : y;
    const int doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const int64_t days = (int64_t)yy * 365 + yy / 4 - yy / 100 + yy / 400 + doy - 719468;
    *ms = (((days * 24 + h) * 60 + mi - off_min) * 60 + sec) * 1000 + frac;
    return true;
}

/* The number in [s, s + n) as a JSON number (strict characters only). */
static bool token_number(const char *s, size_t n, double *out)
{
    char tmp[32];
    /* A longer token is still a valid number (trailing zeros): copy it to
     * the heap rather than refuse the whole position. */
    char *buf = n < sizeof tmp ? tmp : malloc(n + 1);
    if (n == 0 || !buf) {
        return false;
    }
    memcpy(buf, s, n);
    buf[n] = '\0';
    const bool ok = st_sk_parse_value(buf, out) == ST_SK_VAL_NUMBER;
    if (buf != tmp) {
        free(buf);
    }
    return ok;
}

/* One escape of a member name, *s just past the backslash: moves past it.
 * \uXXXX outside ASCII gives a byte no name we look for contains (a
 * surrogate pair is two such escapes); that is enough to tell names apart. */
static bool decode_escape(const char **s, unsigned *c)
{
    static const char from[] = "\"\\/bfnrt", to[] = "\"\\/\b\f\n\r\t";
    const char e = *(*s)++;
    const char *f = e ? strchr(from, e) : NULL;
    if (f) {
        *c = (unsigned char)to[f - from];
        return true;
    }
    if (e != 'u') {
        return false;
    }
    unsigned v = 0;
    for (int i = 0; i < 4; i++) {
        const char h = *(*s)++;
        if (!isxdigit((unsigned char)h)) {
            return false;
        }
        v = v * 16 + (unsigned)(isdigit((unsigned char)h) ? h - '0' : (tolower((unsigned char)h) - 'a' + 10));
    }
    *c = v < 0x80 ? v : 0x80;
    return true;
}

/* *s at the first character of a value: moves it past the value and
 * remembers where the value began and ended. Strings, numbers, literals and
 * nested objects or arrays are skipped; an escape in a string is stepped over
 * (its content is never used). */
static bool skip_json_value(const char **s, const char **begin, const char **end)
{
    int depth = 0;
    const char *p = *s;
    *begin = p;
    for (; *p; p++) {
        if (*p == '"') {
            for (p++; *p && *p != '"'; p++) {
                if (*p == '\\' && !*++p) { /* an escape: skip the escaped character */
                    return false;
                }
            }
            if (!*p) {
                return false;
            }
        } else if (*p == '{' || *p == '[') {
            depth++;
        } else if (*p == '}' || *p == ']') {
            if (depth == 0) {
                break;
            }
            depth--;
        } else if (depth == 0 && (*p == ',' || is_ws(*p))) {
            break;
        }
    }
    if (depth != 0 || p == *begin) {
        return false;
    }
    *end = p;
    *s = p;
    return true;
}

bool st_sk_parse_position(const char *s, double *lat, double *lon)
{
    double la = 0, lo = 0;
    bool have_la = false, have_lo = false;
    if (!s || !lat || !lon) {
        return false;
    }
    while (is_ws(*s)) {
        s++;
    }
    if (*s++ != '{') {
        return false;
    }
    for (;;) {
        while (is_ws(*s)) {
            s++;
        }
        if (*s++ != '"') {
            return false;
        }
        /* The member name, decoded (escapes included, so "lat\u0069tude" is
         * latitude too). Only names up to 15 characters can matter; a longer
         * one is kept as "too long" and never matches. */
        char key[16];
        size_t kn = 0;
        while (*s && *s != '"') {
            unsigned c = (unsigned char)*s++;
            if (c == '\\') {
                if (!decode_escape(&s, &c)) {
                    return false;
                }
            }
            if (kn < sizeof key) {
                key[kn] = (char)c;
            }
            kn++;
        }
        if (*s != '"') {
            return false;
        }
        s++;
        while (is_ws(*s)) {
            s++;
        }
        if (*s++ != ':') {
            return false;
        }
        while (is_ws(*s)) {
            s++;
        }
        const char *vb, *ve;
        if (!skip_json_value(&s, &vb, &ve)) {
            return false;
        }
        const bool is_lat = kn == 8 && memcmp(key, "latitude", 8) == 0;
        const bool is_lon = kn == 9 && memcmp(key, "longitude", 9) == 0;
        if (is_lat || is_lon) {
            double v;
            if ((is_lat ? have_la : have_lo) || !token_number(vb, (size_t)(ve - vb), &v)) {
                return false;
            }
            if (is_lat) {
                la = v;
                have_la = true;
            } else {
                lo = v;
                have_lo = true;
            }
        }
        while (is_ws(*s)) {
            s++;
        }
        if (*s == ',') {
            s++;
            continue;
        }
        if (*s++ != '}') {
            return false;
        }
        break;
    }
    while (is_ws(*s)) {
        s++;
    }
    if (*s != '\0' || !have_la || !have_lo || !isfinite(la) || !isfinite(lo) || fabs(la) > 90.0 || fabs(lo) > 180.0) {
        return false;
    }
    *lat = la;
    *lon = lo;
    return true;
}

bool st_sk_parse_datetime(const char *s, double *unix_s)
{
    char iso[41];
    size_t n = 0;
    int64_t ms;
    if (!s || !unix_s) {
        return false;
    }
    while (is_ws(*s)) {
        s++;
    }
    if (*s++ != '"') {
        return false;
    }
    while (*s && *s != '"' && *s != '\\' && n < sizeof iso - 1) {
        iso[n++] = *s++;
    }
    if (*s++ != '"') {
        return false;
    }
    while (is_ws(*s)) {
        s++;
    }
    if (*s != '\0') {
        return false;
    }
    iso[n] = '\0';
    if (!st_sk_parse_time(iso, &ms)) {
        return false;
    }
    *unix_s = (double)ms / 1000.0;
    return true;
}

static uint32_t hash_source(const char *s) /* FNV-1a */
{
    uint32_t h = 2166136261u;
    for (; s && *s; s++) {
        h = (h ^ (uint8_t)*s) * 16777619u;
    }
    return h;
}

bool st_sk_age_fresh(st_sk_age_t *a, int64_t *newest_off, const char *source, const char *timestamp, int64_t now_ms,
                     uint32_t limit_ms)
{
    int64_t ts;
    if (!st_sk_parse_time(timestamp, &ts)) {
        return true;
    }
    const int64_t off = ts - now_ms;
    const int64_t limit = (int64_t)limit_ms;
    const uint32_t src = hash_source(source);
    size_t slot = ST_SK_AGE_SOURCES;
    for (size_t i = 0; i < ST_SK_AGE_SOURCES && slot == ST_SK_AGE_SOURCES; i++) {
        if (a->e[i].used && a->e[i].src == src) {
            slot = i;
        }
    }
    if (slot == ST_SK_AGE_SOURCES) {
        /* A free entry, or that of the source not heard for longest, once
         * that is past the limit. */
        for (size_t i = 0; i < ST_SK_AGE_SOURCES; i++) {
            if (!a->e[i].used) {
                slot = i;
                break;
            }
            if (now_ms - a->e[i].seen_ms > limit &&
                (slot == ST_SK_AGE_SOURCES || a->e[i].seen_ms < a->e[slot].seen_ms)) {
                slot = i;
            }
        }
        if (slot == ST_SK_AGE_SOURCES) {
            return false;
        }
        memset(&a->e[slot], 0, sizeof a->e[slot]);
        a->e[slot].used = true;
        a->e[slot].src = src;
        a->e[slot].stab_off = off;
        a->e[slot].stab_ms = now_ms;
    }
    a->e[slot].seen_ms = now_ms;
    /* Until it has kept pace for the limit a source is also compared with the
     * newest off seen on any path; after that only with its own best. */
    const bool newest_ok = *newest_off == ST_SK_NEVER || off >= *newest_off - limit;
    const bool max_ok = a->e[slot].has_max && off >= a->e[slot].max_off - limit;
    const int64_t drift = off > a->e[slot].stab_off ? off - a->e[slot].stab_off : a->e[slot].stab_off - off;
    /* Below the limit itself, or a frozen timestamp (drift = elapsed time)
     * could pass as stable at a short limit. */
    const int64_t tol = limit / 2 < ST_SK_AGE_STABLE_MS ? limit / 2 : ST_SK_AGE_STABLE_MS;
    if (a->e[slot].proven ? max_ok : newest_ok && (!a->e[slot].has_max || max_ok)) {
        if (!a->e[slot].has_max) {
            a->e[slot].has_max = true;
            a->e[slot].max_off = off;
        } else if (off > a->e[slot].max_off) {
            a->e[slot].max_off = off;
        }
        /* Proven: its off has been stable for the limit, not just accepted. */
        if (drift > tol) {
            a->e[slot].stab_off = off;
            a->e[slot].stab_ms = now_ms;
        } else if (now_ms - a->e[slot].stab_ms >= limit) {
            a->e[slot].proven = true;
        }
    } else {
        if (drift > tol) {
            a->e[slot].stab_off = off;
            a->e[slot].stab_ms = now_ms;
            return false;
        }
        if (now_ms - a->e[slot].stab_ms < limit) {
            return false;
        }
        /* Kept pace with the device clock for the limit: accepted again. */
        a->e[slot].has_max = true;
        a->e[slot].proven = true;
        a->e[slot].max_off = off;
        a->e[slot].stab_off = off;
        a->e[slot].stab_ms = now_ms;
    }
    if (*newest_off == ST_SK_NEVER || off > *newest_off) {
        *newest_off = off;
    }
    return true;
}

bool st_sk_derive_mag(bool enabled, int64_t now_ms, double true_v, int64_t mag_ms, double variation,
                      int64_t variation_ms, uint32_t stale_ms, double *mag)
{
    if (!enabled || !isfinite(true_v) || !isfinite(variation) || variation_ms == ST_SK_NEVER) {
        return false;
    }
    if (now_ms - variation_ms > ST_SK_VARIATION_MAX_AGE_MS) {
        return false;
    }
    if (mag_ms != ST_SK_NEVER && now_ms - mag_ms <= (int64_t)stale_ms) {
        return false; /* the direct path is fresh and wins */
    }
    *mag = st_sk_wrap_2pi(true_v - variation);
    return true;
}

static bool variation_usable(int64_t now_ms, double v, int64_t ms)
{
    return isfinite(v) && ms != ST_SK_NEVER && now_ms - ms <= ST_SK_VARIATION_MAX_AGE_MS;
}

bool st_sk_pick_variation(int64_t now_ms, double sk_v, int64_t sk_ms, double bus_v, int64_t bus_ms, double *v,
                          int64_t *ms)
{
    if (!v || !ms) {
        return false;
    }
    if (variation_usable(now_ms, sk_v, sk_ms)) {
        *v = sk_v;
        *ms = sk_ms;
        return true;
    }
    if (variation_usable(now_ms, bus_v, bus_ms)) {
        *v = bus_v;
        *ms = bus_ms;
        return true;
    }
    return false;
}

bool st_sk_subst_from_name(const char *name, st_sk_subst_t *out)
{
    static const char *const names[] = {"off", "fallback", "replace"};
    if (!name || !out) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        if (strcmp(name, names[i]) == 0) {
            *out = (st_sk_subst_t)i;
            return true;
        }
    }
    return false;
}

bool st_sk_use_subst(st_sk_subst_t mode, int64_t now_ms, int64_t native_ms, uint32_t stale_ms)
{
    switch (mode) {
    case ST_SK_SUBST_REPLACE: return true;
    case ST_SK_SUBST_FALLBACK: return native_ms == ST_SK_NEVER || now_ms - native_ms > (int64_t)stale_ms;
    default: return false;
    }
}

/* ---------------------------------------------------- position, date, time */

size_t st_sk_format_position(double lat, double lon, char *buf, size_t size)
{
    int n;
    if (!buf || size == 0) return 0;
    buf[0] = '\0';
    if (!isfinite(lat) || !isfinite(lon) || fabs(lat) > 90.0 || fabs(lon) > 180.0) return 0;
    n = snprintf(buf, size, "{\"longitude\":%.7f,\"latitude\":%.7f}", lon, lat);
    if (n < 0 || (size_t)n >= size) {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)n;
}

size_t st_sk_format_datetime(unsigned year, unsigned month, unsigned day, unsigned hour, unsigned min, unsigned sec,
                             char *buf, size_t size)
{
    int n;
    if (!buf || size == 0) return 0;
    buf[0] = '\0';
    if (year > 9999 || month < 1 || month > 12 || day < 1 || day > 31 || hour > 23 || min > 59 || sec > 59) return 0;
    n = snprintf(buf, size, "\"%04u-%02u-%02uT%02u:%02u:%02uZ\"", year, month, day, hour, min, sec);
    if (n < 0 || (size_t)n >= size) {
        buf[0] = '\0';
        return 0;
    }
    return (size_t)n;
}

bool st_sk_pair_filtered(st_sk_pair_t *p, bool is_lon, double deg, int64_t now_ms, double *lat, double *lon)
{
    if (!p || !lat || !lon || !isfinite(deg)) return false;
    if (is_lon) {
        p->lon = deg;
        p->lon_ms = now_ms;
        p->have_lon = true;
        if (!p->have_lat || now_ms - p->lat_ms > ST_SK_PAIR_MS) return false;
    } else {
        p->lat = deg;
        p->lat_ms = now_ms;
        p->have_lat = true;
        if (!p->have_lon || now_ms - p->lon_ms > ST_SK_PAIR_MS) return false;
    }
    *lat = p->lat;
    *lon = p->lon;
    return true;
}

void st_sk_pair_published(st_sk_pair_t *p, int64_t now_ms)
{
    if (!p) return;
    p->have_pub = true;
    p->pub_ms = now_ms;
}

bool st_sk_pair_raw_due(const st_sk_pair_t *p, int64_t now_ms)
{
    if (!p) return false;
    return !p->have_pub || now_ms - p->pub_ms >= ST_SK_RAW_HOLD_MS;
}

static bool date_after(unsigned y, unsigned m, unsigned d, unsigned y0, unsigned m0, unsigned d0)
{
    if (y != y0) return y > y0;
    if (m != m0) return m > m0;
    return d > d0;
}

static void dt_set_cur(st_sk_dt_t *d, unsigned y, unsigned m, unsigned day, int64_t ms)
{
    d->year = y;
    d->month = m;
    d->day = day;
    d->cur_ms = ms;
    d->has_cur = true;
    d->cur_valid = true;
    d->has_next = false;
    d->has_cand = false;
}

static void dt_promote_next(st_sk_dt_t *d)
{
    dt_set_cur(d, d->next_year, d->next_month, d->next_day, d->next_ms);
}

void st_sk_datetime_date(st_sk_dt_t *d, unsigned year, unsigned month, unsigned day, int64_t now_ms)
{
    bool after;
    if (!d) return;
    if (!d->has_cur) {
        dt_set_cur(d, year, month, day, now_ms);
        return;
    }
    if (d->cur_valid && year == d->year && month == d->month && day == d->day) {
        d->cur_ms = now_ms;
        d->has_cand = false;
        return;
    }
    after = date_after(year, month, day, d->year, d->month, d->day);
    if (after) {
        if (d->cur_valid && d->has_tod && d->last_tod >= 12 * 3600) {
            /* afternoon or evening: the next day, sent before midnight. Wait for midnight. */
            d->next_year = year;
            d->next_month = month;
            d->next_day = day;
            d->next_ms = now_ms;
            d->has_next = true;
        } else {
            /* the day is over (cur invalid) or it is morning: a forward correction */
            dt_set_cur(d, year, month, day, now_ms);
        }
        return;
    }
    /* before the current date, or the same date while it is invalid: a late frame of an old day.
     * It may replace cur only when this same date has kept arriving for ST_SK_DATE_MAX_AGE_MS while
     * cur was not refreshed (a genuine step back, e.g. a simulator reset). One late frame never does. */
    if (d->has_cand && year == d->cand_year && month == d->cand_month && day == d->cand_day &&
        now_ms - d->cand_last_ms <= ST_SK_DATE_MAX_AGE_MS) {
        d->cand_last_ms = now_ms;
        if (now_ms - d->cand_first_ms >= ST_SK_DATE_MAX_AGE_MS && now_ms - d->cur_ms > ST_SK_DATE_MAX_AGE_MS) {
            dt_set_cur(d, year, month, day, now_ms);
        }
        return;
    }
    d->cand_year = year;
    d->cand_month = month;
    d->cand_day = day;
    d->cand_first_ms = now_ms;
    d->cand_last_ms = now_ms;
    d->has_cand = true;
}

size_t st_sk_datetime_time(st_sk_dt_t *d, unsigned hour, unsigned min, unsigned sec, int64_t now_ms, char *buf,
                           size_t size)
{
    const int32_t tod = (int32_t)(hour * 3600u + min * 60u + sec);
    bool back;
    if (buf && size > 0) buf[0] = '\0';
    if (!d) return 0;
    back = d->has_tod && d->last_tod - tod > ST_SK_MIDNIGHT_BACK_S;
    d->last_tod = tod;
    d->has_tod = true;
    if (back) {
        /* midnight passed: a fresh pending next day is now the day. Without one, or with one that
         * stopped arriving, the current date is over; it stays (cur_ms) as the lower bound. */
        if (d->has_next && now_ms - d->next_ms <= ST_SK_DATE_MAX_AGE_MS) {
            dt_promote_next(d);
        } else {
            d->has_next = false;
            d->cur_valid = false;
        }
    } else if (d->has_next && now_ms - d->cur_ms > ST_SK_DATE_MAX_AGE_MS &&
               tod < 24 * 3600 - ST_SK_MIDNIGHT_HOLD_S) {
        /* the current date stopped arriving while the next one keeps coming: the day changed.
         * Not in the last hour of the day: midnight promotes it then. */
        dt_promote_next(d);
    }
    if (!d->has_cur || !d->cur_valid || now_ms - d->cur_ms > ST_SK_DATE_MAX_AGE_MS) return 0;
    return st_sk_format_datetime(d->year, d->month, d->day, hour, min, sec, buf, size);
}
