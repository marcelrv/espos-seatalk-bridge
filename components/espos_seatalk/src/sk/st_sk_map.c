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
    {ST_Q_DEPTH_BELOW_TRANSDUCER, "environment.depth.belowTransducer"},
    {ST_Q_WIND_ANGLE_APPARENT, "environment.wind.angleApparent"},
    {ST_Q_WIND_SPEED_APPARENT, "environment.wind.speedApparent"},
    {ST_Q_SPEED_THROUGH_WATER, "navigation.speedThroughWater"},
    {ST_Q_TRIP_LOG, "navigation.trip.log"},
    {ST_Q_TOTAL_LOG, "navigation.log"},
    {ST_Q_WATER_TEMPERATURE, "environment.water.temperature"},
    {ST_Q_SPEED_OVER_GROUND, "navigation.speedOverGround"},
    {ST_Q_COURSE_OVER_GROUND_MAGNETIC, "navigation.courseOverGroundMagnetic"},
    {ST_Q_HEADING_MAGNETIC, "navigation.headingMagnetic"},
    {ST_Q_RUDDER_ANGLE, "steering.rudderAngle"},
    {ST_Q_AUTOPILOT_TARGET_HEADING_MAGNETIC, "steering.autopilot.target.headingMagnetic"},
    {ST_Q_AUTOPILOT_STATE, "steering.autopilot.state"},
    {ST_Q_MAGNETIC_VARIATION, "navigation.magneticVariation"},
    {ST_Q_CROSS_TRACK_ERROR, "navigation.courseRhumbline.crossTrackError"},
    {ST_Q_WAYPOINT_BEARING_TRUE, "navigation.courseRhumbline.nextPoint.bearingTrue"},
    {ST_Q_WAYPOINT_BEARING_MAGNETIC, "navigation.courseRhumbline.nextPoint.bearingMagnetic"},
    {ST_Q_WAYPOINT_DISTANCE, "navigation.courseRhumbline.nextPoint.distance"},
    {ST_Q_WAYPOINT_NAME, "navigation.courseRhumbline.nextPoint.ID"},
    {ST_Q_SATELLITES, "navigation.gnss.satellites"},
    {ST_Q_LAMP_LEVEL, ST_SK_PATH_LAMP_LEVEL},
};
#define N_QPATHS (sizeof k_qpaths / sizeof k_qpaths[0])
_Static_assert(N_QPATHS == ST_SK_N_QPATHS, "update ST_SK_N_QPATHS");

static const st_sk_sub_t k_subs[] = {
    {"environment.depth.belowTransducer", ST_Q_DEPTH_BELOW_TRANSDUCER, ST_SK_ROLE_DIRECT, 1000, ST_SK_COURSE_NONE},
    {"environment.wind.angleApparent", ST_Q_WIND_ANGLE_APPARENT, ST_SK_ROLE_DIRECT, 500, ST_SK_COURSE_NONE},
    {"environment.wind.speedApparent", ST_Q_WIND_SPEED_APPARENT, ST_SK_ROLE_DIRECT, 500, ST_SK_COURSE_NONE},
    {"navigation.speedThroughWater", ST_Q_SPEED_THROUGH_WATER, ST_SK_ROLE_DIRECT, 1000, ST_SK_COURSE_NONE},
    {"navigation.trip.log", ST_Q_TRIP_LOG, ST_SK_ROLE_DIRECT, 1000, ST_SK_COURSE_NONE},
    {"navigation.log", ST_Q_TOTAL_LOG, ST_SK_ROLE_DIRECT, 1000, ST_SK_COURSE_NONE},
    {"environment.water.temperature", ST_Q_WATER_TEMPERATURE, ST_SK_ROLE_DIRECT, 1000, ST_SK_COURSE_NONE},
    {"navigation.speedOverGround", ST_Q_SPEED_OVER_GROUND, ST_SK_ROLE_DIRECT, 1000, ST_SK_COURSE_NONE},
    {"navigation.courseOverGroundMagnetic", ST_Q_COURSE_OVER_GROUND_MAGNETIC, ST_SK_ROLE_DIRECT, 1000, ST_SK_COURSE_NONE},
    {"navigation.headingMagnetic", ST_Q_HEADING_MAGNETIC, ST_SK_ROLE_DIRECT, 1000, ST_SK_COURSE_NONE},
    {"steering.rudderAngle", ST_Q_RUDDER_ANGLE, ST_SK_ROLE_DIRECT, 1000, ST_SK_COURSE_NONE},
    {"navigation.headingTrue", ST_Q_HEADING_MAGNETIC, ST_SK_ROLE_TRUE_HDG, 1000, ST_SK_COURSE_NONE},
    {"navigation.courseOverGroundTrue", ST_Q_COURSE_OVER_GROUND_MAGNETIC, ST_SK_ROLE_TRUE_COG, 1000, ST_SK_COURSE_NONE},
    {"navigation.magneticVariation", ST_Q_NONE, ST_SK_ROLE_VARIATION, 1000, ST_SK_COURSE_NONE},
    {"navigation.position", ST_Q_LATITUDE, ST_SK_ROLE_POSITION, 1000, ST_SK_COURSE_NONE},
    {"navigation.datetime", ST_Q_TIME, ST_SK_ROLE_DATETIME, 1000, ST_SK_COURSE_NONE},
    /* Not a value for the bus: who wrote it last (a 36 never clears another source's). */
    {"notifications.mob", ST_Q_NONE, ST_SK_ROLE_MOB, 1000, ST_SK_COURSE_NONE},
    /* Course to the next waypoint (85, 82), three families, see st_sk_course_t. */
    {"navigation.courseRhumbline.crossTrackError", ST_Q_CROSS_TRACK_ERROR, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_RHUMBLINE},
    {"navigation.courseRhumbline.nextPoint.bearingTrue", ST_Q_WAYPOINT_BEARING_TRUE, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_RHUMBLINE},
    {"navigation.courseRhumbline.nextPoint.bearingMagnetic", ST_Q_WAYPOINT_BEARING_MAGNETIC, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_RHUMBLINE},
    {"navigation.courseRhumbline.nextPoint.distance", ST_Q_WAYPOINT_DISTANCE, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_RHUMBLINE},
    {"navigation.courseRhumbline.nextPoint.ID", ST_Q_WAYPOINT_NAME, ST_SK_ROLE_WP_NAME, 1000, ST_SK_COURSE_RHUMBLINE},   /* NMEA 0183 RMB, APB */
    {"navigation.courseRhumbline.nextPoint.name", ST_Q_WAYPOINT_NAME, ST_SK_ROLE_WP_NAME, 1000, ST_SK_COURSE_RHUMBLINE}, /* NMEA 2000 129285 */
    {"navigation.courseGreatCircle.crossTrackError", ST_Q_CROSS_TRACK_ERROR, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_GREAT_CIRCLE},
    {"navigation.courseGreatCircle.nextPoint.bearingTrue", ST_Q_WAYPOINT_BEARING_TRUE, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_GREAT_CIRCLE},
    {"navigation.courseGreatCircle.nextPoint.bearingMagnetic", ST_Q_WAYPOINT_BEARING_MAGNETIC, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_GREAT_CIRCLE},
    {"navigation.courseGreatCircle.nextPoint.distance", ST_Q_WAYPOINT_DISTANCE, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_GREAT_CIRCLE},
    {"navigation.courseGreatCircle.nextPoint.name", ST_Q_WAYPOINT_NAME, ST_SK_ROLE_WP_NAME, 1000, ST_SK_COURSE_GREAT_CIRCLE},
    {"navigation.course.calcValues.crossTrackError", ST_Q_CROSS_TRACK_ERROR, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_CALC},
    {"navigation.course.calcValues.bearingTrue", ST_Q_WAYPOINT_BEARING_TRUE, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_CALC},
    {"navigation.course.calcValues.bearingMagnetic", ST_Q_WAYPOINT_BEARING_MAGNETIC, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_CALC},
    {"navigation.course.calcValues.distance", ST_Q_WAYPOINT_DISTANCE, ST_SK_ROLE_COURSE, 1000, ST_SK_COURSE_CALC},
    {"navigation.course.nextPoint", ST_Q_WAYPOINT_NAME, ST_SK_ROLE_WP_POINT, 1000, ST_SK_COURSE_CALC},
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

bool st_sk_age_checked(st_sk_role_t role)
{
    return role != ST_SK_ROLE_WP_NAME && role != ST_SK_ROLE_WP_POINT && role != ST_SK_ROLE_MOB;
}

size_t st_sk_age_index(const st_sk_sub_t *sub)
{
    if (sub->course != ST_SK_COURSE_NONE) {
        return (ST_SK_N_SUBS - ST_SK_N_COURSE_SUBS) + (size_t)(sub->course - 1);
    }
    return (size_t)(sub - k_subs);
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

/* Signal K source filters (config key "src_<name>"). The index is the
 * filter's slot: the first eleven are the original ones, in their original
 * order; new ones go at the end. */
enum { F_DEPTH, F_AWA, F_AWS, F_STW, F_TRIP, F_LOG, F_WTEMP, F_SOG, F_COG, F_HDG, F_RUDDER,
       F_POSITION, F_DATETIME, F_VARIATION, F_COURSE, F_COUNT };
_Static_assert(F_COUNT == ST_SK_N_SRC, "update ST_SK_N_SRC");

static const char *const k_src_names[ST_SK_N_SRC] = {
    [F_DEPTH] = "depth",
    [F_AWA] = "awa",
    [F_AWS] = "aws",
    [F_STW] = "stw",
    [F_TRIP] = "trip",
    [F_LOG] = "log",
    [F_WTEMP] = "wtemp",
    [F_SOG] = "sog",
    [F_COG] = "cog",
    [F_HDG] = "hdg",
    [F_RUDDER] = "rudder",
    [F_POSITION] = "position",
    [F_DATETIME] = "datetime",
    [F_VARIATION] = "variation",
    [F_COURSE] = "course",
};

/* The quantities each filter feeds. A quantity that only goes bus -> Signal
 * K has none: there is no Signal K source to choose. */
static const struct {
    st_quantity_t q;
    uint8_t f;
} k_src_q[] = {
    {ST_Q_DEPTH_BELOW_TRANSDUCER, F_DEPTH},
    {ST_Q_WIND_ANGLE_APPARENT, F_AWA},
    {ST_Q_WIND_SPEED_APPARENT, F_AWS},
    {ST_Q_SPEED_THROUGH_WATER, F_STW},
    {ST_Q_TRIP_LOG, F_TRIP},
    {ST_Q_TOTAL_LOG, F_LOG},
    {ST_Q_WATER_TEMPERATURE, F_WTEMP},
    {ST_Q_SPEED_OVER_GROUND, F_SOG},
    {ST_Q_COURSE_OVER_GROUND_MAGNETIC, F_COG},
    {ST_Q_HEADING_MAGNETIC, F_HDG},
    {ST_Q_RUDDER_ANGLE, F_RUDDER},
    {ST_Q_LATITUDE, F_POSITION},
    {ST_Q_LONGITUDE, F_POSITION},
    {ST_Q_TIME, F_DATETIME},
    {ST_Q_DATE, F_DATETIME},
    {ST_Q_MAGNETIC_VARIATION, F_VARIATION},
    {ST_Q_CROSS_TRACK_ERROR, F_COURSE},
    {ST_Q_WAYPOINT_BEARING_TRUE, F_COURSE},
    {ST_Q_WAYPOINT_BEARING_MAGNETIC, F_COURSE},
    {ST_Q_WAYPOINT_DISTANCE, F_COURSE},
    {ST_Q_WAYPOINT_NAME, F_COURSE},
};

const char *st_sk_src_name_at(int f)
{
    return f >= 0 && f < ST_SK_N_SRC ? k_src_names[f] : NULL;
}

const char *st_sk_out_path(size_t i)
{
    if (i < N_QPATHS) {
        return k_qpaths[i].path;
    }
    static const char *const extra[] = {ST_SK_PATH_POSITION,       ST_SK_PATH_DATETIME,      ST_SK_PATH_DEST_NAME,
                                        ST_SK_PATH_ARRIVAL_CIRCLE, ST_SK_PATH_PERPENDICULAR, ST_SK_PATH_WP_POSITION};
    enum { N_EXTRA = sizeof extra / sizeof extra[0] };
    _Static_assert(N_QPATHS + N_EXTRA + ST_SK_AL_N == ST_SK_N_OUT, "update ST_SK_N_OUT");
    if (i < N_QPATHS + N_EXTRA) {
        return extra[i - N_QPATHS];
    }
    if (i < ST_SK_N_OUT) {
        return st_sk_alarm_path((st_sk_alarm_t)(i - N_QPATHS - N_EXTRA));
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
    for (size_t i = 0; i < sizeof k_src_q / sizeof k_src_q[0]; i++) {
        if (k_src_q[i].q == q) {
            return k_src_q[i].f;
        }
    }
    return -1;
}

const char *st_sk_src_name_of(st_quantity_t q)
{
    return st_sk_src_name_at(st_sk_src_index(q));
}

int st_sk_sub_src_index(const st_sk_sub_t *sub)
{
    if (!sub) {
        return -1;
    }
    if (sub->role == ST_SK_ROLE_VARIATION) { /* q is ST_Q_NONE: it feeds 99 and the magnetic fallback */
        return F_VARIATION;
    }
    if (sub->course != ST_SK_COURSE_NONE) { /* all three families, numbers and name */
        return F_COURSE;
    }
    return st_sk_src_index(sub->q); /* the true paths: the filter of the magnetic quantity they stand in for */
}

unsigned st_sk_src_drop_on_change(int f, const char *old_val, const char *new_val)
{
    if (strcmp(old_val ? old_val : "", new_val ? new_val : "") == 0) {
        return ST_SK_SRC_DROP_NONE;
    }
    switch (f) {
    case F_VARIATION: return ST_SK_SRC_DROP_VARIATION;
    case F_COURSE: return ST_SK_SRC_DROP_COURSE;
    default: return ST_SK_SRC_DROP_NONE; /* held stale_ms only */
    }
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

/* Appends the len characters of s at buf[*n], JSON-escaped, leaving room for
 * `reserve` more bytes and the NUL. The text comes from the bus: it can hold
 * quotes and backslashes (82's characters are 0x30..0x6F) or, when
 * malformed, any byte. False for a character that is not printable ASCII, or
 * when it does not fit. */
static bool put_escaped(char *buf, size_t size, size_t *n, const char *s, size_t len, size_t reserve)
{
    for (size_t i = 0; i < len; i++) {
        const unsigned char c = (unsigned char)s[i];
        const bool esc = c == '"' || c == '\\';
        if (c < 0x20 || c > 0x7E || *n + (esc ? 2u : 1u) + reserve + 1u > size) {
            return false;
        }
        if (esc) {
            buf[(*n)++] = '\\';
        }
        buf[(*n)++] = (char)c;
    }
    return true;
}

/* Appends s as it is (no escaping), as put_escaped(). */
static bool put_raw(char *buf, size_t size, size_t *n, const char *s, size_t reserve)
{
    const size_t len = strlen(s);
    if (*n + len + reserve + 1u > size) {
        return false;
    }
    memcpy(buf + *n, s, len);
    *n += len;
    return true;
}

/* The len characters of s as a JSON string, quotes included. Returns its
 * length, or 0 (buf is then "") as put_escaped(). size > 0. */
static size_t json_string(const char *s, size_t len, char *buf, size_t size)
{
    size_t n = 0;
    if (!put_raw(buf, size, &n, "\"", 1) || !put_escaped(buf, size, &n, s, len, 1) ||
        !put_raw(buf, size, &n, "\"", 0)) {
        buf[0] = '\0';
        return 0;
    }
    buf[n] = '\0';
    return n;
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
    return json_string(s, len, buf, size);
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

/* End of a JSON number (RFC 8259: -?(0|[1-9][0-9]*)(.[0-9]+)?([eE][+-]?[0-9]+)?)
 * starting at s, or NULL when s does not start with one. */
static const char *json_number_end(const char *s)
{
    if (*s == '-') {
        s++;
    }
    if (*s == '0') {
        s++;
    } else if (*s >= '1' && *s <= '9') {
        while (isdigit((unsigned char)*s)) {
            s++;
        }
    } else {
        return NULL;
    }
    if (*s == '.') {
        s++;
        if (!isdigit((unsigned char)*s)) {
            return NULL;
        }
        while (isdigit((unsigned char)*s)) {
            s++;
        }
    }
    if (*s == 'e' || *s == 'E') {
        s++;
        if (*s == '+' || *s == '-') {
            s++;
        }
        if (!isdigit((unsigned char)*s)) {
            return NULL;
        }
        while (isdigit((unsigned char)*s)) {
            s++;
        }
    }
    return s;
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
    /* Only a JSON number (not "1.", "01", "+1"): strtod would also take
     * those, and hex, inf, nan. */
    const char *num_end = json_number_end(s);
    if (!num_end) {
        return ST_SK_VAL_BAD;
    }
    char *end = NULL;
    const double v = strtod(s, &end);
    if (end != num_end) {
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

bool st_sk_parse_lamp_level(const char *value_json, int *level)
{
    double v;
    if (!level || st_sk_parse_value(value_json, &v) != ST_SK_VAL_NUMBER) {
        return false;
    }
    if (v < 0.0 || v > (double)ST_CODEC_LAMP_MAX || v != floor(v)) {
        return false;
    }
    *level = (int)v;
    return true;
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

/* Host tests replace the allocator to test running out of memory. */
#ifdef ST_SK_MALLOC
void *ST_SK_MALLOC(size_t n);
#else
#define ST_SK_MALLOC malloc
#endif

typedef enum { TOKEN_NUMBER, TOKEN_BAD, TOKEN_NO_MEM } token_t;

/* The token in [s, s + n) as a JSON number (strict characters only). */
static token_t token_number(const char *s, size_t n, double *out)
{
    char tmp[32];
    if (n == 0) {
        return TOKEN_BAD;
    }
    /* A longer token is still a valid number (trailing zeros): copy it to
     * the heap rather than refuse the whole position. */
    char *buf = n < sizeof tmp ? tmp : ST_SK_MALLOC(n + 1);
    if (!buf) {
        return TOKEN_NO_MEM;
    }
    memcpy(buf, s, n);
    buf[n] = '\0';
    const bool ok = st_sk_parse_value(buf, out) == ST_SK_VAL_NUMBER;
    if (buf != tmp) {
        free(buf);
    }
    return ok ? TOKEN_NUMBER : TOKEN_BAD;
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

/* Deepest nesting of objects and arrays accepted inside a value we walk (a
 * nextPoint object needs two). Bounds the recursion below. */
#define JSON_MAX_DEPTH 8

static const char *skip_ws(const char *p)
{
    while (is_ws(*p)) {
        p++;
    }
    return p;
}

/* p at the first character of a JSON value: the character just past it, or
 * NULL when it is not valid JSON (strings: no raw control character, valid
 * escapes; numbers: JSON's grammar; only true, false and null as literals;
 * objects and arrays checked member by member, at most JSON_MAX_DEPTH deep).
 * Nothing is decoded: the content of a skipped value is never used. */
static const char *json_value_end(const char *p, int depth)
{
    if (*p == '"') {
        for (p++; *p != '"'; p++) {
            if ((unsigned char)*p < 0x20) { /* also the end of the input */
                return NULL;
            }
            if (*p == '\\') {
                p++;
                if (*p == 'u') {
                    for (int i = 0; i < 4; i++) {
                        if (!isxdigit((unsigned char)*++p)) {
                            return NULL;
                        }
                    }
                } else if (!*p || !strchr("\"\\/bfnrt", *p)) {
                    return NULL;
                }
            }
        }
        return p + 1;
    }
    if (*p == '{' || *p == '[') {
        const char close = *p == '{' ? '}' : ']';
        if (depth >= JSON_MAX_DEPTH) {
            return NULL;
        }
        p = skip_ws(p + 1);
        if (*p == close) {
            return p + 1;
        }
        for (;;) {
            if (close == '}') { /* a member name, then ':' */
                if (*p != '"' || !(p = json_value_end(p, depth + 1))) {
                    return NULL;
                }
                p = skip_ws(p);
                if (*p != ':') {
                    return NULL;
                }
                p = skip_ws(p + 1);
            }
            if (!(p = json_value_end(p, depth + 1))) {
                return NULL;
            }
            p = skip_ws(p);
            if (*p == close) {
                return p + 1;
            }
            if (*p != ',') {
                return NULL;
            }
            p = skip_ws(p + 1);
        }
    }
    static const char *const lit[] = {"true", "false", "null"};
    for (size_t i = 0; i < sizeof lit / sizeof lit[0]; i++) {
        const size_t n = strlen(lit[i]);
        if (strncmp(p, lit[i], n) == 0) {
            return p + n;
        }
    }
    /* a number: -?(0|[1-9][0-9]*)(.[0-9]+)?([eE][+-]?[0-9]+)? */
    if (*p == '-') {
        p++;
    }
    if (*p == '0') {
        p++;
    } else if (isdigit((unsigned char)*p)) {
        while (isdigit((unsigned char)*p)) {
            p++;
        }
    } else {
        return NULL;
    }
    if (*p == '.') {
        if (!isdigit((unsigned char)*++p)) {
            return NULL;
        }
        while (isdigit((unsigned char)*p)) {
            p++;
        }
    }
    if (*p == 'e' || *p == 'E') {
        p++;
        if (*p == '+' || *p == '-') {
            p++;
        }
        if (!isdigit((unsigned char)*p)) {
            return NULL;
        }
        while (isdigit((unsigned char)*p)) {
            p++;
        }
    }
    return p;
}

/* *s at the first character of a value: moves it past the value and
 * remembers where the value began and ended. strict: false when the value
 * is not valid JSON (json_value_end, at most JSON_MAX_DEPTH deep), so an
 * object with a broken member we ignore is still refused. Not strict (as
 * navigation.position always was): strings, numbers, literals and nested
 * objects or arrays of any depth are stepped over without recursion, only
 * the brackets and string ends counted (the content is never used). */
static bool skip_json_value(const char **s, const char **begin, const char **end, bool strict)
{
    const char *p = *s;
    if (strict) {
        p = json_value_end(p, 1);
        if (!p) {
            return false;
        }
    } else {
        size_t depth = 0;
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
        if (depth != 0 || p == *s) {
            return false;
        }
    }
    *begin = *s;
    *end = p;
    *s = p;
    return true;
}

/* One member of an object: its decoded name (the first 15 bytes; kn is the
 * full length) and its value [vb, ve). Returns false to reject the object. */
typedef bool (*member_fn_t)(const char *key, size_t kn, const char *vb, const char *ve, void *ctx);

/* Walks the JSON object at s (with nothing but spaces after it) and calls fn
 * for every member. False when it is not an object or fn says so. strict:
 * see skip_json_value. */
static bool walk_object(const char *s, bool strict, member_fn_t fn, void *ctx)
{
    while (is_ws(*s)) {
        s++;
    }
    if (*s++ != '{') {
        return false;
    }
    while (is_ws(*s)) {
        s++;
    }
    if (*s == '}') { /* empty */
        s++;
    } else {
        for (;;) {
            while (is_ws(*s)) {
                s++;
            }
            if (*s++ != '"') {
                return false;
            }
            /* The member name, decoded (escapes included, so "latitude" is
             * latitude too). Only names up to 15 characters can matter; a longer
             * one is kept as "too long" and never matches. */
            char key[16];
            size_t kn = 0;
            while (*s && *s != '"') {
                unsigned c = (unsigned char)*s++;
                if (c < 0x20) {
                    return false; /* JSON: a control character must be escaped */
                }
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
            if (!skip_json_value(&s, &vb, &ve, strict) || !fn(key, kn, vb, ve, ctx)) {
                return false;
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
    }
    while (is_ws(*s)) {
        s++;
    }
    return *s == '\0';
}

typedef struct {
    double la, lo;
    bool have_la, have_lo;
    bool no_mem; /* a coordinate could not be read for lack of memory */
} pos_ctx_t;

static bool pos_member(const char *key, size_t kn, const char *vb, const char *ve, void *ctx)
{
    pos_ctx_t *p = (pos_ctx_t *)ctx;
    const bool is_lat = kn == 8 && memcmp(key, "latitude", 8) == 0;
    const bool is_lon = kn == 9 && memcmp(key, "longitude", 9) == 0;
    if (!is_lat && !is_lon) {
        return true;
    }
    double v;
    if (is_lat ? p->have_la : p->have_lo) {
        return false;
    }
    const token_t t = token_number(vb, (size_t)(ve - vb), &v);
    if (t != TOKEN_NUMBER) {
        p->no_mem = t == TOKEN_NO_MEM;
        return false;
    }
    if (is_lat) {
        p->la = v;
        p->have_la = true;
    } else {
        p->lo = v;
        p->have_lo = true;
    }
    return true;
}

/* st_sk_parse_position, and *no_mem: it failed for lack of memory (not
 * because the position is invalid). */
static bool parse_position(const char *s, double *lat, double *lon, bool *no_mem)
{
    pos_ctx_t p = {0};
    *no_mem = false;
    if (!s || !lat || !lon || !walk_object(s, false, pos_member, &p)) {
        *no_mem = p.no_mem;
        return false;
    }
    if (!p.have_la || !p.have_lo || !isfinite(p.la) || !isfinite(p.lo) || fabs(p.la) > 90.0 || fabs(p.lo) > 180.0) {
        return false;
    }
    *lat = p.la;
    *lon = p.lo;
    return true;
}

bool st_sk_parse_position(const char *s, double *lat, double *lon)
{
    bool no_mem;
    return parse_position(s, lat, lon, &no_mem);
}

/* ---- waypoint names ---- */

typedef struct {
    char *buf;
    size_t size, n;
    bool cut;      /* bytes were dropped at the start */
    uint32_t hash; /* FNV-1a of every byte put, also those dropped */
    size_t spaces; /* spaces put but not stored yet: trailing ones never are */
} text_out_t;

#define FNV_BASIS 2166136261u
#define FNV_PRIME 16777619u

static uint32_t fnv(uint32_t h, const void *p, size_t n)
{
    const unsigned char *b = (const unsigned char *)p;
    for (size_t i = 0; i < n; i++) {
        h = (h ^ b[i]) * FNV_PRIME;
    }
    return h;
}

/* Stores one byte, dropping the first one when full: the end is kept. */
static void text_store(text_out_t *o, unsigned char c)
{
    if (o->n + 1 >= o->size) {
        memmove(o->buf, o->buf + 1, o->n - 1);
        o->n--;
        o->cut = true;
    }
    o->buf[o->n++] = (char)c;
}

/* Appends one byte of the text. Every byte counts for the identity; a space
 * is stored only once something follows it, so trailing spaces never push
 * the name out of the bytes kept. */
static void text_put(text_out_t *o, unsigned char c)
{
    o->hash = (o->hash ^ c) * FNV_PRIME;
    if (c == ' ') {
        o->spaces++;
        return;
    }
    for (; o->spaces > 0; o->spaces--) {
        text_store(o, ' ');
    }
    text_store(o, c);
}

static void text_put_utf8(text_out_t *o, unsigned v)
{
    if (v < 0x80) {
        text_put(o, (unsigned char)v);
    } else if (v < 0x800) {
        text_put(o, (unsigned char)(0xC0 | (v >> 6)));
        text_put(o, (unsigned char)(0x80 | (v & 0x3F)));
    } else if (v < 0x10000) {
        text_put(o, (unsigned char)(0xE0 | (v >> 12)));
        text_put(o, (unsigned char)(0x80 | ((v >> 6) & 0x3F)));
        text_put(o, (unsigned char)(0x80 | (v & 0x3F)));
    } else {
        text_put(o, (unsigned char)(0xF0 | (v >> 18)));
        text_put(o, (unsigned char)(0x80 | ((v >> 12) & 0x3F)));
        text_put(o, (unsigned char)(0x80 | ((v >> 6) & 0x3F)));
        text_put(o, (unsigned char)(0x80 | (v & 0x3F)));
    }
}

/* Four hex digits at *s (at least 4 characters before e): moves past them. */
static bool hex4(const char **s, const char *e, unsigned *v)
{
    if (e - *s < 4) {
        return false;
    }
    *v = 0;
    for (int i = 0; i < 4; i++) {
        const char h = *(*s)++;
        if (!isxdigit((unsigned char)h)) {
            return false;
        }
        *v = *v * 16 + (unsigned)(isdigit((unsigned char)h) ? h - '0' : (tolower((unsigned char)h) - 'a' + 10));
    }
    return true;
}

/* [s, e) as a JSON string or a whole number >= 0 (spaces around allowed).
 * *id (may be NULL): the identity of the full text (see st_sk_parse_text_id). */
static bool parse_text_n(const char *s, const char *e, char *buf, size_t size, uint32_t *id)
{
    text_out_t o = {buf, size, 0, false, FNV_BASIS, 0};
    if (!buf || size < 2) {
        return false;
    }
    while (s < e && is_ws(*s)) {
        s++;
    }
    while (e > s && is_ws(e[-1])) {
        e--;
    }
    if (s >= e) {
        return false;
    }
    if (*s != '"') {
        for (const char *p = s; p < e; p++) {
            if (!isdigit((unsigned char)*p)) {
                return false;
            }
            text_put(&o, (unsigned char)*p);
        }
    } else {
        bool closed = false;
        for (s++; s < e;) {
            unsigned c = (unsigned char)*s++;
            if (c == '"') {
                closed = true;
                break;
            }
            if (c < 0x20) {
                return false;
            }
            if (c != '\\') {
                text_put(&o, (unsigned char)c);
                continue;
            }
            if (s >= e) {
                return false;
            }
            const char x = *s++;
            const char *f = strchr("\"\\/", x);
            if (x && f) {
                text_put(&o, (unsigned char)x);
            } else if (x && strchr("bfnrt", x)) {
                text_put(&o, ' '); /* white space in a name: 82 drops or replaces it */
            } else if (x == 'u') {
                unsigned v, lo;
                if (!hex4(&s, e, &v) || v == 0) {
                    return false;
                }
                if (v < 0x20) {
                    v = ' '; /* a control character: as \t and the like */
                } else if (v >= 0xD800 && v <= 0xDBFF) {
                    /* a high surrogate: with a low one after it, one character */
                    const char *p = s;
                    if (e - p >= 6 && p[0] == '\\' && p[1] == 'u' && (p += 2, hex4(&p, e, &lo)) && lo >= 0xDC00 &&
                        lo <= 0xDFFF) {
                        v = 0x10000 + ((v - 0xD800) << 10) + (lo - 0xDC00);
                        s = p;
                    } else {
                        v = 0xFFFD; /* unpaired: the replacement character */
                    }
                } else if (v >= 0xDC00 && v <= 0xDFFF) {
                    v = 0xFFFD; /* a low surrogate on its own */
                }
                text_put_utf8(&o, v);
            } else {
                return false;
            }
        }
        if (!closed || s != e) {
            return false;
        }
    }
    buf[o.n] = '\0';
    if (id) {
        *id = o.n == 0 ? 0 : (o.hash ? o.hash : 1);
    }
    if (o.cut) { /* never half a UTF-8 character at the start */
        size_t k = 0;
        while (k < o.n && ((unsigned char)buf[k] & 0xC0) == 0x80) {
            k++;
        }
        memmove(buf, buf + k, o.n - k + 1);
    }
    return true;
}

bool st_sk_parse_text_id(const char *value_json, char *buf, size_t size, uint32_t *id)
{
    if (id) {
        *id = 0;
    }
    if (buf && size > 0) {
        buf[0] = '\0';
    }
    if (!value_json || !buf || size < 2) {
        return false;
    }
    const bool ok = parse_text_n(value_json, value_json + strlen(value_json), buf, size, id);
    if (!ok) {
        buf[0] = '\0';
        if (id) {
            *id = 0;
        }
    }
    return ok;
}

bool st_sk_parse_text(const char *value_json, char *buf, size_t size)
{
    return st_sk_parse_text_id(value_json, buf, size, NULL);
}

typedef struct {
    char *buf;
    size_t size;
    bool seen;
    uint32_t name_id;
    uint32_t href_id; /* identity of the "href" member (a resource link), 0 = none */
    bool have_pos;
    double lat, lon;
} name_ctx_t;

static bool name_member(const char *key, size_t kn, const char *vb, const char *ve, void *ctx)
{
    name_ctx_t *c = (name_ctx_t *)ctx;
    if (kn == 8 && memcmp(key, "position", 8) == 0) {
        /* the destination's identity when it has no name */
        char tmp[128];
        const size_t n = (size_t)(ve - vb);
        /* A valid position can be longer than tmp (many digits): take it from
         * the heap then, so an unnamed point never loses its identity. */
        char *p = n < sizeof tmp ? tmp : ST_SK_MALLOC(n + 1);
        if (!p) {
            return false; /* no identity read: reject the update, never take it as unknown */
        }
        memcpy(p, vb, n);
        p[n] = '\0';
        bool no_mem;
        c->have_pos = parse_position(p, &c->lat, &c->lon, &no_mem);
        if (p != tmp) {
            free(p);
        }
        if (no_mem) {
            return false; /* the same: a coordinate could not be read */
        }
        /* -0 is the same place as 0: one identity for both */
        if (c->lat == 0.0) {
            c->lat = 0.0;
        }
        if (c->lon == 0.0) {
            c->lon = 0.0;
        }
        return true;
    }
    if (kn == 4 && memcmp(key, "href", 4) == 0) {
        /* a link to the waypoint resource: part of the identity when it is a
         * JSON string (anything else, a number or null included, is ignored) */
        char tmp[2];
        const char *s = vb;
        while (s < ve && is_ws(*s)) {
            s++;
        }
        if (s >= ve || *s != '"' || !parse_text_n(s, ve, tmp, sizeof tmp, &c->href_id)) {
            c->href_id = 0;
        }
        return true;
    }
    if (kn != 4 || memcmp(key, "name", 4) != 0) {
        return true;
    }
    if (c->seen) {
        return false;
    }
    c->seen = true;
    if ((size_t)(ve - vb) == 4 && memcmp(vb, "null", 4) == 0) {
        c->buf[0] = '\0';
        return true;
    }
    return parse_text_n(vb, ve, c->buf, c->size, &c->name_id);
}

bool st_sk_parse_point_id(const char *value_json, char *buf, size_t size, uint32_t *id)
{
    if (id) {
        *id = 0;
    }
    if (buf && size > 0) {
        buf[0] = '\0';
    }
    if (!value_json || !buf || size < 2) {
        return false;
    }
    name_ctx_t c = {buf, size, false, 0, 0, false, 0.0, 0.0};
    buf[0] = '\0';
    const bool ok = walk_object(value_json, true, name_member, &c);
    if (!ok) {
        buf[0] = '\0';
        return false;
    }
    if (id) {
        if (c.name_id && !c.href_id && !c.have_pos) {
            *id = c.name_id; /* only a name: as on a text path */
        } else if (c.name_id || c.href_id || c.have_pos) {
            /* Each part tagged, "P" first: never the identity of a bare name,
             * and the same name at another position (or another resource)
             * is another destination. */
            uint32_t h = fnv(FNV_BASIS, "P", 1);
            if (c.href_id) {
                h = fnv(fnv(h, "H", 1), &c.href_id, sizeof c.href_id);
            }
            if (c.name_id) {
                h = fnv(fnv(h, "N", 1), &c.name_id, sizeof c.name_id);
            }
            if (c.have_pos) {
                h = fnv(fnv(h, "L", 1), &c.lat, sizeof c.lat);
                h = fnv(h, &c.lon, sizeof c.lon);
            }
            *id = h ? h : 1;
        }
    }
    return true;
}

bool st_sk_parse_point_name(const char *value_json, char *buf, size_t size)
{
    return st_sk_parse_point_id(value_json, buf, size, NULL);
}

static bool is_wp_peer(const st_sk_sub_t *a, const st_sk_sub_t *b)
{
    return a != b && a->course == b->course && (b->role == ST_SK_ROLE_WP_NAME || b->role == ST_SK_ROLE_WP_POINT);
}

st_sk_wp_class_t st_sk_wp_classify(st_sk_wp_t *w, size_t i, uint32_t id, const char *timestamp, int64_t now_ms,
                                   uint32_t hold_ms)
{
    size_t n = 0;
    const st_sk_sub_t *subs = st_sk_subs(&n);
    if (!w || i >= n || subs[i].course == ST_SK_COURSE_NONE ||
        (subs[i].role != ST_SK_ROLE_WP_NAME && subs[i].role != ST_SK_ROLE_WP_POINT)) {
        return ST_SK_WP_CURRENT;
    }
    const size_t f = (size_t)(subs[i].course - 1);
    uint32_t *gen = &w->gen[f];
    /* Behind a newer transition that is still reported. */
    const bool lagging = w->id_gen[i] != *gen && now_ms - w->cur_ms[f] <= (int64_t)hold_ms;
    if (id == 0) {
        /* Not remembered. A null older than the family's last change (A, B,
         * then a delayed null of A's leg) must not clear B's name. */
        if (lagging || !st_sk_wp_course_fresh(w, (st_sk_course_t)subs[i].course, timestamp, now_ms, hold_ms)) {
            return ST_SK_WP_STALE;
        }
        return ST_SK_WP_CURRENT;
    }
    bool known = w->id[i] != 0; /* some destination of this family is known */
    bool caught_up = false;     /* a peer reported this id in the current transition */
    for (size_t j = 0; j < n; j++) {
        if (is_wp_peer(&subs[i], &subs[j]) && w->id[j] != 0) {
            known = true;
            caught_up = caught_up || (w->id[j] == id && w->id_gen[j] == *gen);
        }
    }
    st_sk_wp_class_t c;
    if (w->id[i] == id) { /* a repeat */
        if (w->id_gen[i] == *gen || caught_up) {
            c = ST_SK_WP_CURRENT;
        } else if (lagging) {
            return ST_SK_WP_STALE; /* the previous destination: nothing changes */
        } else {
            c = ST_SK_WP_NEW; /* the newer transition went silent: this one is left */
        }
    } else {
        c = known && !caught_up ? ST_SK_WP_NEW : ST_SK_WP_CURRENT;
    }
    /* A change to a destination older than the family's last change is a
     * delayed copy of an earlier one (A, B, then a late A): nothing changes. */
    if (c == ST_SK_WP_NEW && !st_sk_wp_course_fresh(w, (st_sk_course_t)subs[i].course, timestamp, now_ms, hold_ms)) {
        return ST_SK_WP_STALE;
    }
    if (c == ST_SK_WP_NEW) {
        (*gen)++; /* a new transition: older peer reports no longer count */
        int64_t ts;
        w->trans[f] = true;
        w->trans_ts[f] = st_sk_parse_time(timestamp, &ts) ? ts : ST_SK_NEVER;
        w->trans_ms[f] = now_ms;
        w->pre_seen[f] = w->num_seen[f]; /* the last number of the old leg */
        w->pre_ts[f] = w->num_ts[f];
    }
    w->id[i] = id;
    w->id_gen[i] = *gen;
    w->cur_ms[f] = now_ms;
    return c;
}

bool st_sk_wp_course_fresh(const st_sk_wp_t *w, st_sk_course_t f, const char *timestamp, int64_t now_ms,
                           uint32_t hold_ms)
{
    if (!w || f <= ST_SK_COURSE_NONE || (int)f > ST_SK_N_COURSE || !w->trans[f - 1] ||
        w->trans_ts[f - 1] == ST_SK_NEVER || now_ms - w->trans_ms[f - 1] > (int64_t)hold_ms) {
        return true;
    }
    int64_t ts;
    return !st_sk_parse_time(timestamp, &ts) || ts >= w->trans_ts[f - 1];
}

void st_sk_wp_number_used(st_sk_wp_t *w, st_sk_course_t f, const char *timestamp)
{
    int64_t ts;
    if (!w || f <= ST_SK_COURSE_NONE || (int)f > ST_SK_N_COURSE || !st_sk_parse_time(timestamp, &ts)) {
        return;
    }
    if (!w->num_seen[f - 1] || ts > w->num_ts[f - 1]) {
        w->num_seen[f - 1] = true;
        w->num_ts[f - 1] = ts;
    }
}

bool st_sk_wp_number_fresh(const st_sk_wp_t *w, st_sk_course_t f, const char *timestamp, int64_t now_ms,
                           uint32_t hold_ms)
{
    if (!st_sk_wp_course_fresh(w, f, timestamp, now_ms, hold_ms)) {
        return false;
    }
    if (!w || f <= ST_SK_COURSE_NONE || (int)f > ST_SK_N_COURSE || !w->trans[f - 1] || !w->pre_seen[f - 1]) {
        return true;
    }
    const int64_t since = now_ms - w->trans_ms[f - 1];
    if ((w->trans_ts[f - 1] != ST_SK_NEVER && since <= (int64_t)hold_ms) || since > ST_SK_WP_NAME_MAX_AGE_MS) {
        return true; /* judged by st_sk_wp_course_fresh, or the rule has ended */
    }
    int64_t ts;
    return !st_sk_parse_time(timestamp, &ts) || ts > w->pre_ts[f - 1];
}

void st_sk_wp_name_put(st_sk_wp_t *w, st_sk_course_t f, const char *text, int64_t now_ms)
{
    if (!w || f <= ST_SK_COURSE_NONE || (int)f > ST_SK_N_COURSE) {
        return;
    }
    char *name = w->name[f - 1];
    if (!text || !text[0]) {
        name[0] = '\0';
        return;
    }
    /* parsed names fit; a longer text keeps its end, as the text store does */
    size_t len = strlen(text);
    if (len > ST_SK_WP_NAME_MAX) {
        text += len - ST_SK_WP_NAME_MAX;
        len = ST_SK_WP_NAME_MAX;
        while (len > 0 && ((unsigned char)*text & 0xC0) == 0x80) {
            text++;
            len--;
        }
    }
    memcpy(name, text, len);
    name[len] = '\0';
    w->name_ms[f - 1] = now_ms;
}

const char *st_sk_wp_name_get(const st_sk_wp_t *w, st_sk_course_t f, int64_t now_ms, int64_t *rx_ms)
{
    if (!w || f <= ST_SK_COURSE_NONE || (int)f > ST_SK_N_COURSE || !w->name[f - 1][0]) {
        return NULL;
    }
    const int64_t age = now_ms - w->name_ms[f - 1];
    if (age < 0 || age > ST_SK_WP_NAME_MAX_AGE_MS) {
        return NULL;
    }
    if (rx_ms) {
        *rx_ms = w->name_ms[f - 1];
    }
    return w->name[f - 1];
}

bool st_sk_course_pick(st_sk_course_sel_t *c, st_sk_course_t f, bool has_data, int64_t now_ms, uint32_t hold_ms,
                       bool *switched)
{
    if (switched) {
        *switched = false;
    }
    if (!c || f <= ST_SK_COURSE_NONE || (int)f > ST_SK_N_COURSE) {
        return false;
    }
    if (!has_data) {
        /* a null clears its field in the family in use, never makes a family live */
        return c->active == (uint8_t)f;
    }
    c->seen[f - 1] = true;
    c->seen_ms[f - 1] = now_ms;
    for (int g = 0; g < (int)f - 1; g++) {
        if (c->seen[g] && now_ms - c->seen_ms[g] <= (int64_t)hold_ms) {
            return false; /* a preferred family is live */
        }
    }
    if (switched) {
        *switched = c->active != (uint8_t)f;
    }
    c->active = (uint8_t)f;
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

void st_sk_age_drop(st_sk_age_t *age, unsigned d)
{
    if (!age) {
        return;
    }
    for (size_t i = 0; i < N_SUBS; i++) {
        const int f = st_sk_sub_src_index(&k_subs[i]);
        if ((f == F_VARIATION && (d & ST_SK_SRC_DROP_VARIATION)) || (f == F_COURSE && (d & ST_SK_SRC_DROP_COURSE))) {
            memset(&age[st_sk_age_index(&k_subs[i])], 0, sizeof age[0]);
        }
    }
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

/* ---------------------------------------------------- destination name (A1) */

/* Length of s when it is printable ASCII and NUL-terminated within
 * ST_TEXT_MAX characters, else -1. */
static int text_len(const char *s)
{
    if (!s) {
        return -1;
    }
    for (int i = 0; i <= ST_TEXT_MAX; i++) {
        const unsigned char c = (unsigned char)s[i];
        if (c == '\0') {
            return i;
        }
        if (c < 0x20 || c > 0x7E) {
            return -1;
        }
    }
    return -1;
}

size_t st_sk_name_record(st_sk_name_t *s, int32_t record, const char *part, const char *key, int64_t now_ms,
                         char *buf, size_t size)
{
    if (!buf || size == 0) {
        return 0;
    }
    buf[0] = '\0';
    if (!s) {
        return 0;
    }
    const int plen = text_len(part), klen = text_len(key);
    const bool held = s->have_first;
    s->have_first = false;
    if (plen < 0 || klen < 0) {
        return 0;
    }
    switch (record) {
    case ST_DEST_SINGLE:
        return json_string(part, (size_t)plen, buf, size);
    case ST_DEST_FIRST:
        memcpy(s->first, part, (size_t)plen + 1);
        memcpy(s->key, key, (size_t)klen + 1);
        s->first_ms = now_ms;
        s->have_first = true;
        return 0;
    case ST_DEST_LAST: {
        if (!held || now_ms - s->first_ms > ST_SK_NAME_JOIN_MS || now_ms < s->first_ms ||
            strcmp(s->key, key) != 0) {
            return 0;
        }
        char name[2 * ST_TEXT_MAX + 1];
        const size_t flen = strlen(s->first);
        memcpy(name, s->first, flen);
        memcpy(name + flen, part, (size_t)plen + 1);
        return json_string(name, flen + (size_t)plen, buf, size);
    }
    default:
        return 0;
    }
}

/* ------------------------------------------------------------- arrival (A2) */

void st_sk_arrival_update(st_sk_arrival_t *a, bool circle, bool perp, const char *id, int64_t now_ms,
                          st_sk_note_t out[ST_SK_ARR_N])
{
    if (!out) {
        return;
    }
    for (int i = 0; i < ST_SK_ARR_N; i++) {
        out[i] = ST_SK_NOTE_NONE;
    }
    const int ilen = text_len(id);
    if (!a || ilen < 0) {
        return;
    }
    const bool set[ST_SK_ARR_N] = {circle, perp};
    const bool same_wp = a->seen && strcmp(a->id, id) == 0;
    for (int i = 0; i < ST_SK_ARR_N; i++) {
        if (set[i] && (!a->seen || !a->raised[i] || !same_wp)) {
            out[i] = ST_SK_NOTE_RAISE;
        } else if (!set[i] && (!a->seen || a->raised[i])) {
            out[i] = ST_SK_NOTE_CLEAR;
        }
        a->raised[i] = set[i];
    }
    memcpy(a->id, id, (size_t)ilen + 1);
    a->seen = true;
    a->last_ms = now_ms;
}

bool st_sk_arrival_expire(st_sk_arrival_t *a, int64_t now_ms, st_sk_note_t out[ST_SK_ARR_N])
{
    bool any = false;
    if (!out) {
        return false;
    }
    for (int i = 0; i < ST_SK_ARR_N; i++) {
        out[i] = ST_SK_NOTE_NONE;
    }
    if (!a || !a->seen || now_ms - a->last_ms <= ST_SK_ARRIVAL_HOLD_MS) {
        return false;
    }
    for (int i = 0; i < ST_SK_ARR_N; i++) {
        if (a->raised[i]) {
            out[i] = ST_SK_NOTE_CLEAR;
            a->raised[i] = false;
            any = true;
        }
    }
    a->seen = false;
    return any;
}

bool st_sk_arrival_restate(const st_sk_arrival_t *a, st_sk_note_t out[ST_SK_ARR_N])
{
    bool any = false;
    if (!out) {
        return false;
    }
    for (int i = 0; i < ST_SK_ARR_N; i++) {
        out[i] = (a && a->seen && a->raised[i]) ? ST_SK_NOTE_RAISE : ST_SK_NOTE_NONE;
        any = any || out[i] != ST_SK_NOTE_NONE;
    }
    return any;
}

bool st_sk_arrival_stop(st_sk_arrival_t *a, st_sk_note_t out[ST_SK_ARR_N])
{
    bool any = false;
    if (!out) {
        return false;
    }
    for (int i = 0; i < ST_SK_ARR_N; i++) {
        out[i] = ST_SK_NOTE_NONE;
    }
    if (!a) {
        return false;
    }
    for (int i = 0; i < ST_SK_ARR_N; i++) {
        if (a->seen && a->raised[i]) {
            out[i] = ST_SK_NOTE_CLEAR;
            any = true;
        }
        a->raised[i] = false;
    }
    a->seen = false;
    return any;
}

st_mode_t st_sk_default_mode(uint8_t cmd)
{
    return (cmd == 0xA2 || cmd == 0x9E) ? ST_MODE_OFF : ST_MODE_AUTO;
}

const char *st_sk_arrival_path(st_sk_arr_t which)
{
    switch (which) {
    case ST_SK_ARR_CIRCLE: return ST_SK_PATH_ARRIVAL_CIRCLE;
    case ST_SK_ARR_PERP: return ST_SK_PATH_PERPENDICULAR;
    default: return NULL;
    }
}

size_t st_sk_format_arrival(st_sk_arr_t which, st_sk_note_t note, const char *id, char *buf, size_t size)
{
    static const char *const what[ST_SK_ARR_N] = {"Arrival circle entered", "Perpendicular passed"};
    if (!buf || size == 0) {
        return 0;
    }
    buf[0] = '\0';
    const int ilen = text_len(id);
    if ((which != ST_SK_ARR_CIRCLE && which != ST_SK_ARR_PERP) || ilen < 0) {
        return 0;
    }
    size_t n = 0;
    bool ok;
    if (note == ST_SK_NOTE_RAISE) {
        ok = put_raw(buf, size, &n, "{\"state\":\"alert\",\"method\":[\"visual\",\"sound\"],\"message\":\"", 0) &&
             put_raw(buf, size, &n, what[which], 0) && (ilen == 0 || put_raw(buf, size, &n, ": ", 0)) &&
             put_escaped(buf, size, &n, id, (size_t)ilen, 0) && put_raw(buf, size, &n, "\"}", 0);
    } else if (note == ST_SK_NOTE_CLEAR) {
        ok = put_raw(buf, size, &n, "{\"state\":\"normal\",\"method\":[],\"message\":\"\"}", 0);
    } else {
        ok = false;
    }
    if (!ok) {
        buf[0] = '\0';
        return 0;
    }
    buf[n] = '\0';
    return n;
}

/* --------------------------------- alarms (00, 66, 83, 84) and MOB (6E, 36) */

static const struct {
    st_sk_alg_t group;
    const char *path;
    const char *message;
} k_alarm[ST_SK_AL_N] = {
    [ST_SK_AL_SHALLOW] = {ST_SK_ALG_DEPTH, "notifications.instrument.ShallowDepth", "Shallow water"},
    [ST_SK_AL_DEEP] = {ST_SK_ALG_DEPTH, "notifications.instrument.DeepDepth", "Deep water"},
    [ST_SK_AL_ANCHOR] = {ST_SK_ALG_DEPTH, "notifications.instrument.Anchor", "Anchor alarm (depth)"},
    [ST_SK_AL_AWA_LOW] = {ST_SK_ALG_WIND, "notifications.instrument.AWALow", "Apparent wind angle low"},
    [ST_SK_AL_AWA_HIGH] = {ST_SK_ALG_WIND, "notifications.instrument.AWAHigh", "Apparent wind angle high"},
    [ST_SK_AL_AWS_LOW] = {ST_SK_ALG_WIND, "notifications.instrument.AWSLow", "Apparent wind speed low"},
    [ST_SK_AL_AWS_HIGH] = {ST_SK_ALG_WIND, "notifications.instrument.AWSHigh", "Apparent wind speed high"},
    [ST_SK_AL_TWA_LOW] = {ST_SK_ALG_WIND, "notifications.instrument.TWALow", "True wind angle low"},
    [ST_SK_AL_TWA_HIGH] = {ST_SK_ALG_WIND, "notifications.instrument.TWAHigh", "True wind angle high"},
    [ST_SK_AL_TWS_LOW] = {ST_SK_ALG_WIND, "notifications.instrument.TWSLow", "True wind speed low"},
    [ST_SK_AL_TWS_HIGH] = {ST_SK_ALG_WIND, "notifications.instrument.TWSHigh", "True wind speed high"},
    [ST_SK_AL_OFF_COURSE] = {ST_SK_ALG_PILOT, "notifications.steering.autopilot.heading", "Off course"},
    [ST_SK_AL_WIND_SHIFT] = {ST_SK_ALG_PILOT, "notifications.steering.autopilot.wind", "Wind shift"},
    [ST_SK_AL_AUTO_RELEASE] = {ST_SK_ALG_COURSE, "notifications.autopilot.PilotAutoRelease",
                               "Course computer failure: auto release error"},
    [ST_SK_AL_DRIVE_STOPPED] = {ST_SK_ALG_COURSE, "notifications.autopilot.PilotDriveStopped",
                                "Course computer failure: drive stopped"},
    [ST_SK_AL_TURN_PORT] = {ST_SK_ALG_TRACK, "notifications.autopilot.PilotWayPointAdvancePort",
                            "Autopilot: press TRACK to confirm the turn to port"},
    [ST_SK_AL_TURN_STBD] = {ST_SK_ALG_TRACK, "notifications.autopilot.PilotWayPointAdvanceStbd",
                            "Autopilot: press TRACK to confirm the turn to starboard"},
    [ST_SK_AL_MOB] = {ST_SK_ALG_MOB, "notifications.mob", "Man overboard"},
};

/* Per group: how long it holds without its datagram (0 = forever). */
static const int64_t k_alarm_hold_ms[ST_SK_ALG_N] = {
    [ST_SK_ALG_DEPTH] = ST_SK_DEPTH_ALARM_HOLD_MS,
    [ST_SK_ALG_WIND] = ST_SK_WIND_ALARM_HOLD_MS,
    [ST_SK_ALG_PILOT] = ST_SK_PILOT_ALARM_HOLD_MS,
    [ST_SK_ALG_COURSE] = ST_SK_COURSE_ALARM_HOLD_MS,
    [ST_SK_ALG_TRACK] = ST_SK_TRACK_ALARM_HOLD_MS,
    [ST_SK_ALG_MOB] = 0,
};

/* A raised alarm i ends: a clear, but only for a raise of ours that was
 * accepted; one never accepted is dropped (nothing of ours to clear, and a
 * clear could end another source's alarm on the path). */
static st_sk_note_t clear_of(st_sk_alarms_t *a, int i)
{
    if (a->posted[i]) {
        return ST_SK_NOTE_CLEAR;
    }
    a->unsent[i] = false;
    return ST_SK_NOTE_NONE;
}

static void notes_none(st_sk_note_t out[ST_SK_AL_N])
{
    for (int i = 0; i < ST_SK_AL_N; i++) {
        out[i] = ST_SK_NOTE_NONE;
    }
}

/* Our man overboard ended (36, or 6E turned off): hold its clear, unless
 * another source wrote the path after us. now_ms ST_SK_NEVER: the hold
 * starts at the next st_sk_alarms_mob_step(). */
/* Who wrote notifications.mob last, as seen on the current connection:
 * UNKNOWN for an observation of an older one. */
static st_sk_mob_owner_t mob_owner_now(const st_sk_alarms_t *a)
{
    return a->mob_obs_gen == a->mob_conn_gen ? (st_sk_mob_owner_t)a->mob_owner : ST_SK_MOB_OWNER_UNKNOWN;
}

/* Our own last value there is a clear, as seen on the current connection. */
static bool mob_sk_clear_now(const st_sk_alarms_t *a)
{
    return a->mob_obs_gen == a->mob_conn_gen && a->mob_sk_clear;
}

/* Another source's active (or unreadable) man overboard is on the path, as
 * seen on the current connection: ours is not published over it. */
static bool mob_foreign_active(const st_sk_alarms_t *a)
{
    return mob_owner_now(a) == ST_SK_MOB_OWNER_OTHER && !mob_sk_clear_now(a);
}

/* What was seen (or written by us) on the current connection. */
static void mob_observe(st_sk_alarms_t *a, st_sk_mob_owner_t owner, bool sk_clear)
{
    a->mob_owner = (uint8_t)owner;
    a->mob_sk_clear = sk_clear;
    a->mob_obs_gen = a->mob_conn_gen;
}

static void mob_cancel(st_sk_alarms_t *a, int64_t now_ms)
{
    a->unsent[ST_SK_AL_MOB] = false;
    if (mob_owner_now(a) == ST_SK_MOB_OWNER_OTHER) {
        a->mob_clear = ST_SK_MOBC_NONE; /* not ours to clear */
        return;
    }
    a->mob_clear = ST_SK_MOBC_HOLD;
    a->mob_until = now_ms == ST_SK_NEVER ? ST_SK_NEVER : now_ms + ST_SK_MOB_HOLD_MS;
}

void st_sk_alarms_update(st_sk_alarms_t *a, st_sk_alg_t group, uint32_t set, int64_t now_ms,
                         st_sk_note_t out[ST_SK_AL_N])
{
    if (!out) {
        return;
    }
    notes_none(out);
    if (!a || (int)group < 0 || group >= ST_SK_ALG_N) {
        return;
    }
    for (int i = 0; i < ST_SK_AL_N; i++) {
        if (k_alarm[i].group != group) {
            continue;
        }
        const bool on = (set & ST_SK_ALARM_BIT(i)) != 0;
        if (on && !a->raised[i]) {
            out[i] = ST_SK_NOTE_RAISE;
            a->silenced[i] = false;
        } else if (!on && a->raised[i]) {
            /* MOB: never at once, held, see st_sk_alarms_mob_step() */
            out[i] = i == ST_SK_AL_MOB ? ST_SK_NOTE_NONE : clear_of(a, i);
            a->silenced[i] = false;
            if (i == ST_SK_AL_MOB) {
                mob_cancel(a, now_ms);
            }
        }
        if (i == ST_SK_AL_MOB && out[i] == ST_SK_NOTE_RAISE) {
            /* a new man overboard: the old clear no longer matters; ours once accepted */
            a->mob_clear = ST_SK_MOBC_NONE;
            mob_observe(a, ST_SK_MOB_OWNER_UNKNOWN, false);
        }
        a->raised[i] = on;
    }
    a->seen[group] = true;
    a->last_ms[group] = now_ms;
}

bool st_sk_alarms_expire(st_sk_alarms_t *a, int64_t now_ms, st_sk_note_t out[ST_SK_AL_N])
{
    bool any = false;
    if (!out) {
        return false;
    }
    notes_none(out);
    if (!a) {
        return false;
    }
    for (int g = 0; g < ST_SK_ALG_N; g++) {
        if (k_alarm_hold_ms[g] == 0 || !a->seen[g] || now_ms - a->last_ms[g] <= k_alarm_hold_ms[g]) {
            continue;
        }
        for (int i = 0; i < ST_SK_AL_N; i++) {
            if (k_alarm[i].group == (st_sk_alg_t)g && a->raised[i]) {
                out[i] = clear_of(a, i);
                a->raised[i] = false;
                a->silenced[i] = false;
                any = any || out[i] != ST_SK_NOTE_NONE;
            }
        }
        a->seen[g] = false;
    }
    return any;
}

bool st_sk_alarms_restate(st_sk_alarms_t *a, st_sk_note_t out[ST_SK_AL_N])
{
    bool any = false;
    if (!out) {
        return false;
    }
    for (int i = 0; i < ST_SK_AL_N; i++) {
        out[i] = (a && a->raised[i]) ? ST_SK_NOTE_RAISE : ST_SK_NOTE_NONE;
        if (out[i] == ST_SK_NOTE_RAISE && a->posted[i] && a->mob_conn_gen != 0 &&
            a->raise_gen[i] == a->mob_conn_gen) {
            out[i] = ST_SK_NOTE_NONE; /* already published on this connection */
        } else if (out[i] == ST_SK_NOTE_RAISE && i == ST_SK_AL_MOB && mob_foreign_active(a)) {
            out[i] = ST_SK_NOTE_NONE;
            a->unsent[i] = true; /* pending: st_sk_alarms_retry() sends it once that source clears */
        }
        any = any || out[i] != ST_SK_NOTE_NONE;
    }
    return any;
}

bool st_sk_alarms_stop(st_sk_alarms_t *a, st_sk_alg_t group, st_sk_note_t out[ST_SK_AL_N])
{
    bool any = false;
    if (!out) {
        return false;
    }
    notes_none(out);
    if (!a || (int)group < 0 || group >= ST_SK_ALG_N) {
        return false;
    }
    for (int i = 0; i < ST_SK_AL_N; i++) {
        if (k_alarm[i].group != group) {
            continue;
        }
        if (a->raised[i] && i == ST_SK_AL_MOB) {
            mob_cancel(a, ST_SK_NEVER); /* as for a 36: held; the hold starts at the next step */
        } else if (a->raised[i]) {
            out[i] = clear_of(a, i);
            any = any || out[i] != ST_SK_NOTE_NONE;
        }
        a->raised[i] = false;
        a->silenced[i] = false;
    }
    a->seen[group] = false;
    a->last_ms[group] = 0;
    return any;
}

typedef struct {
    bool seen;    /* a "state" member */
    bool cleared; /* its value */
} mob_ctx_t;

static bool mob_member(const char *key, size_t kn, const char *vb, const char *ve, void *ctx)
{
    mob_ctx_t *c = (mob_ctx_t *)ctx;
    if (kn != 5 || memcmp(key, "state", 5) != 0) {
        return true;
    }
    if (c->seen) {
        return false;
    }
    /* The value as it stands (the object was checked as strict JSON), compared
     * byte for byte: no trimming, no truncation. */
    const char *s = vb;
    const char *e = ve;
    while (s < e && is_ws(*s)) {
        s++;
    }
    while (e > s && is_ws(e[-1])) {
        e--;
    }
    if (s >= e || *s != '"') {
        return false; /* not a string */
    }
    const size_t n = (size_t)(e - s);
    c->seen = true;
    c->cleared = (n == 8 && memcmp(s, "\"normal\"", 8) == 0) || (n == 9 && memcmp(s, "\"nominal\"", 9) == 0);
    return true;
}

st_sk_mob_sk_t st_sk_parse_mob(const char *value_json)
{
    double dummy;
    if (!value_json) {
        return ST_SK_MOB_SK_BAD;
    }
    if (st_sk_parse_value(value_json, &dummy) == ST_SK_VAL_NULL) {
        return ST_SK_MOB_SK_CLEARED;
    }
    mob_ctx_t c = {0};
    if (!walk_object(value_json, true, mob_member, &c) || !c.seen) {
        return ST_SK_MOB_SK_BAD;
    }
    return c.cleared ? ST_SK_MOB_SK_CLEARED : ST_SK_MOB_SK_RAISED;
}

void st_sk_alarms_sent(st_sk_alarms_t *a, st_sk_alarm_t which, st_sk_note_t note, bool ok)
{
    if (!a || (int)which < 0 || which >= ST_SK_AL_N || note == ST_SK_NOTE_NONE) {
        return;
    }
    a->unsent[which] = !ok;
    if (ok) {
        a->posted[which] = note == ST_SK_NOTE_RAISE;
    }
    if (ok && note == ST_SK_NOTE_RAISE) {
        a->raise_gen[which] = a->mob_conn_gen;
    }
    if (ok && which == ST_SK_AL_MOB && note == ST_SK_NOTE_RAISE) {
        mob_observe(a, ST_SK_MOB_OWNER_OURS, false); /* we wrote the path last */
    }
}

bool st_sk_alarms_retry(st_sk_alarms_t *a, int64_t now_ms, st_sk_note_t out[ST_SK_AL_N])
{
    bool any = false;
    if (!out) {
        return false;
    }
    notes_none(out);
    if (!a) {
        return false;
    }
    for (int i = 0; i < ST_SK_AL_N; i++) {
        if (!a->unsent[i]) {
            continue;
        }
        if (i == ST_SK_AL_MOB && !a->raised[i]) {
            a->unsent[i] = false; /* its clear has its own state */
            continue;
        }
        if (i == ST_SK_AL_MOB && mob_foreign_active(a)) {
            continue; /* another source's man overboard is there: kept pending until it clears */
        }
        if (!a->raised[i] && !a->posted[i]) {
            a->unsent[i] = false; /* nothing of ours there to clear */
            continue;
        }
        out[i] = a->raised[i] ? ST_SK_NOTE_RAISE : ST_SK_NOTE_CLEAR;
        any = true;
    }
    if (!any) {
        a->retry_armed = false;
        return false;
    }
    if (!a->retry_armed) {
        a->retry_armed = true; /* the first retry a period after the rejection was found */
        a->retry_at = now_ms + ST_SK_ALARM_RETRY_MS;
    }
    if (now_ms < a->retry_at) {
        notes_none(out);
        return false;
    }
    a->retry_at = now_ms + ST_SK_ALARM_RETRY_MS;
    return true;
}

void st_sk_alarms_mob_connection(st_sk_alarms_t *a, uint32_t gen, int64_t now_ms)
{
    if (!a || gen == a->mob_conn_gen) {
        return;
    }
    /* A new connection: what was seen on an older one no longer counts
     * (mob_owner_now()); a value of this one, seen before this call, does. */
    a->mob_conn_gen = gen;
    if (a->mob_clear == ST_SK_MOBC_SEND) {
        a->mob_clear = ST_SK_MOBC_WAIT; /* the owner must be seen again first */
        a->mob_until = ST_SK_NEVER;
    }
    if (a->mob_clear == ST_SK_MOBC_WAIT) {
        a->mob_until = now_ms + ST_SK_MOB_PENDING_MS; /* the window starts again */
    }
    /* HOLD keeps its deadline; at its end the owner of this connection counts. */
}

bool st_sk_alarms_reconnected(st_sk_alarms_t *a)
{
    if (!a || a->restated_gen == a->mob_conn_gen) {
        return false;
    }
    a->restated_gen = a->mob_conn_gen;
    return true;
}

void st_sk_alarms_mob_seen(st_sk_alarms_t *a, bool own, st_sk_mob_sk_t v, uint32_t gen)
{
    if (!a) {
        return;
    }
    if (!own) {
        a->mob_owner = ST_SK_MOB_OWNER_OTHER; /* any value: the path is not ours */
        a->mob_sk_clear = v == ST_SK_MOB_SK_CLEARED; /* a clear does not stop our raise's retry */
        a->mob_obs_gen = gen;
        return;
    }
    if (v == ST_SK_MOB_SK_BAD) {
        return;
    }
    a->mob_owner = ST_SK_MOB_OWNER_OURS;
    a->mob_sk_clear = v == ST_SK_MOB_SK_CLEARED;
    a->mob_obs_gen = gen;
}

bool st_sk_alarms_mob_step(st_sk_alarms_t *a, int64_t now_ms, bool online)
{
    if (!a) {
        return false;
    }
    const st_sk_mob_owner_t owner = mob_owner_now(a);
    switch ((st_sk_mobc_t)a->mob_clear) {
    case ST_SK_MOBC_NONE:
        return false;
    case ST_SK_MOBC_HOLD:
        if (a->mob_until == ST_SK_NEVER) {
            a->mob_until = now_ms + ST_SK_MOB_HOLD_MS;
        }
        if (owner == ST_SK_MOB_OWNER_OTHER) {
            a->mob_clear = ST_SK_MOBC_NONE; /* another source wrote it: not ours to clear */
            return false;
        }
        if (now_ms < a->mob_until) {
            return false; /* the hold runs to its end, also across a reconnect */
        }
        a->mob_clear = ST_SK_MOBC_WAIT;
        a->mob_until = online ? now_ms + ST_SK_MOB_PENDING_MS : ST_SK_NEVER;
        return st_sk_alarms_mob_step(a, now_ms, online); /* decided now when the owner is known */
    case ST_SK_MOBC_WAIT:
        if (owner == ST_SK_MOB_OWNER_OTHER || (owner == ST_SK_MOB_OWNER_OURS && mob_sk_clear_now(a))) {
            a->mob_clear = ST_SK_MOBC_NONE; /* not ours, or already clear */
            return false;
        }
        if (!online) {
            a->mob_until = ST_SK_NEVER; /* waits for the reconnect however long */
            return false;
        }
        if (owner == ST_SK_MOB_OWNER_OURS) {
            a->mob_clear = ST_SK_MOBC_SEND;
            a->mob_until = now_ms + ST_SK_ALARM_RETRY_MS; /* the next try, if this one is rejected */
            return true;
        }
        if (a->mob_until == ST_SK_NEVER) {
            a->mob_until = now_ms + ST_SK_MOB_PENDING_MS;
        }
        if (now_ms > a->mob_until) {
            a->mob_clear = ST_SK_MOBC_NONE; /* no value came: nothing of ours to clear */
        }
        return false;
    case ST_SK_MOBC_SEND:
        if (owner != ST_SK_MOB_OWNER_OURS) {
            a->mob_clear = ST_SK_MOBC_WAIT; /* seen on an older connection, or another source wrote */
            a->mob_until = online ? now_ms + ST_SK_MOB_PENDING_MS : ST_SK_NEVER;
            return st_sk_alarms_mob_step(a, now_ms, online);
        }
        if (!online || now_ms < a->mob_until) {
            return false; /* a rejected clear: retried at most every ST_SK_ALARM_RETRY_MS */
        }
        a->mob_until = now_ms + ST_SK_ALARM_RETRY_MS;
        return true;
    }
    return false;
}

void st_sk_alarms_mob_sent(st_sk_alarms_t *a, bool ok)
{
    if (a && ok && a->mob_clear == ST_SK_MOBC_SEND) {
        a->mob_clear = ST_SK_MOBC_NONE;
        mob_observe(a, ST_SK_MOB_OWNER_OURS, true); /* our clear is the last write */
    }
}

int st_sk_alarm_group_of(uint8_t cmd)
{
    switch (cmd) {
    case 0x00: return ST_SK_ALG_DEPTH;
    case 0x66: return ST_SK_ALG_WIND;
    case 0x83: return ST_SK_ALG_COURSE;
    case 0x84: return ST_SK_ALG_PILOT;
    case 0x6E: return ST_SK_ALG_MOB;
    default: return -1;
    }
}

bool st_sk_alarms_ack(st_sk_alarms_t *a, int32_t code, st_sk_note_t out[ST_SK_AL_N])
{
    static const st_sk_alarm_t by_code[] = {
        [ST_ACK_SHALLOW] = ST_SK_AL_SHALLOW,   [ST_ACK_DEEP] = ST_SK_AL_DEEP,
        [ST_ACK_ANCHOR] = ST_SK_AL_ANCHOR,     [ST_ACK_TWS_HIGH] = ST_SK_AL_TWS_HIGH,
        [ST_ACK_TWS_LOW] = ST_SK_AL_TWS_LOW,   [ST_ACK_TWA_HIGH] = ST_SK_AL_TWA_HIGH,
        [ST_ACK_TWA_LOW] = ST_SK_AL_TWA_LOW,   [ST_ACK_AWS_HIGH] = ST_SK_AL_AWS_HIGH,
        [ST_ACK_AWS_LOW] = ST_SK_AL_AWS_LOW,   [ST_ACK_AWA_HIGH] = ST_SK_AL_AWA_HIGH,
        [ST_ACK_AWA_LOW] = ST_SK_AL_AWA_LOW,
    };
    if (!out) {
        return false;
    }
    notes_none(out);
    if (!a || code < ST_ACK_SHALLOW || code > ST_ACK_AWA_LOW) {
        return false;
    }
    const st_sk_alarm_t i = by_code[code];
    if (!a->raised[i] || a->silenced[i]) {
        return false;
    }
    a->silenced[i] = true;
    out[i] = ST_SK_NOTE_RAISE;
    return true;
}

uint32_t st_sk_depth_alarm_bits(uint32_t dec_flags)
{
    return ((dec_flags & ST_DF_SHALLOW_ALARM) ? ST_SK_ALARM_BIT(ST_SK_AL_SHALLOW) : 0u) |
           ((dec_flags & ST_DF_DEEP_ALARM) ? ST_SK_ALARM_BIT(ST_SK_AL_DEEP) : 0u) |
           ((dec_flags & ST_DF_ANCHOR_ALARM) ? ST_SK_ALARM_BIT(ST_SK_AL_ANCHOR) : 0u);
}

uint32_t st_sk_pilot_alarm_bits(uint32_t dec_flags)
{
    return ((dec_flags & ST_DF_OFF_COURSE) ? ST_SK_ALARM_BIT(ST_SK_AL_OFF_COURSE) : 0u) |
           ((dec_flags & ST_DF_WIND_SHIFT) ? ST_SK_ALARM_BIT(ST_SK_AL_WIND_SHIFT) : 0u);
}

uint32_t st_sk_wind_alarm_bits(int32_t code)
{
    static const struct {
        int32_t bit;
        st_sk_alarm_t alarm;
    } map[] = {
        {ST_WA_AWA_LOW, ST_SK_AL_AWA_LOW}, {ST_WA_AWA_HIGH, ST_SK_AL_AWA_HIGH}, {ST_WA_AWS_LOW, ST_SK_AL_AWS_LOW},
        {ST_WA_AWS_HIGH, ST_SK_AL_AWS_HIGH}, {ST_WA_TWA_LOW, ST_SK_AL_TWA_LOW}, {ST_WA_TWA_HIGH, ST_SK_AL_TWA_HIGH},
        {ST_WA_TWS_LOW, ST_SK_AL_TWS_LOW}, {ST_WA_TWS_HIGH, ST_SK_AL_TWS_HIGH},
    };
    uint32_t bits = 0;
    for (size_t i = 0; i < sizeof map / sizeof map[0]; i++) {
        if (code & map[i].bit) {
            bits |= ST_SK_ALARM_BIT(map[i].alarm);
        }
    }
    return bits;
}

uint32_t st_sk_course_alarm_bits(int32_t code)
{
    return ((code & ST_PF_AUTO_RELEASE) ? ST_SK_ALARM_BIT(ST_SK_AL_AUTO_RELEASE) : 0u) |
           ((code & ST_PF_DRIVE_STOPPED) ? ST_SK_ALARM_BIT(ST_SK_AL_DRIVE_STOPPED) : 0u);
}

uint32_t st_sk_track_alarm_bits(int32_t code)
{
    if (!(code & ST_PF_TURN_CONFIRM)) {
        return 0;
    }
    return ST_SK_ALARM_BIT((code & ST_PF_TURN_PORT) ? ST_SK_AL_TURN_PORT : ST_SK_AL_TURN_STBD);
}

const char *st_sk_alarm_path(st_sk_alarm_t which)
{
    return ((int)which >= 0 && which < ST_SK_AL_N) ? k_alarm[which].path : NULL;
}

size_t st_sk_format_alarm(st_sk_alarm_t which, st_sk_note_t note, bool silenced, char *buf, size_t size)
{
    if (!buf || size == 0) {
        return 0;
    }
    buf[0] = '\0';
    if ((int)which < 0 || which >= ST_SK_AL_N) {
        return 0;
    }
    size_t n = 0;
    bool ok;
    if (note == ST_SK_NOTE_RAISE) {
        const char *state = which == ST_SK_AL_MOB                                     ? "{\"state\":\"emergency\""
                            : (which == ST_SK_AL_TURN_PORT || which == ST_SK_AL_TURN_STBD) ? "{\"state\":\"alert\""
                                                                                           : "{\"state\":\"alarm\"";
        ok = put_raw(buf, size, &n, state, 0) &&
             put_raw(buf, size, &n, silenced ? ",\"method\":[\"visual\"]" : ",\"method\":[\"visual\",\"sound\"]", 0) &&
             put_raw(buf, size, &n, ",\"message\":\"", 0) && put_raw(buf, size, &n, k_alarm[which].message, 0) &&
             put_raw(buf, size, &n, "\"}", 0);
    } else if (note == ST_SK_NOTE_CLEAR) {
        ok = put_raw(buf, size, &n, "{\"state\":\"normal\",\"method\":[],\"message\":\"\"}", 0);
    } else {
        ok = false;
    }
    if (!ok) {
        buf[0] = '\0';
        return 0;
    }
    buf[n] = '\0';
    return n;
}

/* ------------------------------------------------ autopilot keys (86) */

#define AP_DEG_PER_RAD (180.0 / 3.14159265358979323846)

/* value_json is exactly one of words[] as a JSON string (no escapes), with
 * optional white space around it: the index, or -1. */
static int parse_word(const char *value_json, const char *const *words, size_t n)
{
    if (!value_json) {
        return -1;
    }
    const char *s = value_json;
    while (is_ws(*s)) {
        s++;
    }
    if (*s++ != '"') {
        return -1;
    }
    const char *e = strchr(s, '"');
    if (!e) {
        return -1;
    }
    const char *t = e + 1;
    while (is_ws(*t)) {
        t++;
    }
    if (*t != '\0') {
        return -1;
    }
    const size_t len = (size_t)(e - s);
    for (size_t i = 0; i < n; i++) {
        if (strlen(words[i]) == len && memcmp(words[i], s, len) == 0) {
            return (int)i;
        }
    }
    return -1; /* also a backslash: no word holds one */
}

bool st_sk_parse_ap_state_key(const char *value_json, int *key)
{
    static const char *const words[] = {"auto", "standby", "wind", "route"};
    static const int keys[] = {ST_AP_KEY_AUTO, ST_AP_KEY_STANDBY, ST_AP_KEY_WIND, ST_AP_KEY_TRACK};
    const int i = parse_word(value_json, words, sizeof words / sizeof words[0]);
    if (i < 0 || !key) {
        return false;
    }
    *key = keys[i];
    return true;
}

bool st_sk_parse_ap_tack_key(const char *value_json, int *key)
{
    static const char *const words[] = {"port", "starboard"};
    static const int keys[] = {ST_AP_KEY_TACK_PORT, ST_AP_KEY_TACK_STARBOARD};
    const int i = parse_word(value_json, words, sizeof words / sizeof words[0]);
    if (i < 0 || !key) {
        return false;
    }
    *key = keys[i];
    return true;
}

bool st_sk_parse_ap_adjust_key(const char *value_json, int *key)
{
    double v;
    if (!key || st_sk_parse_value(value_json, &v) != ST_SK_VAL_NUMBER) {
        return false;
    }
    if (v == -10.0) {
        *key = ST_AP_KEY_MINUS_10;
    } else if (v == -1.0) {
        *key = ST_AP_KEY_MINUS_1;
    } else if (v == 1.0) {
        *key = ST_AP_KEY_PLUS_1;
    } else if (v == 10.0) {
        *key = ST_AP_KEY_PLUS_10;
    } else {
        return false;
    }
    return true;
}

static int ap_key_delta_deg(int key)
{
    switch (key) {
    case ST_AP_KEY_MINUS_10: return -10;
    case ST_AP_KEY_MINUS_1: return -1;
    case ST_AP_KEY_PLUS_1: return 1;
    case ST_AP_KEY_PLUS_10: return 10;
    default: return 0;
    }
}

static int32_t ap_key_state(int key)
{
    switch (key) {
    case ST_AP_KEY_AUTO: return ST_AP_AUTO;
    case ST_AP_KEY_STANDBY: return ST_AP_STANDBY;
    case ST_AP_KEY_WIND: return ST_AP_WIND;
    case ST_AP_KEY_TRACK: return ST_AP_ROUTE;
    default: return -1;
    }
}

st_sk_ap_verdict_t st_sk_ap_check_start(st_sk_ap_check_t *c, int key, int64_t now_ms, const st_sk_ap_status_t *before)
{
    *c = (st_sk_ap_check_t){.v = ST_SK_AP_UNCHECKED, .key = key, .since_ms = now_ms, .want_state = -1,
                            .want_target_deg = NAN};
    const int32_t st = ap_key_state(key);
    const int d = ap_key_delta_deg(key);
    if (st >= 0) {
        c->want_state = st;
    } else if (d != 0 && before && before->have_state && before->state == ST_AP_AUTO && before->have_target &&
               isfinite(before->target_rad)) {
        double t = fmod(before->target_rad * AP_DEG_PER_RAD + (double)d, 360.0);
        c->want_target_deg = t < 0.0 ? t + 360.0 : t;
    } else {
        c->v = ST_SK_AP_IDLE;
        return ST_SK_AP_UNCHECKED;
    }
    c->v = ST_SK_AP_WAIT;
    return ST_SK_AP_WAIT;
}

static bool ap_status_matches(const st_sk_ap_check_t *c, const st_sk_ap_status_t *st)
{
    if (c->want_state >= 0) {
        return st->have_state && st->state == c->want_state;
    }
    if (!st->have_state || st->state != ST_AP_AUTO || !st->have_target || !isfinite(st->target_rad)) {
        return false;
    }
    double diff = fabs(fmod(st->target_rad * AP_DEG_PER_RAD - c->want_target_deg, 360.0));
    if (diff > 180.0) {
        diff = 360.0 - diff;
    }
    return diff <= ST_SK_AP_TARGET_TOL_DEG;
}

st_sk_ap_verdict_t st_sk_ap_check_tick(st_sk_ap_check_t *c, int64_t now_ms)
{
    if (c->v != ST_SK_AP_WAIT) {
        return c->v;
    }
    if (now_ms - c->since_ms < ST_SK_AP_CONFIRM_MS + ST_SK_AP_GRACE_MS) {
        return ST_SK_AP_WAIT;
    }
    c->v = ST_SK_AP_IDLE;
    return c->seen ? ST_SK_AP_NOT_TAKEN : ST_SK_AP_NO_STATUS;
}

st_sk_ap_verdict_t st_sk_ap_check_status(st_sk_ap_check_t *c, int64_t now_ms, const st_sk_ap_status_t *st)
{
    if (c->v != ST_SK_AP_WAIT) {
        return c->v;
    }
    /* In the window by its arrival: after the key (not one that waited in
     * the receive buffer during the send), before the deadline. */
    if (st && st->rx_ms > c->since_ms && st->rx_ms < c->since_ms + ST_SK_AP_CONFIRM_MS) {
        c->seen = true;
        if (ap_status_matches(c, st)) {
            c->v = ST_SK_AP_IDLE;
            c->confirmed = true;
            c->confirmed_ms = st->rx_ms;
            return ST_SK_AP_CONFIRMED;
        }
    }
    return st_sk_ap_check_tick(c, now_ms);
}

st_sk_ap_verdict_t st_sk_ap_check_abandon(st_sk_ap_check_t *c, int64_t at_ms)
{
    if (c->v != ST_SK_AP_WAIT || at_ms < c->since_ms) {
        return c->v;
    }
    c->v = ST_SK_AP_IDLE;
    return ST_SK_AP_UNCHECKED;
}

bool st_sk_ap_baseline_ok(const st_sk_ap_check_t *prev, const st_sk_ap_status_t *last, int64_t unsure_ms)
{
    if (unsure_ms != ST_SK_NEVER && (!last || last->rx_ms < unsure_ms + ST_SK_AP_CONFIRM_MS)) {
        return false;
    }
    if (prev->key == 0) {
        return true;
    }
    if (prev->confirmed && last && last->rx_ms >= prev->confirmed_ms) {
        return true; /* it shows the previous key's result */
    }
    return last && last->rx_ms >= prev->since_ms + ST_SK_AP_CONFIRM_MS;
}

void st_sk_ap_hist_push(st_sk_ap_hist_t *h, const st_sk_ap_status_t *st)
{
    if (h->n == ST_SK_AP_HIST) {
        memmove(&h->s[0], &h->s[1], sizeof h->s[0] * (ST_SK_AP_HIST - 1));
        h->n--;
    }
    h->s[h->n++] = *st;
}

const st_sk_ap_status_t *st_sk_ap_hist_base(const st_sk_ap_hist_t *h, int64_t sent_ms)
{
    for (int i = (int)h->n - 1; i >= 0; i--) {
        const st_sk_ap_status_t *st = &h->s[i];
        if (st->rx_ms <= sent_ms && (st->have_state || st->have_target)) {
            return st;
        }
    }
    return NULL;
}

static bool ap_verdict_final(st_sk_ap_verdict_t v)
{
    return v == ST_SK_AP_CONFIRMED || v == ST_SK_AP_NOT_TAKEN || v == ST_SK_AP_NO_STATUS;
}

st_sk_ap_verdict_t st_sk_ap_check_replay(st_sk_ap_check_t *c, const st_sk_ap_hist_t *h, int64_t upto_ms,
                                         int64_t *fed_ms)
{
    st_sk_ap_verdict_t out = ST_SK_AP_IDLE;
    for (uint8_t i = 0; i < h->n; i++) {
        const st_sk_ap_status_t *st = &h->s[i];
        if (*fed_ms != ST_SK_NEVER && st->rx_ms <= *fed_ms) {
            continue;
        }
        if (st->rx_ms > upto_ms) {
            break;
        }
        const st_sk_ap_verdict_t v = st_sk_ap_check_status(c, st->rx_ms, st);
        *fed_ms = st->rx_ms;
        if (!ap_verdict_final(out) && ap_verdict_final(v)) {
            out = v;
        }
    }
    return ap_verdict_final(out) ? out : c->v;
}

const char *st_sk_ap_verdict_name(st_sk_ap_verdict_t v)
{
    switch (v) {
    case ST_SK_AP_IDLE: return "idle";
    case ST_SK_AP_WAIT: return "waiting";
    case ST_SK_AP_CONFIRMED: return "confirmed";
    case ST_SK_AP_NOT_TAKEN: return "not_taken";
    case ST_SK_AP_NO_STATUS: return "no_status";
    case ST_SK_AP_UNCHECKED: return "unchecked";
    default: return "?";
    }
}
