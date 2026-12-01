/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * Signal K adapter, pure part: path table, own-source check, magnetic
 * fallback and value parsing. No ESP-IDF, no espOS: unit-tested on a PC.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "st_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Quantity <-> Signal K path. LAMP_LEVEL has no row (no Signal K path).
 * A quantity that only goes bus -> Signal K has no src: there is no Signal K
 * source to choose, so no config key. */
typedef struct {
    st_quantity_t q;
    const char *path;
    const char *src; /* short name: config key "src_<src>"; NULL = decode-only */
} st_sk_qpath_t;

const st_sk_qpath_t *st_sk_qpaths(size_t *count);
const char *st_sk_path_of(st_quantity_t q);     /* NULL when q has no path */
const char *st_sk_src_name_of(st_quantity_t q); /* "depth", "awa", ... or NULL */

/* Rows with a src, numbered 0..ST_SK_N_SRC-1 in table order: the index of
 * their source filter. -1 when q has none. */
#define ST_SK_N_SRC 11
int st_sk_src_index(st_quantity_t q);

/* Name of a ST_V_CODE value as Signal K spells it; NULL when unknown. */
const char *st_sk_code_name(st_quantity_t q, int32_t code);

/* A ST_V_TEXT or ST_V_CODE value as a JSON string, quotes included. Returns
 * its length, or 0 (buf is then "") for an unknown code, text that is
 * unterminated or not printable ASCII, a buffer that is too small, or any
 * other kind. ST_SK_JSON_TEXT_MAX always fits a ST_V_TEXT. */
#define ST_SK_JSON_TEXT_MAX (ST_TEXT_MAX * 2 + 3)
size_t st_sk_format_json(const st_value_t *v, char *buf, size_t size);

typedef enum {
    ST_SK_ROLE_DIRECT = 0, /* value goes to quantity q as is */
    ST_SK_ROLE_TRUE_HDG,   /* navigation.headingTrue: feeds HEADING_MAGNETIC */
    ST_SK_ROLE_TRUE_COG,   /* navigation.courseOverGroundTrue: feeds COG_MAGNETIC */
    ST_SK_ROLE_VARIATION,  /* navigation.magneticVariation */
} st_sk_role_t;

/* One Signal K subscription. q is the quantity the update feeds (for the
 * true paths the magnetic quantity they can stand in for; ST_Q_NONE for the
 * variation). */
typedef struct {
    const char *path;
    st_quantity_t q;
    st_sk_role_t role;
    uint16_t period_ms;
} st_sk_sub_t;

#define ST_SK_N_SUBS 14
const st_sk_sub_t *st_sk_subs(size_t *count);

/* Own-source rule: source == hostname or starts with hostname + ".".
 * A NULL source is foreign (false). */
bool st_sk_is_own_source(const char *source, const char *hostname);

/* x wrapped into [0, 2pi). */
double st_sk_wrap_2pi(double x);

/* The path to blank (JSON null) when a datagram reports a defective sensor:
 * cmd 0x00 depth, 0x23 water temperature; NULL for any other cmd. */
const char *st_sk_defective_path(uint8_t cmd);

typedef enum { ST_SK_VAL_NUMBER = 0, ST_SK_VAL_NULL, ST_SK_VAL_BAD } st_sk_val_t;

/* value_json -> number | null | bad (object, string, bool, trailing garbage,
 * NaN/Inf, empty). *out is set only for NUMBER. */
st_sk_val_t st_sk_parse_value(const char *value_json, double *out);

#define ST_SK_NEVER INT64_MIN
#define ST_SK_VARIATION_MAX_AGE_MS (10 * 60 * 1000)

/* Timestamp of a Signal K update (ISO 8601 date and time with Z or an offset)
 * as Unix ms. False for NULL or anything else. */
bool st_sk_parse_time(const char *iso, int64_t *ms);

/* Which updates of one subscribed path are old data in a new envelope.
 *
 * Arrival proves nothing: a plugin can keep publishing a value computed from
 * a reading of yesterday, with yesterday's timestamp. The device may not know
 * the time, so a timestamp is never compared with a clock here: what counts
 * is that a source's timestamp keeps advancing. The value plays no part, as
 * a recomputed one changes while its timestamp does not. */
#define ST_SK_AGE_SOURCES 4
typedef struct {
    struct {
        bool used;
        bool advanced;    /* its timestamp has advanced since it was new or jumped */
        bool jumped;      /* its timestamp jumped, and has not advanced steadily since */
        uint32_t src;     /* hash of the source label */
        int64_t ts_ms;    /* its newest timestamp, Unix ms */
        int64_t since_ms; /* local time ts_ms was first seen */
        int64_t jump_ms;  /* local time of its last jump */
    } e[ST_SK_AGE_SOURCES];
    int64_t evicted_ms; /* newest timestamp of any entry that was evicted */
    bool evicted;       /* evicted_ms is set */
} st_sk_age_t; /* zeroed = empty */

/* Is this update fresh?
 *  - No readable timestamp: yes.
 *  - A timestamp that has not moved for more than limit_ms: no, even if the
 *    source keeps sending it.
 *  - An advance is a rise by no more than the time since its timestamp was
 *    first seen plus limit_ms. A slightly older one (up to limit_ms) is out of
 *    order and changes nothing.
 *  - A bigger rise on a source that has not advanced or jumped yet (its first
 *    value may have come from a cache) is no jump: it is judged as a new
 *    source.
 *  - Any other change is a jump: back by more than limit_ms, or forward faster
 *    than time (a replay, or a clock that was set). The timestamp then counts
 *    as new, and the source is refused until an update advances it more than
 *    limit_ms after the jump (repeats of one timestamp do not).
 *  - A source without an advance yet (a new one, or after a jump): no if its
 *    timestamp is more than limit_ms older than *newest_ms, or not newer than
 *    that of an evicted entry. A clock that is merely behind passes once its
 *    timestamp advances.
 *  - A new source when ST_SK_AGE_SOURCES are in use: it takes the entry whose
 *    timestamp has stood still for longest, if past limit_ms, else no. One
 *    that would be refused as too old anyway takes no entry; so with every
 *    entry in use, a source whose clock is behind stays refused.
 * *newest_ms is the newest timestamp accepted on any path (ST_SK_NEVER at
 * first); a source with a clock in the future can so hold up another source
 * until its timestamp advances, never longer. */
bool st_sk_age_fresh(st_sk_age_t *a, int64_t *newest_ms, const char *source, const char *timestamp, int64_t now_ms,
                     uint32_t limit_ms);

/* Magnetic fallback decision. Times are ms on one clock; ST_SK_NEVER = no
 * value yet. The magnetic value is derived (true - variation, wrapped to
 * 0..2pi into *mag) only when the fallback is enabled, the direct magnetic
 * path has not delivered within stale_ms, and the variation is known and
 * younger than ST_SK_VARIATION_MAX_AGE_MS. */
bool st_sk_derive_mag(bool enabled, int64_t now_ms, double true_v, int64_t mag_ms, double variation,
                      int64_t variation_ms, uint32_t stale_ms, double *mag);

/* Substitution: show SOG as boat speed (datagram 20) and COG as heading
 * (datagram 89/9C), for displays without SOG/COG pages.
 *  OFF      : no substitution;
 *  FALLBACK : the substitute is used only while the native value (STW;
 *             heading direct or derived) has not arrived within stale_ms;
 *  REPLACE  : the substitute is always used and the native value is ignored. */
typedef enum { ST_SK_SUBST_OFF = 0, ST_SK_SUBST_FALLBACK, ST_SK_SUBST_REPLACE } st_sk_subst_t;

/* "off" | "fallback" | "replace" -> mode; false for anything else. */
bool st_sk_subst_from_name(const char *name, st_sk_subst_t *out);

/* Does a substitute update go to the target quantity? native_ms = last time
 * the native value was set (ST_SK_NEVER = never). */
bool st_sk_use_subst(st_sk_subst_t mode, int64_t now_ms, int64_t native_ms, uint32_t stale_ms);

#ifdef __cplusplus
}
#endif
