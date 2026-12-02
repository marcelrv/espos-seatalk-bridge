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
 * the time, so a timestamp is never compared with a clock: what counts is
 * that it keeps pace with the device's own clock (a monotonic one). Per
 * source, off = timestamp - local time stays nearly constant while the source
 * is live; a frozen or recomputed old value loses 1 s per s. The value plays
 * no part. */
#define ST_SK_AGE_SOURCES 4
#define ST_SK_AGE_STABLE_MS 1000 /* how much off may wander while judged stable (at most half the limit) */
typedef struct {
    struct {
        bool used;
        bool has_max;     /* max_off is set; false: refused for now */
        bool proven;      /* its off was stable for the limit: the newest off no longer matters */
        uint32_t src;     /* hash of the source label */
        int64_t max_off;  /* best off accepted from it, ms */
        int64_t stab_off; /* off when the current run of stable off began */
        int64_t stab_ms;  /* local time that run began */
        int64_t seen_ms;  /* local time of its last update */
    } e[ST_SK_AGE_SOURCES];
} st_sk_age_t; /* zeroed = empty */

/* Is this update fresh? A value counts as fresh while its timestamp keeps
 * pace with the device's own clock.
 *  - No readable timestamp: yes, and nothing is remembered.
 *  - Its off is at most limit_ms below the best off accepted from the source
 *    (limit_ms itself still counts): yes. A frozen or recomputed old value
 *    stops after limit_ms.
 *  - A source is also compared with *newest_off (the best off accepted from
 *    any source on any path, ST_SK_NEVER at first) until its off has been
 *    stable for limit_ms (within the tolerance below): before that its off
 *    must be at most limit_ms below it. So an old value that comes first is
 *    accepted (for at most limit_ms) only until a newer timestamp shows up,
 *    and a live one that comes after it is accepted at once.
 *  - Otherwise no, until its off has stayed within ST_SK_AGE_STABLE_MS (or
 *    half the limit if less) of where it was for limit_ms or more: then it is accepted again, its off is
 *    its new best and it counts as kept pace. So a source that went back in
 *    time, or was refused because another source's clock is ahead, returns
 *    once its timestamps have kept pace for limit_ms. A frozen timestamp
 *    never gets there.
 *  - At most ST_SK_AGE_SOURCES sources per path: a new one takes the entry of
 *    the one not heard for longest, if that is more than limit_ms ago, else
 *    it is refused and nothing changes.
 * Limit: a replay of old data at real-time speed or faster looks like a live
 * source, or a clock set forward, and is accepted. */
bool st_sk_age_fresh(st_sk_age_t *a, int64_t *newest_off, const char *source, const char *timestamp, int64_t now_ms,
                     uint32_t limit_ms);

/* Magnetic fallback decision. Times are ms on one clock; ST_SK_NEVER = no
 * value yet. The magnetic value is derived (true - variation, wrapped to
 * 0..2pi into *mag) only when the fallback is enabled, the direct magnetic
 * path has not delivered within stale_ms, and the variation is known and
 * younger than ST_SK_VARIATION_MAX_AGE_MS. */
bool st_sk_derive_mag(bool enabled, int64_t now_ms, double true_v, int64_t mag_ms, double variation,
                      int64_t variation_ms, uint32_t stale_ms, double *mag);

/* Which variation the magnetic fallback uses. A Signal K value wins while it
 * is known and no older than ST_SK_VARIATION_MAX_AGE_MS (exactly that age is
 * still valid); otherwise the one from the bus (datagram 99), under the same
 * limit. A NaN or infinite value, or time ST_SK_NEVER, is unknown. True with
 * *v and *ms set to the chosen value and its time; false (outputs untouched)
 * when neither can be used. */
bool st_sk_pick_variation(int64_t now_ms, double sk_v, int64_t sk_ms, double bus_v, int64_t bus_ms, double *v,
                          int64_t *ms);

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
