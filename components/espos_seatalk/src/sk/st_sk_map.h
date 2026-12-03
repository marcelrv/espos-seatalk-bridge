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

#define ST_SK_N_QPATHS 20
const st_sk_qpath_t *st_sk_qpaths(size_t *count);
const char *st_sk_path_of(st_quantity_t q);     /* NULL when q has no path */
const char *st_sk_src_name_of(st_quantity_t q); /* "depth", "awa", ... or NULL */

/* Every path the adapter publishes, for the per-path counters: the
 * st_sk_qpaths() rows in table order (0..ST_SK_N_QPATHS-1; the defective-
 * sensor paths are among them), then ST_SK_PATH_POSITION and
 * ST_SK_PATH_DATETIME. */
#define ST_SK_N_OUT (ST_SK_N_QPATHS + 2)
/* Index of path (compared as a string) in that list; -1 when it is not one. */
int st_sk_out_index(const char *path);
/* Path of out index i; NULL when i is out of range. */
const char *st_sk_out_path(size_t i);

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
    ST_SK_ROLE_VARIATION,  /* navigation.magneticVariation: feeds MAGNETIC_VARIATION (99) and the magnetic fallback */
    ST_SK_ROLE_POSITION,   /* navigation.position: feeds LATITUDE and LONGITUDE (50, 51) together */
    ST_SK_ROLE_DATETIME,   /* navigation.datetime: feeds TIME and DATE (54, 56) together, unix seconds */
} st_sk_role_t;

/* One Signal K subscription. q is the quantity the update feeds (for the
 * true paths the magnetic quantity they can stand in for; ST_Q_NONE for the
 * variation; for position and date and time the first quantity of the pair). */
typedef struct {
    const char *path;
    st_quantity_t q;
    st_sk_role_t role;
    uint16_t period_ms;
} st_sk_sub_t;

#define ST_SK_N_SUBS 16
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

/* navigation.position as {"latitude":52.1,"longitude":4.9} (further members,
 * such as altitude, are ignored) -> degrees. False unless both members are
 * numbers, finite, within +-90 / +-180, and each appears once. null is not
 * handled here: check st_sk_parse_value() for it first. */
bool st_sk_parse_position(const char *value_json, double *lat, double *lon);

/* navigation.datetime as a JSON string ("2026-12-02T17:05:15.888Z", the
 * fraction is optional) -> unix seconds, UTC, with the fraction. An offset
 * ("+01:00") is converted, not rejected. False for anything else, including
 * a year before 1970, an impossible date, a string longer than 40
 * characters or one with escapes. Not handled here: null (see above). */
bool st_sk_parse_datetime(const char *value_json, double *unix_s);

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

/* ---- position, date and time: halves from separate datagrams, paired here.
 * Times are ms on one clock. A zeroed state is empty. All of this is used
 * from one task only; no locking. ---- */
#define ST_SK_PATH_POSITION "navigation.position"
#define ST_SK_PATH_DATETIME "navigation.datetime"
#define ST_SK_PAIR_MS 2000          /* latitude and longitude at most this far apart */
#define ST_SK_RAW_HOLD_MS 5000      /* raw position (58) waits this long after a filtered one */
#define ST_SK_DATE_MAX_AGE_MS 60000 /* a date older than this is not combined with a time */
#define ST_SK_MIDNIGHT_BACK_S (12 * 3600) /* a time that goes back by more than this: midnight passed */
/* in the last hour of the day a held next date waits for midnight instead of taking over when the
 * current date goes stale */
#define ST_SK_MIDNIGHT_HOLD_S 3600

/* {"longitude":-123.1234567,"latitude":-45.1234567}, %.7f. Returns the
 * length, or 0 (buf is then "") for a value that is not finite or beyond
 * +-90 / +-180, or a buffer too small. ST_SK_JSON_POSITION_MAX always fits. */
#define ST_SK_JSON_POSITION_MAX 64
size_t st_sk_format_position(double lat, double lon, char *buf, size_t size);

/* "YYYY-MM-DDTHH:MM:SSZ" as a JSON string, quotes included (22 characters).
 * Returns the length, or 0 (buf is then "") for a field out of range (the day
 * is only checked as 1..31) or a buffer too small. */
#define ST_SK_JSON_DATETIME_MAX 24
size_t st_sk_format_datetime(unsigned year, unsigned month, unsigned day, unsigned hour, unsigned min, unsigned sec,
                             char *buf, size_t size);

typedef struct {
    bool have_lat, have_lon, have_pub;
    double lat, lon;
    int64_t lat_ms, lon_ms; /* local time each half arrived */
    int64_t pub_ms;         /* local time a filtered pair was last published */
} st_sk_pair_t;

/* A filtered latitude (is_lon false) or longitude arrived. True when the
 * other half is no more than ST_SK_PAIR_MS old: *lat and *lon are then the
 * pair to publish. It does not start the raw hold: the caller reports a
 * successful publish with st_sk_pair_published(). An old half is never
 * combined with a new one. */
bool st_sk_pair_filtered(st_sk_pair_t *p, bool is_lon, double deg, int64_t now_ms, double *lat, double *lon);

/* The filtered pair from st_sk_pair_filtered() was really published at now_ms. */
void st_sk_pair_published(st_sk_pair_t *p, int64_t now_ms);

/* May a raw position (58, a complete position itself) be published now? Not
 * while a filtered pair was published less than ST_SK_RAW_HOLD_MS ago: the raw
 * position is published only when no filtered pair was published in that time,
 * so while filtered positions keep arriving the raw one is not used. */
bool st_sk_pair_raw_due(const st_sk_pair_t *p, int64_t now_ms);

/* The date pairing. cur is the date to publish with; it is valid until midnight
 * passes without a new date. next is a later date seen before midnight, held until
 * midnight (the time goes back), or until cur stops arriving, but not in the last
 * ST_SK_MIDNIGHT_HOLD_S of the day. */
typedef struct {
    bool has_cur;   /* cur exists, for comparing dates */
    bool cur_valid; /* cur may be published */
    bool has_next;
    bool has_tod; /* a time was seen */
    unsigned year, month, day;
    unsigned next_year, next_month, next_day;
    int64_t cur_ms;   /* local time cur was last received */
    int64_t next_ms;  /* local time next was last received */
    int32_t last_tod; /* last time of day, seconds since midnight */
    /* a date not later than cur that may replace it once it has kept arriving */
    bool has_cand;
    unsigned cand_year, cand_month, cand_day;
    int64_t cand_first_ms; /* local time the candidate was first received */
    int64_t cand_last_ms;  /* local time the candidate was last received */
} st_sk_dt_t;

/* A date arrived (the decoder has checked it). Publishes nothing by itself.
 * - No date yet: it becomes cur.
 * - The same as cur: cur is refreshed.
 * - Later than cur: in the afternoon or evening half of the day (last time at or
 *   after 12:00) it is the next day sent early, and is held as next. In the
 *   morning half, or when cur is already over, it replaces cur at once.
 * - Not later than cur (a late frame of an old day): ignored. It replaces cur
 *   only when that same date has kept arriving for ST_SK_DATE_MAX_AGE_MS (no gap
 *   longer than that) while cur was not refreshed for as long. A single late
 *   frame never does. */
void st_sk_datetime_date(st_sk_dt_t *d, unsigned year, unsigned month, unsigned day, int64_t now_ms);

/* A time arrived. Returns the length of the JSON string written to buf (see
 * st_sk_format_datetime), or 0 when nothing is to be published: no date, cur
 * not refreshed for ST_SK_DATE_MAX_AGE_MS, or cur is over.
 * Midnight passed when the time goes back by more than ST_SK_MIDNIGHT_BACK_S:
 * a held next date that was received at most ST_SK_DATE_MAX_AGE_MS ago becomes
 * cur. Otherwise the held date is dropped and cur is over until a later date
 * arrives (cur's date stays as the lower bound). Before midnight, a held next
 * date also becomes cur when cur has not been refreshed for
 * ST_SK_DATE_MAX_AGE_MS, unless the time is in the last ST_SK_MIDNIGHT_HOLD_S
 * of the day: then a stale cur publishes nothing until midnight. */
size_t st_sk_datetime_time(st_sk_dt_t *d, unsigned hour, unsigned min, unsigned sec, int64_t now_ms, char *buf,
                           size_t size);

#ifdef __cplusplus
}
#endif
