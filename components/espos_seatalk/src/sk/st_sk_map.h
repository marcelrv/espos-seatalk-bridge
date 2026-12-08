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
#include "st_sched.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Quantity <-> Signal K path. LAMP_LEVEL has a bridge-specific path (the
 * specification has none): ST_SK_PATH_LAMP_LEVEL. */
typedef struct {
    st_quantity_t q;
    const char *path;
} st_sk_qpath_t;

#define ST_SK_N_QPATHS 21
const st_sk_qpath_t *st_sk_qpaths(size_t *count);
const char *st_sk_path_of(st_quantity_t q); /* NULL when q has no path */

/* Every path the adapter publishes, for the per-path counters: the
 * st_sk_qpaths() rows in table order (0..ST_SK_N_QPATHS-1; the defective-
 * sensor paths are among them), then ST_SK_PATH_POSITION,
 * ST_SK_PATH_DATETIME, ST_SK_PATH_DEST_NAME, ST_SK_PATH_ARRIVAL_CIRCLE,
 * ST_SK_PATH_PERPENDICULAR, ST_SK_PATH_WP_POSITION, then the ST_SK_AL_N (18)
 * alarm paths in st_sk_alarm_t order. */
#define ST_SK_N_OUT (ST_SK_N_QPATHS + 6 + 18)
/* Index of path (compared as a string) in that list; -1 when it is not one. */
int st_sk_out_index(const char *path);
/* Path of out index i; NULL when i is out of range. */
const char *st_sk_out_path(size_t i);

/* Signal K source filters, numbered 0..ST_SK_N_SRC-1: the index of the
 * filter's slot, its config key is "src_<name>". One filter can feed several
 * quantities (position: latitude and longitude; datetime: time and date;
 * course: the four numbers of 85 and the name of 82). The first eleven are
 * the original per-quantity filters, in their original order. */
#define ST_SK_N_SRC 15
const char *st_sk_src_name_at(int f);           /* "depth", ...; NULL outside 0..ST_SK_N_SRC-1 */
int st_sk_src_index(st_quantity_t q);           /* the filter that feeds q, -1 when none (decode-only) */
const char *st_sk_src_name_of(st_quantity_t q); /* st_sk_src_name_at(st_sk_src_index(q)) */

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
    ST_SK_ROLE_COURSE,     /* a number of the course to the next waypoint (85), from one course family */
    ST_SK_ROLE_WP_NAME,    /* ...nextPoint.ID / .name: a string (or whole number) feeds WAYPOINT_NAME (82) */
    ST_SK_ROLE_WP_POINT,   /* navigation.course.nextPoint: the "name" member of the object feeds WAYPOINT_NAME */
    ST_SK_ROLE_MOB,        /* notifications.mob: who wrote it last, so a 36 never clears another source's */
} st_sk_role_t;

/* Where the course to the next waypoint comes from. One family is used at a
 * time (st_sk_course_pick): never cross-track error of one with the distance
 * of another. Lower number = preferred. */
typedef enum {
    ST_SK_COURSE_NONE = 0,     /* not a course path */
    ST_SK_COURSE_RHUMBLINE,    /* navigation.courseRhumbline.* (NMEA 0183 RMB/APB/XTE, NMEA 2000) */
    ST_SK_COURSE_GREAT_CIRCLE, /* navigation.courseGreatCircle.* (NMEA 0183 BWC, NMEA 2000) */
    ST_SK_COURSE_CALC,         /* navigation.course.calcValues.* and .nextPoint (Signal K server v2 course API) */
} st_sk_course_t;
#define ST_SK_N_COURSE 3

/* One Signal K subscription. q is the quantity the update feeds (for the
 * true paths the magnetic quantity they can stand in for; ST_Q_NONE for the
 * variation; for position and date and time the first quantity of the pair).
 * course is the course family of a course path, else ST_SK_COURSE_NONE. */
typedef struct {
    const char *path;
    st_quantity_t q;
    st_sk_role_t role;
    uint16_t period_ms;
    uint8_t course; /* st_sk_course_t */
} st_sk_sub_t;

#define ST_SK_N_SUBS 33
const st_sk_sub_t *st_sk_subs(size_t *count);

/* The source filter an update of this subscription must pass, -1 = none.
 * The variation: "variation" (it feeds 99 and the magnetic fallback); every
 * course path of all three families, name included: "course" (a filtered
 * update does not count for the family choice); the true heading and COG:
 * the filter of the magnetic quantity they stand in for ("hdg", "cog");
 * otherwise the filter of q. */
int st_sk_sub_src_index(const st_sk_sub_t *sub);

/* What a change of filter f must drop at once: the values it fed that are
 * held far longer than stale_ms after their last update, so a source the new
 * filter now blocks could neither refresh nor clear them. The variation
 * (99 and the magnetic fallback hold it ST_SK_VARIATION_MAX_AGE_MS) and the
 * course (the family choice, the waypoint identities, and the name held
 * ST_SK_WP_NAME_MAX_AGE_MS for 82; with them the numbers of 85). The other
 * filters feed values held stale_ms only: NONE. Also NONE when the value did
 * not change (old and new compare equal; NULL is ""), so an unrelated config
 * change keeps them: Signal K sends the variation and the waypoint name only
 * when they change. */
typedef enum {
    ST_SK_SRC_DROP_NONE = 0,
    ST_SK_SRC_DROP_VARIATION = 1u << 0,
    ST_SK_SRC_DROP_COURSE = 1u << 1,
} st_sk_src_drop_t;
unsigned st_sk_src_drop_on_change(int f, const char *old_val, const char *new_val);

/* Age state (st_sk_age_t) per subscription, except that the paths of one
 * course family share one: they come from the same sources with the same
 * timestamps, and a state of their own each would cost some 3 KB of RAM.
 * The course rows come last in the table. Returns 0..ST_SK_N_AGE-1. */
#define ST_SK_N_COURSE_SUBS 16
#define ST_SK_N_AGE (ST_SK_N_SUBS - ST_SK_N_COURSE_SUBS + ST_SK_N_COURSE)
size_t st_sk_age_index(const st_sk_sub_t *sub);

/* Own-source rule: source == hostname or starts with hostname + ".".
 * A NULL source is foreign (false). */
bool st_sk_is_own_source(const char *source, const char *hostname);

/* x wrapped into [0, 2pi). */
double st_sk_wrap_2pi(double x);

/* The path to blank (JSON null) when a datagram reports a defective sensor:
 * cmd 0x00 depth, 0x23 water temperature; NULL for any other cmd. */
const char *st_sk_defective_path(uint8_t cmd);

typedef enum { ST_SK_VAL_NUMBER = 0, ST_SK_VAL_NULL, ST_SK_VAL_BAD } st_sk_val_t;

/* Instrument lamp level (30), 0 (off) to 3. Not in the Signal K
 * specification: a bridge-specific path. Published from a forwarded 30, and
 * the path of the PUT handler that sends 30 (config "lamp_put"). */
#define ST_SK_PATH_LAMP_LEVEL "environment.seatalk.lampLevel"

/* The value of a lamp level PUT -> 0..3. Only a JSON number that is a whole
 * number in 0..ST_CODEC_LAMP_MAX ("2", "2.0", "2e0") is taken; null, a
 * fraction, a string, a bool, anything out of range or trailing garbage is
 * refused (false, *level untouched). */
bool st_sk_parse_lamp_level(const char *value_json, int *level);

/* value_json -> number | null | bad (object, string, bool, trailing garbage,
 * NaN/Inf, empty). *out is set only for NUMBER. */
st_sk_val_t st_sk_parse_value(const char *value_json, double *out);

/* navigation.position as {"latitude":52.1,"longitude":4.9} (further members,
 * such as altitude, are ignored) -> degrees. False unless both members are
 * numbers, finite, within +-90 / +-180, and each appears once. Further
 * members are skipped without a depth limit (they are not checked as JSON
 * either). null is not handled here: check st_sk_parse_value() for it first. */
bool st_sk_parse_position(const char *value_json, double *lat, double *lon);

/* navigation.datetime as a JSON string ("2026-12-02T17:05:15.888Z", the
 * fraction is optional) -> unix seconds, UTC, with the fraction. An offset
 * ("+01:00") is converted, not rejected. False for anything else, including
 * a year before 1970, an impossible date, a string longer than 40
 * characters or one with escapes. Not handled here: null (see above). */
bool st_sk_parse_datetime(const char *value_json, double *unix_s);

/* A waypoint name: a JSON string (escapes decoded, \uXXXX to UTF-8; a
 * surrogate pair is one 4-byte character, an unpaired surrogate U+FFFD; a
 * control character, as \t, \n or \u0009, becomes a space, \u0000 is refused) or a
 * whole number >= 0 written as digits (an ID such as 12). Trailing spaces
 * are dropped first; a longer text then keeps its last size - 1 bytes, never
 * half a UTF-8 character at the start (82 sends the last four characters).
 * False for anything else, including a raw control character, a bad escape
 * or trailing garbage; buf is then "" (whenever size > 0).
 * Not handled here: null (check st_sk_parse_value() first). */
bool st_sk_parse_text(const char *value_json, char *buf, size_t size);

/* The same, and *id (may be NULL) = the waypoint's identity: a hash of the
 * FULL decoded text (not only the bytes kept, trailing spaces included),
 * never 0; 0 for an empty text (or only spaces) or a failure. Two names that
 * share their last bytes still differ. */
bool st_sk_parse_text_id(const char *value_json, char *buf, size_t size, uint32_t *id);

/* navigation.course.nextPoint ({"type":..,"position":{..},"name":"WP1",..})
 * -> the name, as st_sk_parse_text(). True with buf "" when the object has no
 * name or a null one; false (buf "" whenever size > 0) when it is not valid
 * JSON (also in members that are ignored), not an object, the name is not
 * text, or it appears twice. Nesting deeper than 8 objects or arrays is
 * refused. Not handled here: null. */
bool st_sk_parse_point_name(const char *value_json, char *buf, size_t size);

/* The same, and *id (may be NULL) = the destination's identity, from what
 * the object has of: "href" (a link to the waypoint resource, when a JSON
 * string), the name (its full text) and the position ("position":
 * {"latitude":..,"longitude":..}; -0 is 0). Only a name: the name's identity (st_sk_parse_text_id).
 * None of them: 0 (unknown). So the same name at another position, or two
 * unnamed destinations, differ; a repeat of one point does not. The display
 * name (buf) is the name alone. False also when the position cannot be read
 * for lack of memory (no identity is guessed). */
bool st_sk_parse_point_id(const char *value_json, char *buf, size_t size, uint32_t *id);

#define ST_SK_WP_NAME_MAX 16 /* bytes of a name kept (ST_SCHED_TEXT_MAX) */
/* How long a waypoint name is kept for 82 after it was received (the 82
 * slot's stale_ms): Signal K server v2 sends navigation.course.nextPoint only
 * when it changes. */
#define ST_SK_WP_NAME_MAX_AGE_MS (10 * 60 * 1000)

/* Waypoint state of the course families: the identity per name path (for
 * st_sk_wp_classify), the last name per family (st_sk_wp_name_put / _get) and
 * the last change of destination per family (st_sk_wp_course_fresh). Kept for
 * every family, also while another one is in use. Zeroed = empty. */
typedef struct {
    uint32_t id[ST_SK_N_SUBS];     /* last identity per name path (st_sk_subs() index), 0 = none */
    uint32_t id_gen[ST_SK_N_SUBS]; /* the family's transition when id[] was set */
    uint32_t gen[ST_SK_N_COURSE];  /* transition count per family */
    int64_t cur_ms[ST_SK_N_COURSE];   /* local time a path of the current transition last reported */
    bool trans[ST_SK_N_COURSE];       /* a change of destination was seen (trans_ts, trans_ms set) */
    int64_t trans_ts[ST_SK_N_COURSE]; /* its update's timestamp (Unix ms), ST_SK_NEVER = none readable */
    int64_t trans_ms[ST_SK_N_COURSE]; /* local time it arrived */
    char name[ST_SK_N_COURSE][ST_SK_WP_NAME_MAX + 1]; /* last name per family, "" = none */
    int64_t name_ms[ST_SK_N_COURSE];                  /* local time it was received */
    /* newest update timestamp (Unix ms) of a course number used, and its
     * value when the last change of destination came (st_sk_wp_number_fresh);
     * 0 in a zeroed state = none (as ST_SK_NEVER) */
    bool num_seen[ST_SK_N_COURSE];
    int64_t num_ts[ST_SK_N_COURSE];
    bool pre_seen[ST_SK_N_COURSE];
    int64_t pre_ts[ST_SK_N_COURSE];
} st_sk_wp_t;

typedef enum {
    ST_SK_WP_CURRENT = 0, /* the destination in use (or no identity): use the name */
    ST_SK_WP_NEW,         /* another destination: clear the numbers held, then use the name */
    ST_SK_WP_STALE,       /* a path lagging behind a newer change: ignore it (neither name store) */
} st_sk_wp_class_t;

/* A waypoint identity id arrived on name path i (st_sk_subs() index; from
 * st_sk_parse_text_id / _point_id), in an update with this timestamp (may be
 * NULL), at local time now_ms.
 *
 * NEW when it replaces a different destination: the course numbers still
 * held belong to the old waypoint and must be cleared, so 85 and 82 wait for
 * fresh ones (85 with the new numbers, then 82 with the new name); the
 * change is remembered for st_sk_wp_course_fresh. id 0 (no name, no
 * position) is CURRENT and not remembered: a cleared name does not forget
 * the waypoint. It is STALE (and the name is kept) when the path lags behind
 * a newer transition (below), or when its timestamp is older than the
 * family's last change (the test of st_sk_wp_course_fresh): a delayed null
 * of the previous leg. CURRENT for a path that is not a name path.
 *
 * A family can have several name paths (courseRhumbline nextPoint.ID and
 * .name; in principle a text path next to a nextPoint object), and they may
 * hash one waypoint differently (a name versus an unnamed point's position),
 * so one shared identity would flip-flop between paths that agree. Instead
 * each path keeps its own, and the family counts its transitions (gen: one
 * per NEW). An id that is not this path's last one is:
 *  - CURRENT when no destination of the family is known yet (the first);
 *  - CURRENT when another name path of the family reported the same id in
 *    the current transition (id_gen == gen): that path saw the change first
 *    and cleared, or both agree from the start. A peer's id from an earlier
 *    transition does not count: after X=A,Y=A, X->B (clear), X->A, Y's
 *    stale A must not hide that B's numbers are held, so X->A clears again;
 *  - NEW otherwise (a new transition starts; this path's id belongs to it).
 * A repeat of this path's last id is never NEW. It is:
 *  - CURRENT when the path is in the current transition, or a peer reported
 *    the same id in it (the path joins it: after A->B->A on X, Y's A is the
 *    current destination again);
 *  - STALE when a newer transition exists that the path has not joined and a
 *    path of that transition reported within hold_ms: after X=A,Y=A, X->B, a
 *    repeat of A on Y is the previous waypoint, and its name must not
 *    overwrite B's;
 *  - NEW when that transition's paths have been silent for longer than
 *    hold_ms: the lagging path is all that is left, and it names another
 *    destination than the one the numbers were cleared for.
 * A NEW whose timestamp is older than the family's last change (the test of
 * st_sk_wp_course_fresh: within hold_ms of it, both timestamps readable) is
 * STALE instead: a late copy of an earlier destination (A, B, then a delayed
 * A) changes nothing. A real return to A has a newer (or the same) one.
 * So: X=A,Y=B is new; a peer catching up to B gives no second clear; steady
 * paths never clear; paths that hash one waypoint differently cost at most
 * one cautious extra clear per transition (each one looks like the first to
 * report it), and the one that reported last is used while it keeps
 * reporting. */
st_sk_wp_class_t st_sk_wp_classify(st_sk_wp_t *w, size_t i, uint32_t id, const char *timestamp, int64_t now_ms,
                                   uint32_t hold_ms);

/* May a course number of family f (85) with this update timestamp (may be
 * NULL) be used? No when it is older than the update that carried the
 * family's last change of destination (st_sk_wp_classify NEW): it belongs to
 * the previous leg, and would let 85 (and so 82 with the new name) go out
 * before any number of the new one. A number with the same timestamp as the
 * change is of the new leg. Yes when either timestamp is missing or not
 * readable, and once hold_ms have passed since the change arrived (the two
 * may come from sources with different clocks; from then on the age check
 * judges old data). */
bool st_sk_wp_course_fresh(const st_sk_wp_t *w, st_sk_course_t f, const char *timestamp, int64_t now_ms,
                           uint32_t hold_ms);

/* A course number of family f with this update timestamp (may be NULL) was
 * accepted: the newest readable one is remembered, so a change of
 * destination (st_sk_wp_classify NEW) knows the last number of the old leg. */
void st_sk_wp_number_used(st_sk_wp_t *w, st_sk_course_t f, const char *timestamp);

/* The test for a course number (85): st_sk_wp_course_fresh, and where that
 * one does not judge (hold_ms after the change, or the change had no
 * readable timestamp) the number must be newer than every number of the
 * family used before the change: a late sample of the old leg never comes
 * with the new name, also after the hold (the sources may have different
 * clocks, so the number is compared with the old numbers, not with the
 * change). This rule ends ST_SK_WP_NAME_MAX_AGE_MS after the change (a
 * source whose clock went back). Yes when the timestamp is missing or not
 * readable. */
bool st_sk_wp_number_fresh(const st_sk_wp_t *w, st_sk_course_t f, const char *timestamp, int64_t now_ms,
                           uint32_t hold_ms);

/* The last name received for family f (any name path of it, used or not):
 * text NULL or "" clears it. A longer text keeps its last
 * ST_SK_WP_NAME_MAX bytes. */
void st_sk_wp_name_put(st_sk_wp_t *w, st_sk_course_t f, const char *text, int64_t now_ms);

/* Family f's name while it is no older than ST_SK_WP_NAME_MAX_AGE_MS
 * (exactly that age still counts), with *rx_ms (may be NULL) the local time
 * it was received (so a restored name keeps its own time); NULL
 * when there is none, it is older, or now_ms is before it. For restoring the
 * name when a family is used again: Signal K server v2 sends nextPoint only
 * when it changes. */
const char *st_sk_wp_name_get(const st_sk_wp_t *w, st_sk_course_t f, int64_t now_ms, int64_t *rx_ms);

/* Which course family is used (see st_sk_course_t). A zeroed state is empty.
 * An update with data (has_data) of family f is used unless a preferred
 * family had an update with data (used or not) within hold_ms; every such
 * update counts as seen. One without data (null, an empty name) is used only
 * when f is the family in use (it clears its field there); it never counts as
 * seen and never switches. *switched (may
 * be NULL) is true when f is used and is not the family used before: the
 * caller then clears what the previous family left (no mixing). */
typedef struct {
    bool seen[ST_SK_N_COURSE];
    int64_t seen_ms[ST_SK_N_COURSE];
    uint8_t active; /* st_sk_course_t, NONE = none yet */
} st_sk_course_sel_t;
bool st_sk_course_pick(st_sk_course_sel_t *c, st_sk_course_t f, bool has_data, int64_t now_ms, uint32_t hold_ms,
                       bool *switched);

#define ST_SK_NEVER INT64_MIN
#define ST_SK_VARIATION_MAX_AGE_MS (10 * 60 * 1000)

/* Does an update of this role go through the timestamp age check
 * (st_sk_age_fresh)? Not the waypoint name paths: the value a server sends
 * on (re)connect carries the time the course was set, which can be hours ago,
 * and would be refused until the course changes. They are held from when
 * they arrive instead (ST_SK_WP_NAME_MAX_AGE_MS); own source and course family
 * still apply. Every other role: yes. */
bool st_sk_age_checked(st_sk_role_t role);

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

/* A changed filter (st_sk_src_drop_t bits d, st_sk_src_drop_on_change())
 * empties the age states (age[ST_SK_N_AGE], by st_sk_age_index()) of every
 * subscription that filter feeds: the variation path for VARIATION, the
 * three course families for COURSE. Else sources of the old filter, now
 * blocked, keep their entries until they are past the limit (10 min for the
 * variation), and the newly selected source is refused while all
 * ST_SK_AGE_SOURCES entries are taken. The others are left as they are. */
void st_sk_age_drop(st_sk_age_t *age, unsigned d);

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
#define ST_SK_PATH_WP_POSITION "navigation.courseRhumbline.nextPoint.position" /* 9E, m_9e off by default */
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

/* ---- destination name (A1): one or two records, joined here. ---- */
#define ST_SK_PATH_DEST_NAME "navigation.courseRhumbline.nextPoint.name"
#define ST_SK_NAME_JOIN_MS 2000 /* the last record at most this long after the first */
/* the joined name as a JSON string: two records, each character escaped at most once */
#define ST_SK_JSON_NAME_MAX (2 * ST_TEXT_MAX * 2 + 3)

typedef struct {
    bool have_first;
    char first[ST_TEXT_MAX + 1]; /* the first record's part */
    char key[ST_TEXT_MAX + 1];   /* its last four characters of the name */
    int64_t first_ms;            /* local time it arrived */
} st_sk_name_t;

/* An A1 record arrived: record is a st_dest_record_t, part its characters,
 * key the last four characters of the name it gives. Returns the length of the
 * name as a JSON string in buf (quotes included, escaped), or 0 when there is
 * nothing to publish (buf is then ""):
 *  - SINGLE: part is the name. A held first record is dropped.
 *  - FIRST: held (replacing one held before); nothing yet.
 *  - LAST: joined with the held first record, but only when that arrived at
 *    most ST_SK_NAME_JOIN_MS ago and has the same key; either way the held
 *    record is dropped. So records of different waypoints are never combined.
 *  - anything else, or text that is not printable ASCII: nothing, and the held
 *    record is dropped. */
size_t st_sk_name_record(st_sk_name_t *s, int32_t record, const char *part, const char *key, int64_t now_ms,
                         char *buf, size_t size);

/* Mode of datagram cmd when its m_xx setting is missing or unreadable, the
 * default in config/seatalk.json: off for A2 (its notifications share the
 * paths of the Signal K course provider and can advance a route) and 9E (its
 * position is the course provider's nextPoint.position), auto for the rest. */
st_mode_t st_sk_default_mode(uint8_t cmd);

/* ---- arrival (A2) as Signal K notifications. ---- */
#define ST_SK_PATH_ARRIVAL_CIRCLE "notifications.navigation.course.arrivalCircleEntered"
#define ST_SK_PATH_PERPENDICULAR "notifications.navigation.course.perpendicularPassed"
#define ST_SK_ARRIVAL_HOLD_MS 10000 /* no A2 for longer than this: both are cleared */
#define ST_SK_JSON_ARRIVAL_MAX 128

typedef enum { ST_SK_ARR_CIRCLE = 0, ST_SK_ARR_PERP, ST_SK_ARR_N } st_sk_arr_t;
typedef enum { ST_SK_NOTE_NONE = 0, ST_SK_NOTE_RAISE, ST_SK_NOTE_CLEAR } st_sk_note_t;

typedef struct {
    bool seen;                     /* an A2 arrived, and the hold has not run out since */
    bool raised[ST_SK_ARR_N];      /* last published state */
    char id[ST_TEXT_MAX + 1];      /* waypoint of the last A2 */
    int64_t last_ms;               /* local time of the last A2 */
} st_sk_arrival_t;

/* An A2 arrived. out[i] says what to publish for each notification:
 *  - the first A2 (since start or since the hold ran out) publishes both, a
 *    raise for a set bit and a clear for a clear one, so a notification left
 *    raised from before a restart is cleared;
 *  - after that: a raise when a bit is set and was not, or is still set but
 *    for another waypoint; a clear when a raised bit is clear; else nothing.
 * An id that is not printable ASCII of at most ST_TEXT_MAX characters changes
 * nothing (all NONE). */
void st_sk_arrival_update(st_sk_arrival_t *a, bool circle, bool perp, const char *id, int64_t now_ms,
                          st_sk_note_t out[ST_SK_ARR_N]);

/* Called often (on every datagram): when no A2 arrived for more than
 * ST_SK_ARRIVAL_HOLD_MS, a clear for each raised notification, and the next A2
 * counts as the first. True when out holds anything to publish. */
bool st_sk_arrival_expire(st_sk_arrival_t *a, int64_t now_ms, st_sk_note_t out[ST_SK_ARR_N]);

/* A raise for each notification that is raised: to restate them after the
 * Signal K stream reconnects. True when out holds anything to publish. */
bool st_sk_arrival_restate(const st_sk_arrival_t *a, st_sk_note_t out[ST_SK_ARR_N]);

/* A2 was turned off: a clear for each raised notification, and the state is
 * emptied (so nothing is restated or expired later, and the next A2 after it
 * is turned on again counts as the first). True when out holds anything to
 * publish. */
bool st_sk_arrival_stop(st_sk_arrival_t *a, st_sk_note_t out[ST_SK_ARR_N]);

/* Path of a notification; NULL for an unknown one. */
const char *st_sk_arrival_path(st_sk_arr_t which);

/* The notification value:
 * raise {"state":"alert","method":["visual","sound"],"message":"Arrival circle entered: WP12"}
 * clear {"state":"normal","method":[],"message":""}
 * (": <id>" only when id is not empty; escaped). Returns the length, or 0 (buf
 * is then "") for NONE, an unknown notification, id not printable ASCII or
 * longer than ST_TEXT_MAX, or a buffer that is too small. */
size_t st_sk_format_arrival(st_sk_arr_t which, st_sk_note_t note, const char *id, char *buf, size_t size);

/* ---- alarms (00, 66, 83, 84) and man overboard (6E, 36) as notifications. ----
 * Paths (docs/architecture.md, alarm notifications): the instrument alarms as n2k-signalk names the
 * same Raymarine alarms from SeaTalkNG (PGN 65288, notifications.instrument.*),
 * the course computer failures and turn confirmations (83) the same way
 * (notifications.autopilot.*),
 * the 84 autopilot ones at signalk-server's normalised autopilot paths, man
 * overboard at the specification's well-known notifications.mob. */
typedef enum {
    ST_SK_AL_SHALLOW = 0, /* 00 Z&1 */
    ST_SK_AL_DEEP,        /* 00 Z&2 */
    ST_SK_AL_ANCHOR,      /* 00 Y&8 */
    ST_SK_AL_AWA_LOW,     /* 66 X&8 */
    ST_SK_AL_AWA_HIGH,    /* 66 X&4 */
    ST_SK_AL_AWS_LOW,     /* 66 X&2 */
    ST_SK_AL_AWS_HIGH,    /* 66 X&1 */
    ST_SK_AL_TWA_LOW,     /* 66 Y&8 */
    ST_SK_AL_TWA_HIGH,    /* 66 Y&4 */
    ST_SK_AL_TWS_LOW,     /* 66 Y&2 */
    ST_SK_AL_TWS_HIGH,    /* 66 Y&1 */
    ST_SK_AL_OFF_COURSE,  /* 84 M&4 */
    ST_SK_AL_WIND_SHIFT,  /* 84 M&8 */
    ST_SK_AL_AUTO_RELEASE,  /* 83 XX&1 */
    ST_SK_AL_DRIVE_STOPPED, /* 83 XX&8 */
    ST_SK_AL_TURN_PORT,     /* 83 XX&2 with XX&4: confirm the turn to port (track_confirm) */
    ST_SK_AL_TURN_STBD,     /* 83 XX&2 without XX&4: confirm the turn to starboard (track_confirm) */
    ST_SK_AL_MOB,         /* 6E raises, 36 clears */
    ST_SK_AL_N
} st_sk_alarm_t;

/* Alarms that one datagram type reports together. */
typedef enum {
    ST_SK_ALG_DEPTH = 0, /* 00: shallow, deep, anchor */
    ST_SK_ALG_WIND,      /* 66: the eight wind alarms */
    ST_SK_ALG_PILOT,     /* 84: off course, wind shift */
    ST_SK_ALG_COURSE,    /* 83: course computer failures */
    ST_SK_ALG_TRACK,     /* 83: turn confirmations, only with track_confirm on */
    ST_SK_ALG_MOB,       /* 6E / 36 */
    ST_SK_ALG_N
} st_sk_alg_t;

#define ST_SK_ALARM_BIT(a) (1u << (unsigned)(a))
#define ST_SK_DEPTH_ALARM_HOLD_MS 10000 /* no 00 for longer than this: its alarms are cleared */
#define ST_SK_WIND_ALARM_HOLD_MS 30000  /* no 66 for longer than this: its alarms are cleared */
#define ST_SK_PILOT_ALARM_HOLD_MS 10000 /* no 84 for longer than this: its alarms are cleared */
#define ST_SK_COURSE_ALARM_HOLD_MS 30000 /* no 83 for longer than this: its alarms are cleared */
#define ST_SK_TRACK_ALARM_HOLD_MS 5000   /* no 83 for longer than this: a turn confirmation is cleared */
#define ST_SK_JSON_ALARM_MAX 128
#define ST_SK_ALARM_RETRY_MS 1000 /* a rejected publish is retried at most this often */

/* Who wrote notifications.mob last, as far as the stream showed: unknown
 * after a raise of ours until it is accepted, and after a reconnect until the
 * first value of the new connection. */
typedef enum { ST_SK_MOB_OWNER_UNKNOWN = 0, ST_SK_MOB_OWNER_OURS, ST_SK_MOB_OWNER_OTHER } st_sk_mob_owner_t;

/* Our man overboard's clear (st_sk_alarms_mob_step()):
 *  NONE nothing to clear;
 *  HOLD a 36 (or 6E off) arrived: held ST_SK_MOB_HOLD_MS, so updates of
 *       notifications.mob in flight arrive first;
 *  WAIT after a reconnect (or a hold that ended with the owner unknown):
 *       until the first value of the connection, at most ST_SK_MOB_PENDING_MS
 *       once the stream is up;
 *  SEND publish it live, retried until accepted. */
typedef enum { ST_SK_MOBC_NONE = 0, ST_SK_MOBC_HOLD, ST_SK_MOBC_WAIT, ST_SK_MOBC_SEND } st_sk_mobc_t;

typedef struct {
    bool raised[ST_SK_AL_N];    /* last published state */
    bool silenced[ST_SK_AL_N];  /* raised and acknowledged at an instrument (68) */
    bool seen[ST_SK_ALG_N];     /* a datagram of the group arrived, and the hold has not run out since */
    int64_t last_ms[ST_SK_ALG_N]; /* local time of the group's last datagram */
    bool unsent[ST_SK_AL_N];    /* its last raise or clear was rejected: retried (st_sk_alarms_retry()) */
    bool posted[ST_SK_AL_N];    /* a raise of ours was accepted and no clear since: only then is it cleared */
    uint32_t raise_gen[ST_SK_AL_N]; /* the connection (mob_conn_gen) our last accepted raise went out on */
    bool retry_armed;           /* a rejected publish is waiting for retry_at */
    int64_t retry_at;           /* local ms of the next retry (st_sk_alarms_retry()) */
    uint32_t restated_gen;      /* the connection the raised notifications were restated on */
    uint8_t mob_owner;          /* st_sk_mob_owner_t: who wrote notifications.mob last, as far as seen */
    bool mob_sk_clear;          /* the last value seen there (ours or another source's) is a clear */
    uint32_t mob_obs_gen;       /* the connection mob_owner / mob_sk_clear were seen on */
    uint32_t mob_conn_gen;      /* the current connection (st_sk_alarms_mob_connection()) */
    uint8_t mob_clear;          /* st_sk_mobc_t: our man overboard's clear */
    int64_t mob_until;          /* end of HOLD or WAIT (local ms); ST_SK_NEVER: not started */
} st_sk_alarms_t; /* zeroed = nothing raised */

/* The group's datagram arrived; set holds ST_SK_ALARM_BIT() of its alarms
 * that are on (bits of other groups are ignored). out[i] says what to publish:
 *  - a raise when an alarm is on and was not (it sounds again: not silenced);
 *  - a clear when a raised alarm is off, only when our raise of it was
 *    accepted (posted): the bridge never clears a notification it did not
 *    raise in this run, so it does not end another source's alarm on the same
 *    path (an autopilot provider on the 84 paths) nor one left from before a
 *    restart. A raise that was never accepted is dropped silently (no retry);
 *  - MOB: the clear of a 36 is never in out: it is held
 *    (st_sk_alarms_mob_step()), or dropped at once when another source wrote
 *    notifications.mob last; a MOB raise ends a held clear;
 *  - else nothing (the datagrams repeat). */
void st_sk_alarms_update(st_sk_alarms_t *a, st_sk_alg_t group, uint32_t set, int64_t now_ms,
                         st_sk_note_t out[ST_SK_AL_N]);

/* Called often (on every datagram): for each group with a hold (all but MOB,
 * which never times out) whose datagram did not arrive for longer than its
 * hold, a clear for each raised alarm (only when posted, as above). True when
 * out holds anything to publish. */
bool st_sk_alarms_expire(st_sk_alarms_t *a, int64_t now_ms, st_sk_note_t out[ST_SK_AL_N]);

/* A raise for each raised alarm (silenced ones stay silenced): to restate them
 * after the Signal K stream reconnects. Not one whose raise was already
 * accepted on the current connection (the datagram that noticed the
 * reconnect raised it: published once). Not our man overboard while the new
 * connection already showed another source's active one on the path: it is
 * kept pending instead (as a rejected raise, st_sk_alarms_retry()). True when
 * out holds anything. */
bool st_sk_alarms_restate(st_sk_alarms_t *a, st_sk_note_t out[ST_SK_AL_N]);

/* The datagram of group was turned off (its m_xx mode is off or to_bus): a
 * clear for each raised alarm of the group (only when posted, as above), and
 * the group's state is emptied (not silenced, not seen), so nothing of it is
 * restated or expired later. Other
 * groups are untouched. MOB: its clear is held as for a 36 (the hold starts
 * at the next st_sk_alarms_mob_step()), never in out. True when out holds
 * anything to publish. */
bool st_sk_alarms_stop(st_sk_alarms_t *a, st_sk_alg_t group, st_sk_note_t out[ST_SK_AL_N]);

/* The group whose alarms datagram cmd raises (its mode gates the group): 00
 * DEPTH, 66 WIND, 83 COURSE, 84 PILOT, 6E MOB. 83 also raises TRACK, gated by
 * its mode and track_confirm together. -1 for any other, also 68 (it only
 * silences a raised alarm) and 36 (it only clears man overboard). */
int st_sk_alarm_group_of(uint8_t cmd);

/* What an update of notifications.mob holds (st_sk_parse_mob()). */
typedef enum { ST_SK_MOB_SK_BAD = 0, ST_SK_MOB_SK_RAISED, ST_SK_MOB_SK_CLEARED } st_sk_mob_sk_t;

/* The value of a notifications.mob update. CLEARED: null or an object whose
 * "state" is exactly "normal" or "nominal" (compared as written: not trimmed,
 * not cut). RAISED: an object with any other "state" string. BAD: anything
 * else. */
st_sk_mob_sk_t st_sk_parse_mob(const char *value_json);

#define ST_SK_MOB_HOLD_MS 2000      /* a man overboard clear is held this long after the 36 */
#define ST_SK_MOB_PENDING_MS 10000  /* at most this long for the first value after a reconnect */

/* The publish of a raise or clear of which (from any of the calls above) was
 * accepted (ok) or rejected by espos_sk (or not tried: a raise while the
 * stream is down). Rejected: retried by st_sk_alarms_retry() until accepted
 * or the alarm changes state again. A raise accepted: posted (its clear will
 * be published); a clear accepted: no longer posted. Our man overboard raise,
 * accepted: the path is ours (we wrote it last). */
void st_sk_alarms_sent(st_sk_alarms_t *a, st_sk_alarm_t which, st_sk_note_t note, bool ok);

/* For each alarm whose last publish was rejected: its current state again
 * (raise or clear). Not the man overboard clear (st_sk_alarms_mob_step() has
 * it), nor its raise while another source's active man overboard is on the
 * path: it stays pending and is retried once that source's clear is seen (or
 * the owner is unknown after a reconnect), since the bus is the source of
 * truth; it is dropped only when our man overboard ends (36, m_6e off).
 * Called by the housekeeping, which runs on every datagram: retried at most
 * every ST_SK_ALARM_RETRY_MS, the first ST_SK_ALARM_RETRY_MS after a call
 * that finds one. True when out holds anything. */
bool st_sk_alarms_retry(st_sk_alarms_t *a, int64_t now_ms, st_sk_note_t out[ST_SK_AL_N]);

/* The current Signal K connection, gen counting the connections (espOS's
 * reconnect counter), from the housekeeping, polled in every build. On a new
 * one, ownership seen on an older connection no longer counts (it is UNKNOWN
 * until a value of this connection, which may have arrived before this call
 * and then counts at once); a clear about to be sent waits for it again
 * (WAIT, at most ST_SK_MOB_PENDING_MS once the stream is up); a HOLD keeps its
 * deadline. When no value comes the path holds nothing of ours to clear
 * (never set, or the server lost it), or the server does not send our updates
 * back: the clear is dropped, so it never acts on a much later, unrelated
 * update. */
void st_sk_alarms_mob_connection(st_sk_alarms_t *a, uint32_t gen, int64_t now_ms);

/* True once per connection st_sk_alarms_mob_connection() was told about
 * (also the first): restate the raised notifications on it (their raises are
 * live, so one made while the stream was down is lost). Polled, so it works
 * in every build. */
bool st_sk_alarms_reconnected(st_sk_alarms_t *a);

/* An update of notifications.mob arrived on the Signal K stream (own: from
 * the bridge's own $source, st_sk_is_own_source(); v: its value; gen: the
 * connection it came on), in the order the stream delivers: another source
 * (any value) makes the path theirs, ours (readable) makes it ours; either
 * records whether the value is a clear (another source's unreadable value
 * counts as raised). Only the latest
 * observation is kept, and it counts only for its connection. It never ends
 * or changes our man overboard: the bus is the source of truth. */
void st_sk_alarms_mob_seen(st_sk_alarms_t *a, bool own, st_sk_mob_sk_t v, uint32_t gen);

/* The man overboard clear, called by the housekeeping (every second and on
 * every datagram) after st_sk_alarms_mob_connection(); online: the stream is
 * up. True: publish the clear now, live, and report it with
 * st_sk_alarms_mob_sent(). Using what was seen on the current connection:
 *  - HOLD: dropped as soon as another source wrote the path; else held to its
 *    deadline (kept across a reconnect), then as WAIT;
 *  - WAIT: dropped when another source wrote it or our clear is there; sent
 *    when our raise is (stream up); else waits (offline however long, online
 *    at most ST_SK_MOB_PENDING_MS);
 *  - SEND: sent while the path is ours and the stream is up, at once and then
 *    (rejected) at most every ST_SK_ALARM_RETRY_MS; once the owner is not
 *    known on this connection, back to WAIT.
 * Never through the offline buffer: what other sources write while the
 * stream is down is not seen. */
bool st_sk_alarms_mob_step(st_sk_alarms_t *a, int64_t now_ms, bool online);

/* The clear st_sk_alarms_mob_step() asked for was accepted (done) or not
 * (asked for again at the next step). */
void st_sk_alarms_mob_sent(st_sk_alarms_t *a, bool ok);

/* An alarm was acknowledged at an instrument (68, code st_alarm_ack_t). The
 * condition is not over, so it stays raised: when it is raised and not yet
 * silenced it is silenced, and out gets a raise for it (republished without
 * "sound" in its method). Else nothing. True when out holds anything. */
bool st_sk_alarms_ack(st_sk_alarms_t *a, int32_t code, st_sk_note_t out[ST_SK_AL_N]);

/* The alarms that are on, as ST_SK_ALARM_BIT()s: from the flags of a 00
 * (depth group) or an 84 (pilot group), from the code of a 66, and from the
 * code of an 83 (ST_PF_*; other bits are not alarms). */
uint32_t st_sk_depth_alarm_bits(uint32_t dec_flags);
uint32_t st_sk_pilot_alarm_bits(uint32_t dec_flags);
uint32_t st_sk_wind_alarm_bits(int32_t code);
uint32_t st_sk_course_alarm_bits(int32_t code);
/* The turn confirmation of an 83 (ST_PF_TURN_CONFIRM, its side from
 * ST_PF_TURN_PORT), as ST_SK_ALARM_BIT()s of the TRACK group. */
uint32_t st_sk_track_alarm_bits(int32_t code);

/* Path of an alarm; NULL for an unknown one. */
const char *st_sk_alarm_path(st_sk_alarm_t which);

/* The notification value:
 * raise {"state":"alarm","method":["visual","sound"],"message":"Shallow water"}
 *       (MOB: "state":"emergency"; a turn confirmation: "state":"alert", as
 *       n2k-signalk gives SeaTalkNG's waypoint advance; silenced:
 *       "method":["visual"])
 * clear {"state":"normal","method":[],"message":""}
 * Returns the length, or 0 (buf is then "") for NONE, an unknown alarm or a
 * buffer that is too small. */
size_t st_sk_format_alarm(st_sk_alarm_t which, st_sk_note_t note, bool silenced, char *buf, size_t size);

/* ------------------------------------------------ autopilot keys (86)
 * Signal K PUTs that send one autopilot key (config "ap_put", off by
 * default). The paths are three of the signalk-autopilot plugin's (v1): the
 * state, a relative heading change of -10, -1, 1 or 10 degrees, and a tack.
 * Its other PUTs (an absolute target heading, advance waypoint) are not
 * handled. */
#define ST_SK_PATH_AP_STATE "steering.autopilot.state"
#define ST_SK_PATH_AP_ADJUST "steering.autopilot.actions.adjustHeading"
#define ST_SK_PATH_AP_TACK "steering.autopilot.actions.tack"

/* PUT values -> the key (st_ap_key_t). Each takes only its exact values,
 * with optional white space around them; anything else (another string,
 * null, a number for a string, upper case, an escape, trailing garbage) is
 * refused: false, *key untouched.
 *  state:  "auto", "standby", "wind", "route" (the Track key)
 *  adjust: the numbers -10, -1, 1, 10 (degrees; "1.0" counts, 2 or 1.5 do not)
 *  tack:   "port", "starboard" */
bool st_sk_parse_ap_state_key(const char *value_json, int *key);
bool st_sk_parse_ap_adjust_key(const char *value_json, int *key);
bool st_sk_parse_ap_tack_key(const char *value_json, int *key);

/* Did the pilot act on a key? Checked from the autopilot status (84 or 95)
 * that follows it on the bus. A status sent before the pilot handled the
 * key still shows the old values, so a status that does not match yet is
 * not a failure: only the timeout decides that.
 *  state keys: the mode (Auto -> auto, Standby -> standby, Wind -> wind,
 *    Track -> route);
 *  -1/+1/-10/+10 in auto mode, with a known target heading: the target
 *    moved by exactly that much (within ST_SK_AP_TARGET_TOL_DEG);
 *  anything else (tack, adjust in other modes or without a target) cannot be
 *    checked: UNCHECKED. */
#define ST_SK_AP_CONFIRM_MS 3000
/* The timeout is decided this much after the window, so a status that
 * arrived in it but is still in the receive buffer (drained at least every
 * 50 ms) is judged first. */
#define ST_SK_AP_GRACE_MS 200
#define ST_SK_AP_TARGET_TOL_DEG 0.25

typedef enum {
    ST_SK_AP_IDLE = 0,  /* nothing being checked */
    ST_SK_AP_WAIT,      /* sent; no matching status yet */
    ST_SK_AP_CONFIRMED, /* a status showed the expected result */
    ST_SK_AP_NOT_TAKEN, /* statuses arrived, none matched within ST_SK_AP_CONFIRM_MS */
    ST_SK_AP_NO_STATUS, /* no status at all within ST_SK_AP_CONFIRM_MS: no pilot? */
    ST_SK_AP_UNCHECKED, /* this key's result cannot be seen in the status */
} st_sk_ap_verdict_t;

/* The last autopilot status seen (84/95): have_* false while unknown.
 * rx_ms: when its first byte arrived (the PHY's timestamp, not when it was
 * processed), in the clock of now_ms; 0 = none. */
typedef struct {
    int64_t rx_ms;
    bool have_state;
    int32_t state; /* st_autopilot_state_t */
    bool have_target;
    double target_rad;
} st_sk_ap_status_t;

typedef struct {
    st_sk_ap_verdict_t v;
    int key;
    int64_t since_ms;    /* when the key went out */
    int32_t want_state;  /* -1: not a state key */
    double want_target_deg; /* NAN: no target check */
    bool seen;           /* a status arrived since */
    bool confirmed;      /* it ended CONFIRMED */
    int64_t confirmed_ms; /* arrival of the status that confirmed it */
} st_sk_ap_check_t;

/* Start checking key, which went on the bus at now_ms; before: the last
 * status (NULL = none; see st_sk_ap_baseline_ok()). Replaces any check still running. Returns WAIT, or
 * UNCHECKED (nothing to wait for). */
st_sk_ap_verdict_t st_sk_ap_check_start(st_sk_ap_check_t *c, int key, int64_t now_ms, const st_sk_ap_status_t *before);
/* Another device's key went out at at_ms: a check that is waiting and
 * started before it ends UNCHECKED (once; then IDLE), as the next status
 * can show either key. Else the current verdict, unchanged. */
st_sk_ap_verdict_t st_sk_ap_check_abandon(st_sk_ap_check_t *c, int64_t at_ms);
/* May the status `last` be the starting point (`before`) of the next key's
 * check? prev: the check of the key before (zeroed: none yet). Only when
 * that key was confirmed and `last` is the confirming status or newer, or
 * `last` arrived at least ST_SK_AP_CONFIRM_MS after that key went out: an older status may not show it yet, and a
 * second +10 measured from the first one's old target would be "confirmed"
 * by the first one's result. unsure_ms: when a key that may have reached
 * the pilot all the same (a collision or a missing echo: not counted as
 * sent) went out, ST_SK_NEVER = none; `last` must then also have arrived
 * ST_SK_AP_CONFIRM_MS after it. A state key does not need it (its result
 * is absolute); pass NULL as before for a ±1/±10 when this is false, which
 * makes it UNCHECKED. */
bool st_sk_ap_baseline_ok(const st_sk_ap_check_t *prev, const st_sk_ap_status_t *last, int64_t unsure_ms);
/* The last statuses, oldest first: enough to cover the time a key is
 * queued (ST_SK_AP_MAX_AGE_MS), so the outcome callback can tell the ones
 * from before the send from the replies. */
#define ST_SK_AP_HIST 8
typedef struct {
    st_sk_ap_status_t s[ST_SK_AP_HIST];
    uint8_t n;
} st_sk_ap_hist_t;
/* Add the newest; the oldest goes when it is full. */
void st_sk_ap_hist_push(st_sk_ap_hist_t *h, const st_sk_ap_status_t *st);
/* The status a key that went out at sent_ms is measured from: the newest
 * one that arrived by then, or NULL. A status with no state and no target
 * counts as none. */
const st_sk_ap_status_t *st_sk_ap_hist_base(const st_sk_ap_hist_t *h, int64_t sent_ms);
/* Judge the statuses that arrived after *fed_ms (ST_SK_NEVER: all) and by
 * upto_ms, oldest first, each at its own arrival time (so the check's
 * timeout runs as if they had been judged when they came); *fed_ms moves
 * to the last one judged. Returns the first final verdict (CONFIRMED,
 * NOT_TAKEN, NO_STATUS), else the check's current one. */
st_sk_ap_verdict_t st_sk_ap_check_replay(st_sk_ap_check_t *c, const st_sk_ap_hist_t *h, int64_t upto_ms,
                                         int64_t *fed_ms);
/* A status arrived. It is judged by when it arrived (st->rx_ms), not when
 * it is processed: only one that started after the key went out and before
 * ST_SK_AP_CONFIRM_MS after it is a reply (one that waited in the receive
 * buffer during the send is not). Returns CONFIRMED once (then IDLE); else
 * the timeout's NOT_TAKEN or NO_STATUS once (then IDLE) when now_ms is past
 * the window and its grace; else the current verdict (WAIT while waiting,
 * IDLE when nothing is being checked). */
st_sk_ap_verdict_t st_sk_ap_check_status(st_sk_ap_check_t *c, int64_t now_ms, const st_sk_ap_status_t *st);
/* Timeout check (housekeeping): NOT_TAKEN or NO_STATUS once, at
 * ST_SK_AP_CONFIRM_MS + ST_SK_AP_GRACE_MS without a match (then IDLE), else
 * the current verdict. */
st_sk_ap_verdict_t st_sk_ap_check_tick(st_sk_ap_check_t *c, int64_t now_ms);
const char *st_sk_ap_verdict_name(st_sk_ap_verdict_t v);

#ifdef __cplusplus
}
#endif
