/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * Signal K adapter (spec section 7): the only part that depends on espOS.
 *
 * Bus -> Signal K: every valid foreign datagram whose type's mode forwards
 *   (TO_SK, BOTH, AUTO) is decoded by st_core; each value is published with
 *   espos_sk_publish_number() under this device's source
 *   ("<hostname>.XX" on the server, measured with signalk-server).
 *
 * Signal K -> bus: the adapter subscribes to the Signal K paths of the
 *   quantities st_codec can send and feeds st_core_set_value().
 *   Loop prevention, layer 3: updates whose $source is this device's own
 *   ("<hostname>" or "<hostname>.<anything>") are ignored, so a value that
 *   came from SeaTalk never goes back to SeaTalk. An optional per-quantity
 *   source filter takes only one $source (e.g. the NMEA 2000 wind sensor).
 *   Values whose timestamp does not keep pace with the device clock (a plugin
 *   recomputing from an old reading) are ignored after the stale timeout.
 *   Magnetic fallback: when no fresh headingMagnetic / courseOverGroundMagnetic
 *   arrives, the magnetic value is computed from the true one minus
 *   navigation.magneticVariation (many servers only have the true paths).
 *   That variation comes from Signal K while it is fresh (10 minutes), else from
 *   the bus (datagram 99, forwarded datagrams only), under the same limit.
 *   Substitution (stw_from_sog, hdg_from_cog: off / fallback / replace):
 *   SOG is sent as boat speed (20) and COG as heading (89/9C), for displays
 *   without SOG/COG pages; fallback only while STW/heading is stale.
 *
 * Lamp level (30): a forwarded 30 is published on the bridge-specific path
 *   environment.seatalk.lampLevel (0 = off to 3). With config "lamp_put" on
 *   (off by default) a Signal K PUT on that path sends one 30 to the bus
 *   (st_core_send_once(), with its expiry), never periodically; m_30 governs
 *   only the receiving side.
 *
 * Config: NVS namespace "seatalk" (config/seatalk.json, edited in the espOS
 *   web UI): per datagram type the mode and period, per quantity the source
 *   filter, plus idle wait, jitter, stale timeout. Applied at start and on
 *   every change, no restart.
 *
 * Diagnostics: every 10 s, espos.<hostname>.seatalk.* (tx/rx counters, bus
 *   load) with metadata.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "st_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Call after espos_start() and st_core_start(). */
esp_err_t st_sk_start(void);

typedef struct {
    uint32_t published;     /* values sent to Signal K */
    uint32_t received;      /* Signal K updates handed to st_core */
    uint32_t own_ignored;   /* updates with our own $source (loop prevention) */
    uint32_t filtered;      /* updates refused by a source filter */
    uint32_t mag_derived;   /* magnetic values computed from true - variation */
    uint32_t bad_value;     /* updates that weren't a valid value for their path, nor null */
    uint32_t substituted;   /* SOG/COG values used as speed/heading */
    uint32_t native_dropped; /* STW/heading values ignored in replace mode */
    uint32_t stale;         /* updates ignored for an old or frozen timestamp, or no free entry */
} st_sk_stats_t;

void st_sk_get_stats(st_sk_stats_t *out);

/* Per subscribed Signal K path: what came in and what became of it. received
 * counts every value update that reached the adapter; each one then counts
 * once as used or as ignored: own (our own $source), filtered (another
 * $source than the filter takes), stale (old or frozen timestamp, or no free
 * entry), bad (neither null nor a valid value in the path's format). A
 * used update can still be dropped later (substitution in replace mode, or
 * st_core refusing it): those stay in the totals of st_sk_stats_t only. */
typedef struct {
    const char *path;
    uint32_t received, used, own, filtered, stale, bad;
} st_sk_in_stats_t;

/* Per Signal K path the adapter publishes: values sent. */
typedef struct {
    const char *path;
    uint32_t published;
} st_sk_out_stats_t;

/* Fill out[0..max-1] with one row per subscription (in subscription order)
 * or per published path, and return the number of rows written. Counters are
 * read without a lock (each is written by one task; aligned 32-bit reads are
 * atomic), so a row is not a consistent snapshot. Callable from any task,
 * also before st_sk_start() (all zero); 0 rows in builds without the
 * adapter. ST_SK_MAX_IN_PATHS / ST_SK_MAX_OUT_PATHS are always enough. */
#define ST_SK_MAX_IN_PATHS 33
#define ST_SK_MAX_OUT_PATHS 40
size_t st_sk_get_in_stats(st_sk_in_stats_t *out, size_t max);
size_t st_sk_get_out_stats(st_sk_out_stats_t *out, size_t max);

/* The $source label this device publishes under (for display and tests). */
const char *st_sk_own_label(void);

/* Short name of q's Signal K source filter: the config key is "src_<name>"
 * ("depth", "awa", ...). Several quantities can share one ("position" for
 * latitude and longitude, "course" for 85's four and 82's name). NULL when q
 * has none (decode-only quantities, the lamp level). Pure table lookup: callable from any task, also before
 * st_sk_start() and in builds without the adapter. */
const char *st_sk_src_name(st_quantity_t q);

#ifdef __cplusplus
}
#endif
