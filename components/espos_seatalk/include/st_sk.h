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
 * Autopilot keys (86): with config "ap_put" on (off by default) a Signal K
 *   PUT on steering.autopilot.state ("auto", "standby", "wind", "route"),
 *   steering.autopilot.actions.adjustHeading (-10, -1, 1, 10) or
 *   steering.autopilot.actions.tack ("port", "starboard") sends ONE key
 *   (`86 11 YY yy`) at HIGH priority: never repeated, never retried after a
 *   collision, dropped if it cannot go out within ST_SK_AP_MAX_AGE_MS, and
 *   refused while the previous key is still on its way. 200 means queued; the
 *   next autopilot status (84/95) then shows whether the pilot acted on it
 *   (st_sk_get_ap_stats(), logged). Off: the paths have no handler (405).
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
#define ST_SK_MAX_OUT_PATHS 45
size_t st_sk_get_in_stats(st_sk_in_stats_t *out, size_t max);
size_t st_sk_get_out_stats(st_sk_out_stats_t *out, size_t max);

/* Autopilot keys (86): how long a key may wait for the bus before it is
 * dropped, and the counters of st_sk_get_ap_stats(). */
#define ST_SK_AP_MAX_AGE_MS 1000

typedef struct {
    uint32_t puts;        /* key PUTs accepted and queued */
    uint32_t refused;     /* PUTs refused: off, busy (a key still on its way), bus stopped, queue full */
    uint32_t sent;        /* keys on the bus */
    uint32_t dropped;     /* keys that collided or found no quiet bus: not retried */
    uint32_t expired;     /* keys that could not go out in time: never sent */
    uint32_t confirmed;   /* the next status showed the pilot acted on it */
    uint32_t not_taken;   /* statuses came, none showed it */
    uint32_t no_status;   /* no status came at all */
    uint32_t unchecked;   /* not visible in the status (tack; adjust outside auto) */
    uint32_t superseded;  /* still waiting for a status when the next key went out: no verdict */
    uint32_t rx_keys;     /* 86 received from another device (a remote, a pilot head) */
    uint32_t rx_bad;      /* complete 86 received with a wrong length or check byte (a truncated
                           * one never gets here: it shows in the link diagnostics) */
    int16_t last_key;     /* last key accepted (queued), sent or not, -1 = none */
    int16_t last_rx_key;  /* last key received, -1 = none */
    const char *last_result; /* of last_key: "queued", "waiting", "confirmed", "not_taken",
                              * "no_status", "unchecked", "dropped", "expired", "" (none yet) */
} st_sk_ap_stats_t;

/* Racy copy (32-bit counters, each written under one lock); all zero, keys
 * -1, in builds without the adapter or before st_sk_start(). */
void st_sk_get_ap_stats(st_sk_ap_stats_t *out);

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
