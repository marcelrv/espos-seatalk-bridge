/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 *
 * SeaTalk 1 scheduler logic (spec section 5.2): what to send next.
 *
 * Pure C, no hardware, no RTOS, time passed in: unit-tested on a PC. Not
 * thread-safe; st_core serialises access. It decides *what* and *when*;
 * st_core does the bus access (polite idle wait, send, back-off sleep).
 *
 * One slot per v1 datagram type from st_codec's table. Per slot:
 *  - mode (spec 7.1):
 *      OFF     nothing in either direction
 *      TO_SK   bus -> Signal K only
 *      TO_BUS  Signal K -> bus only
 *      BOTH    both directions, no native-source check
 *      AUTO    bus -> Signal K always; Signal K -> bus only while no other
 *              bus device has sent this type, or a value of the same quantity
 *              in another type, in the last ST_SCHED_NATIVE_HOLD_MS
 *              (st_sched_held_by)
 *  - period_ms: transmit period (0 = never sent)
 *  - stale_ms: a value older than this is not sent; the slot stays silent
 *    and the display goes blank (rule 7)
 *  - priority: LOW for period >= 5000 ms, else NORMAL (HIGH is for one-off
 *    datagrams such as autopilot keys, queued in st_core)
 *
 * Values to send come from the value store (st_sched_set_value), fed by an
 * adapter (Signal K, NMEA 0183, bench). Encoding uses st_codec.
 *
 * Text values (the waypoint name of 82) have a small store of their own
 * (st_sched_set_text): ST_SCHED_TEXT_SLOTS slots of ST_SCHED_TEXT_MAX bytes,
 * claimed by quantity on first use, with the same stale_ms rule as numbers.
 * A text that changes marks its slot "changed": a datagram that carries it
 * and has a lead (st_codec_lead: 82 after 85) then waits until the lead
 * datagram has been sent once, if the lead can be sent at all. The lead is
 * pulled forward once per change; if that attempt fails, the lead keeps its
 * own retry and period rules and the follower waits for it, until the text
 * changes again: then the follower is due at once and asks for a lead of
 * its own. A follower sent on its own (no lead could go) delivers the text
 * only when that send succeeds; after a failure the next attempt checks the
 * lead again. A lead encoded
 * before a further text change does not release the newer text (the bus is
 * sent outside st_core's lock, so the text can change in between). A datagram
 * with a lead is only encoded while the lead's own values would encode too
 * (fresh under the lead slot's stale_ms, whatever its mode): no 82 without
 * course data for 85.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "st_codec.h"
#include "st_phy_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ST_SCHED_NATIVE_HOLD_MS 10000 /* rule 8 */
#define ST_SCHED_MAX_RETRIES 5        /* rule 2 */
#define ST_SCHED_DEFAULT_STALE_MS 5000
#define ST_SCHED_MAX_SLOTS ST_CODEC_MAX_TYPES /* so the table always fits */

typedef enum {
    ST_MODE_OFF = 0,
    ST_MODE_TO_SK = 1,
    ST_MODE_TO_BUS = 2,
    ST_MODE_BOTH = 3,
    ST_MODE_AUTO = 4,
} st_mode_t;

typedef enum {
    ST_PRIO_LOW = 0,
    ST_PRIO_NORMAL = 1,
    ST_PRIO_HIGH = 2,
} st_prio_t;

typedef struct {
    st_mode_t mode;
    uint32_t period_ms;
    uint32_t stale_ms;
} st_dgram_cfg_t;

typedef struct {
    uint32_t sent;          /* datagrams sent ok */
    uint32_t retried_ok;    /* of which needed at least one retry */
    uint32_t collisions;    /* attempts that collided */
    uint32_t dropped;       /* given up after ST_SCHED_MAX_RETRIES, or no-echo */
    uint32_t stale_skips;   /* due, but a value was missing/stale: stayed silent */
    uint32_t native_pauses; /* due, but AUTO paused it for a native talker */
    uint32_t rx_foreign;    /* valid datagrams of this type from other devices */
} st_slot_stats_t;

typedef struct {
    uint8_t cmd;
    const st_dgram_info_t *info;
    st_dgram_cfg_t cfg;
    st_prio_t prio;
    int64_t due_ms;         /* next transmit time */
    int64_t native_seen_ms; /* last foreign datagram of this type; INT64_MIN = never */
    int64_t native_value_ms; /* last one that carried a value (holds other types); INT64_MIN = never */
    uint8_t retries;        /* collisions in a row for the current datagram */
    uint32_t text_gen;      /* st_sched_t.text_gen when this slot's datagram was last encoded for sending */
    bool lead_wait;         /* due_ms was put back to wait for the lead (not its own period) */
    st_slot_stats_t st;
} st_slot_t;

typedef struct {
    bool has;
    double value;
    int64_t t_ms;
} st_value_slot_t;

#define ST_SCHED_TEXT_MAX 16 /* bytes kept of a text value: its end (UTF-8 is kept whole) */
#define ST_SCHED_TEXT_SLOTS 1 /* text quantities in use: ST_Q_WAYPOINT_NAME */

typedef struct {
    st_quantity_t q; /* ST_Q_NONE = free */
    bool has;
    bool changed; /* new text: a datagram with a lead waits for it (see above) */
    bool lead_requested; /* the lead was already pulled forward once for this change */
    int64_t t_ms;
    char text[ST_SCHED_TEXT_MAX + 1];
} st_text_slot_t;

typedef struct {
    st_slot_t slot[ST_SCHED_MAX_SLOTS];
    uint8_t n_slots;
    st_value_slot_t val[ST_Q_COUNT];
    st_text_slot_t txt[ST_SCHED_TEXT_SLOTS];
    uint32_t text_gen; /* counts text changes: a lead sent for an older text does not release a newer one */
    int64_t now_ms; /* time of the current st_sched_next() call, for the getter */
} st_sched_t;

/* Slots from st_codec_table(): mode AUTO, period = default_period_ms,
 * stale = ST_SCHED_DEFAULT_STALE_MS. First due times are staggered over
 * each slot's period so the slots don't all fire together. */
void st_sched_init(st_sched_t *s, int64_t now_ms);

/* Per-type config. Returns false for an unknown cmd, a cmd that can't be
 * encoded with mode TO_BUS/BOTH/AUTO and period > 0, or an invalid mode.
 * Changing the period reschedules the slot within one new period. A slot
 * that can no longer send releases a slot waiting for it as its lead (82
 * for 85): that one is due at once. */
bool st_sched_set_cfg(st_sched_t *s, uint8_t cmd, const st_dgram_cfg_t *cfg, int64_t now_ms);
bool st_sched_get_cfg(const st_sched_t *s, uint8_t cmd, st_dgram_cfg_t *cfg);

/* Value store for the bus direction. */
void st_sched_set_value(st_sched_t *s, st_quantity_t q, double value, int64_t now_ms);
void st_sched_clear_value(st_sched_t *s, st_quantity_t q);

/* Text store for the bus direction. A text longer than ST_SCHED_TEXT_MAX
 * keeps its last bytes (never half a UTF-8 character at the start). A text
 * that differs from the one held (or follows none) marks the slot changed.
 * False for q <= ST_Q_NONE or >= ST_Q_COUNT, a NULL text, or when every slot
 * is taken by other quantities. Clearing keeps the slot's quantity. */
bool st_sched_set_text(st_sched_t *s, st_quantity_t q, const char *text, int64_t now_ms);
void st_sched_clear_text(st_sched_t *s, st_quantity_t q);

/* Call for every VALID foreign datagram (never our echo, never flagged).
 * Records the native talker for AUTO and counts it. Returns true when the
 * type's mode forwards bus -> Signal K (TO_SK, BOTH, AUTO). Unknown types
 * return false (the raw callback still sees them in st_core). has_value: it
 * decoded to at least one value; without one (26 with an invalid speed, 23
 * with a defective sensor) it holds only its own type. */
bool st_sched_on_foreign(st_sched_t *s, uint8_t cmd, bool has_value, int64_t now_ms);

/* True while another device sends THIS type: one was seen in the last
 * ST_SCHED_NATIVE_HOLD_MS, whatever the slot's mode. */
bool st_sched_native_active(const st_sched_t *s, uint8_t cmd, int64_t now_ms);

/* True while AUTO holds cmd back. *by (may be NULL, set only when true) gets
 * the type another device sends that holds it: cmd itself first, else the
 * first in table order. 00 (depth) is a type, so *by = 0 is not "none".
 * A type T other than cmd holds it when a T with a value was seen in that
 * time, the bridge can send T, both carry the same quantity, and it is not a
 * 9C holding the 89: 20<->26, 23<->27, 21<->25,
 * 22<->25 and 89->9C. T counts whatever its own mode or period. False for an
 * unknown cmd, a mode other than AUTO, period 0 or a receive-only type. */
bool st_sched_held_by(const st_sched_t *s, uint8_t cmd, int64_t now_ms, uint8_t *by);

/* True when cmd's datagram could be encoded at now_ms: every value it needs
 * (and, for a datagram with a lead, the lead's) is present and younger than the slot's stale_ms (the same check
 * st_sched_next() makes; a slot that fails it is counted in stale_skips).
 * False for an unknown cmd or one that cannot be encoded. Changes nothing. */
#define ST_SCHED_ENCODE_MAX 18 /* st_codec_encode()'s output buffer */
bool st_sched_has_value(const st_sched_t *s, uint8_t cmd, int64_t now_ms);

/* Pick and encode the next datagram due at now_ms.
 *  - candidates: period > 0, due <= now, mode TO_BUS or BOTH, or AUTO
 *    not held for a native talker (st_sched_held_by);
 *  - order: highest priority first, then earliest due, then table order;
 *  - an AUTO slot held back is counted (native_pauses) and its due moves one
 *    period on; a slot whose values are missing or older than stale_ms is
 *    counted (stale_skips) and its due moves one period on; both are skipped,
 *    their retries start again from 0, and the search continues;
 *  - a slot whose text changed and whose lead slot could send now (sendable,
 *    not held for a native talker, values fresh) is put back by 1 ms and the
 *    lead is made due now, so the lead goes first; when the lead cannot send,
 *    the slot goes on its own (its text stays changed until st_sched_done
 *    reports it sent). Either way nothing is counted.
 * Returns the encoded length (out >= 18 bytes) and the slot's cmd, or 0 when
 * nothing is due. *next_due_ms (may be NULL) gets the earliest due time of
 * any sendable slot after this call (INT64_MAX when there is none), so the
 * caller can sleep until then. The slot stays due until st_sched_done(). */
uint8_t st_sched_next(st_sched_t *s, int64_t now_ms, uint8_t *out, uint8_t *cmd, int64_t *next_due_ms);

/* Just before cmd's datagram (from st_sched_next) goes to the PHY, after
 * st_core's quiet-bus wait, during which Signal K can change the course: a
 * datagram with a lead, or one that leads another (82, 85), is encoded again
 * from what is held now into out, and its new length returned. 0 when it can
 * no longer go: its values went stale or were cleared (a new destination),
 * the text it carries changed after it was encoded (that text needs its
 * own lead first). 0 for any datagram when AUTO mode holds it by now
 * (st_sched_held_by: a native sender seen with st_sched_on_foreign). Then
 * the caller drops the frame and does not call st_sched_done(): the slot
 * stays due and st_sched_next() decides again (nothing counted, no lead
 * released). A re-encoded lead counts as encoded now (it releases the text
 * held now). Any other datagram that is not held: len, out untouched. */
uint8_t st_sched_recheck(st_sched_t *s, uint8_t cmd, int64_t now_ms, uint8_t *out, uint8_t len);

/* Retries already made for cmd's current datagram (0 on the first attempt);
 * st_core uses it to choose the back-off. */
uint8_t st_sched_retries(const st_sched_t *s, uint8_t cmd);

/* Outcome of an attempt for cmd (from st_sched_next):
 *  ST_TX_OK        sent++ (retried_ok++ if retries > 0), retries = 0,
 *                  due += period; if that is already in the past,
 *                  due = now + period (no catch-up burst). The texts of the
 *                  slots that cmd leads, and those cmd carries itself, are
 *                  no longer "changed", unless a text changed after cmd's
 *                  datagram was encoded.
 *  ST_TX_COLLISION collisions++, retries++; stays due (st_core backs off
 *                  first); after ST_SCHED_MAX_RETRIES retries: dropped++,
 *                  retries = 0, next period.
 *  ST_TX_NO_ECHO,
 *  ST_TX_NOT_READY dropped++, retries = 0, next period (no retry: rule 3;
 *                  st_core pauses sending). */
void st_sched_done(st_sched_t *s, uint8_t cmd, st_tx_result_t r, int64_t now_ms);

/* One-off datagrams (st_core_send_once_*): the result of the last attempt
 * and what follows from it. Pure, so the expiry and retry rules are
 * host-tested; st_core runs the attempts. */
typedef enum {
    ST_ONCE_NONE = 0,   /* no attempt yet */
    ST_ONCE_OK,         /* sent, echo matched */
    ST_ONCE_COLLISION,  /* another device sent at the same time */
    ST_ONCE_FAILED,     /* no echo, or no quiet gap: not retried */
    ST_ONCE_EXPIRED,    /* the expiry passed during the attempt's wait: not sent */
} st_once_result_t;

typedef enum {
    ST_ONCE_ATTEMPT = 0, /* start an attempt now */
    ST_ONCE_SENT,        /* done: on the bus */
    ST_ONCE_DROPPED,     /* done: an attempt failed and is not retried */
    ST_ONCE_GONE,        /* done: expired, never sent (counted as once_expired) */
} st_once_step_t;

/* What a one-off does after `last`. retries: the retries already made (0
 * after the first attempt); a collision is retried while retries <
 * max_retries (0 = never: the autopilot keys, where a pilot that took a
 * collided key would act on it twice). No attempt (first or retry) starts at
 * or after expires_us: an item that waited in the queue past its expiry,
 * because sending was blocked, is GONE, never sent late. */
st_once_step_t st_sched_once_step(st_once_result_t last, uint8_t retries, uint8_t max_retries, int64_t now_us,
                                  int64_t expires_us);

/* ---- TX safety (issue #45): pure decisions for st_core ----
 * NO-ECHO back-off: the first ST_SCHED_NO_ECHO_STEADY sends in a row without
 * an echo each pause sending for ST_SCHED_NO_ECHO_PAUSE_MS; after that the
 * pause doubles per NO-ECHO, up to ST_SCHED_NO_ECHO_MAX_MS. Any send whose
 * echo came back (also a collision) ends the streak.
 * Deaf: a streak of at least ST_SCHED_DEAF_STREAK and no byte received for
 * ST_SCHED_DEAF_RX_IDLE_MS. A board that hears nothing cannot see its own
 * collisions either, so it stops sending until it hears a valid datagram. */
#define ST_SCHED_NO_ECHO_PAUSE_MS 5000
#define ST_SCHED_NO_ECHO_STEADY 3
#define ST_SCHED_NO_ECHO_MAX_MS 300000
#define ST_SCHED_DEAF_STREAK 3
#define ST_SCHED_DEAF_RX_IDLE_MS 30000

/* Pause after the streak-th NO-ECHO in a row (streak >= 1; 0 is treated as 1). */
uint32_t st_sched_no_echo_pause_ms(uint32_t streak);

/* True when a board with this NO-ECHO streak, that received its last byte
 * rx_idle_ms ago (time since start when it never received one), is deaf. */
bool st_sched_deaf(uint32_t streak, int64_t rx_idle_ms);

/* What blocks sending, the first that applies in this order. */
typedef enum {
    ST_TX_STATE_OK = 0,
    ST_TX_STATE_RX_ONLY,      /* seatalk.rx_only: nothing is sent */
    ST_TX_STATE_BUS_HELD_LOW, /* line low too long: nothing is sent */
    ST_TX_STATE_DEAF,         /* RX hears nothing: nothing is sent */
    ST_TX_STATE_NO_ECHO,      /* NO-ECHO pause (with back-off) */
    ST_TX_STATE_PAUSED,       /* st_core_pause(): periodic sending only */
} st_tx_state_t;

st_tx_state_t st_sched_tx_state(bool rx_only, bool bus_held_low, bool deaf, bool no_echo_pause, bool paused);

/* "ok", "rx_only", "bus_held_low", "deaf", "no_echo", "paused" ("?" if unknown). */
const char *st_tx_state_name(st_tx_state_t s);

/* Slot access for stats and config listings (NULL for an unknown cmd). */
const st_slot_t *st_sched_slot(const st_sched_t *s, uint8_t cmd);

/* Sum of 1000/period over slots that may send (mode != OFF/TO_SK, period > 0),
 * in datagrams per second. Spec 5.2 rule 4 plans for <= 10/s. */
double st_sched_planned_rate(const st_sched_t *s);

void st_sched_reset_stats(st_sched_t *s);

const char *st_mode_name(st_mode_t m);
/* "off", "to_sk", "to_bus", "both", "auto" -> mode; false if unknown. */
bool st_mode_from_name(const char *name, st_mode_t *out);

#ifdef __cplusplus
}
#endif
