/*
 * SPDX-FileCopyrightText: 2026 Marcel Verpaalen
 * SPDX-License-Identifier: Apache-2.0
 */
/* SeaTalk 1 scheduler logic: see include/st_sched.h. Pure C, static storage. */
#include "st_sched.h"

#include <string.h>

#define PRIO_LOW_PERIOD_MS 5000u

typedef struct {
    const st_sched_t *s;
    uint32_t stale_ms;
    int64_t now_ms;
} get_ctx_t;

static bool value_get(st_quantity_t q, double *value, void *arg)
{
    const get_ctx_t *c = (const get_ctx_t *)arg;
    const st_value_slot_t *v;
    if ((int)q <= 0 || q >= ST_Q_COUNT) return false;
    v = &c->s->val[q];
    if (!v->has) return false;
    if ((c->now_ms - v->t_ms) > (int64_t)c->stale_ms) return false;
    *value = v->value;
    return true;
}

static st_text_slot_t *find_text(const st_sched_t *s, st_quantity_t q)
{
    uint8_t i;
    for (i = 0; i < ST_SCHED_TEXT_SLOTS; i++) {
        if (s->txt[i].q == q) return (st_text_slot_t *)&s->txt[i];
    }
    return NULL;
}

static bool text_get(st_quantity_t q, const char **text, void *arg)
{
    const get_ctx_t *c = (const get_ctx_t *)arg;
    const st_text_slot_t *t;
    if ((int)q <= 0 || q >= ST_Q_COUNT) return false;
    t = find_text(c->s, q);
    if (!t || !t->has) return false;
    if ((c->now_ms - t->t_ms) > (int64_t)c->stale_ms) return false;
    *text = t->text;
    return true;
}

static uint8_t encode_slot(const st_sched_t *s, const st_slot_t *sl, int64_t now_ms, uint8_t *out)
{
    get_ctx_t ctx;
    uint8_t lead_cmd = 0;
    if (st_codec_lead(sl->cmd, &lead_cmd)) {
        /* Only together with its lead's data: no waypoint name without a course. */
        const st_slot_t *lead = st_sched_slot(s, lead_cmd);
        if (!lead || encode_slot(s, lead, now_ms, out) == 0) return 0;
    }
    ctx.s = s;
    ctx.stale_ms = sl->cfg.stale_ms;
    ctx.now_ms = now_ms;
    return st_codec_encode_ex(sl->cmd, value_get, text_get, &ctx, out);
}

/* The changed text sl carries, or NULL. */
static st_text_slot_t *changed_text(st_sched_t *s, const st_slot_t *sl)
{
    uint8_t k;
    for (k = 0; k < ST_DGRAM_MAX_Q; k++) {
        st_text_slot_t *t;
        if (sl->info->q[k] == ST_Q_NONE) continue;
        t = find_text(s, sl->info->q[k]);
        if (t && t->changed) return t;
    }
    return NULL;
}

static st_prio_t prio_for(uint32_t period_ms)
{
    return period_ms >= PRIO_LOW_PERIOD_MS ? ST_PRIO_LOW : ST_PRIO_NORMAL;
}

static bool mode_valid(st_mode_t m)
{
    return (int)m >= (int)ST_MODE_OFF && (int)m <= (int)ST_MODE_AUTO;
}

static bool mode_to_bus(st_mode_t m)
{
    return m == ST_MODE_TO_BUS || m == ST_MODE_BOTH || m == ST_MODE_AUTO;
}

static st_slot_t *find_slot(st_sched_t *s, uint8_t cmd)
{
    uint8_t i;
    for (i = 0; i < s->n_slots; i++) {
        if (s->slot[i].cmd == cmd) return &s->slot[i];
    }
    return NULL;
}

/* A slot that may transmit at all (ignoring native hold and values). */
static bool slot_sendable(const st_slot_t *sl)
{
    return sl->cfg.period_ms > 0 && sl->info->can_encode && mode_to_bus(sl->cfg.mode);
}

static bool within_hold(int64_t seen_ms, int64_t now_ms)
{
    if (seen_ms == INT64_MIN) return false;
    if (now_ms < seen_ms) return true;
    return (now_ms - seen_ms) < (int64_t)ST_SCHED_NATIVE_HOLD_MS;
}

static bool native_active_slot(const st_slot_t *sl, int64_t now_ms)
{
    return within_hold(sl->native_seen_ms, now_ms);
}

static bool same_quantity(const st_dgram_info_t *a, const st_dgram_info_t *b)
{
    uint8_t i, k;
    for (i = 0; i < ST_DGRAM_MAX_Q; i++) {
        if (a->q[i] == ST_Q_NONE) continue;
        for (k = 0; k < ST_DGRAM_MAX_Q; k++) {
            if (b->q[k] == a->q[i]) return true;
        }
    }
    return false;
}

/* True when another device sending other's type also holds sl's type. */
static bool type_holds(const st_slot_t *other, const st_slot_t *sl)
{
    /* Only types the bridge can send itself: 84/95 hold nothing but themselves. */
    if (!other->info->can_encode || !same_quantity(other->info, sl->info)) return false;
    /* The ST50 reads heading only from 89, so a native 9C does not hold it. */
    return !(other->cmd == 0x9C && sl->cmd == 0x89);
}

/* The slot whose native sender holds sl back in AUTO mode: sl itself first,
 * else the first in table order. NULL when sl is not held. */
static const st_slot_t *holder(const st_sched_t *s, const st_slot_t *sl, int64_t now_ms)
{
    uint8_t i;
    if (sl->cfg.mode != ST_MODE_AUTO) return NULL;
    if (native_active_slot(sl, now_ms)) return sl;
    for (i = 0; i < s->n_slots; i++) {
        const st_slot_t *other = &s->slot[i];
        if (within_hold(other->native_value_ms, now_ms) && type_holds(other, sl)) return other;
    }
    return NULL;
}

/* AUTO mode yields to a native sender: the slot is not sent while held. */
static bool native_holds(const st_sched_t *s, const st_slot_t *sl, int64_t now_ms)
{
    return holder(s, sl, now_ms) != NULL;
}

/* Move due one period on; never leave it in the past (no catch-up burst). */
static void next_period(st_slot_t *sl, int64_t now_ms)
{
    sl->due_ms += (int64_t)sl->cfg.period_ms;
    if (sl->due_ms <= now_ms) sl->due_ms = now_ms + (int64_t)sl->cfg.period_ms;
}

void st_sched_init(st_sched_t *s, int64_t now_ms)
{
    uint8_t n = 0;
    uint8_t i;
    const st_dgram_info_t *tab = st_codec_table(&n);

    memset(s, 0, sizeof(*s));
    s->n_slots = n;
    s->now_ms = now_ms;
    for (i = 0; i < n; i++) {
        st_slot_t *sl = &s->slot[i];
        uint32_t p = tab[i].default_period_ms;
        sl->cmd = tab[i].cmd;
        sl->info = &tab[i];
        sl->cfg.mode = ST_MODE_AUTO;
        sl->cfg.period_ms = p;
        sl->cfg.stale_ms = ST_SCHED_DEFAULT_STALE_MS;
        sl->prio = prio_for(p);
        /* Stagger: slot i first fires at now + period * (i+1) / (n+1), so
         * the slots spread over (0, period) and never all fire together. */
        sl->due_ms = now_ms + (int64_t)(((uint64_t)p * (uint64_t)(i + 1)) / (uint64_t)(n + 1));
        sl->native_seen_ms = INT64_MIN;
        sl->native_value_ms = INT64_MIN;
    }
}

bool st_sched_set_cfg(st_sched_t *s, uint8_t cmd, const st_dgram_cfg_t *cfg, int64_t now_ms)
{
    st_slot_t *sl = find_slot(s, cmd);
    if (!sl || !cfg || !mode_valid(cfg->mode)) return false;
    if (!sl->info->can_encode && mode_to_bus(cfg->mode) && cfg->period_ms > 0) return false;

    if (cfg->period_ms != sl->cfg.period_ms) {
        int64_t fresh = now_ms + (int64_t)cfg->period_ms;
        if (sl->cfg.period_ms == 0 || fresh < sl->due_ms) sl->due_ms = fresh;
        sl->prio = prio_for(cfg->period_ms);
    }
    sl->cfg = *cfg;
    if (!slot_sendable(sl)) {
        /* No lead to wait for any more: a slot waiting for this one (82 for
         * 85) is due again now, and goes on its own. */
        uint8_t i, lead_cmd;
        for (i = 0; i < s->n_slots; i++) {
            st_slot_t *d = &s->slot[i];
            if (!d->lead_wait || !st_codec_lead(d->cmd, &lead_cmd) || lead_cmd != cmd) continue;
            d->lead_wait = false;
            if (d->due_ms > now_ms) d->due_ms = now_ms;
        }
    }
    return true;
}

bool st_sched_get_cfg(const st_sched_t *s, uint8_t cmd, st_dgram_cfg_t *cfg)
{
    const st_slot_t *sl = st_sched_slot(s, cmd);
    if (!sl || !cfg) return false;
    *cfg = sl->cfg;
    return true;
}

void st_sched_set_value(st_sched_t *s, st_quantity_t q, double value, int64_t now_ms)
{
    if ((int)q <= 0 || q >= ST_Q_COUNT) return;
    s->val[q].has = true;
    s->val[q].value = value;
    s->val[q].t_ms = now_ms;
}

void st_sched_clear_value(st_sched_t *s, st_quantity_t q)
{
    if ((int)q <= 0 || q >= ST_Q_COUNT) return;
    memset(&s->val[q], 0, sizeof(s->val[q]));
}

bool st_sched_set_text(st_sched_t *s, st_quantity_t q, const char *text, int64_t now_ms)
{
    st_text_slot_t *t;
    size_t n;
    if ((int)q <= 0 || q >= ST_Q_COUNT || !text) return false;
    t = find_text(s, q);
    if (!t) t = find_text(s, ST_Q_NONE);
    if (!t) return false;
    n = strlen(text);
    if (n > ST_SCHED_TEXT_MAX) {
        text += n - ST_SCHED_TEXT_MAX;
        n = ST_SCHED_TEXT_MAX;
        while (n > 0 && ((unsigned char)*text & 0xC0) == 0x80) { /* no half character at the start */
            text++;
            n--;
        }
    }
    if (!t->has || t->q != q || strlen(t->text) != n || memcmp(t->text, text, n) != 0) {
        uint8_t i, k;
        t->changed = true;
        t->lead_requested = false; /* a new change asks for its lead at once */
        s->text_gen++;
        /* A slot carrying q that waits for a lead sent for the old text (at
         * the lead's pace after a failed attempt) is due again now: the new
         * text asks for its own lead. */
        for (i = 0; i < s->n_slots; i++) {
            st_slot_t *sl = &s->slot[i];
            if (!sl->lead_wait) continue;
            for (k = 0; k < ST_DGRAM_MAX_Q; k++) {
                if (sl->info->q[k] == q) {
                    sl->lead_wait = false;
                    if (sl->due_ms > now_ms) sl->due_ms = now_ms;
                    break;
                }
            }
        }
    }
    t->q = q;
    t->has = true;
    t->t_ms = now_ms;
    memcpy(t->text, text, n);
    t->text[n] = '\0';
    return true;
}

void st_sched_clear_text(st_sched_t *s, st_quantity_t q)
{
    st_text_slot_t *t;
    if ((int)q <= 0 || q >= ST_Q_COUNT) return;
    t = find_text(s, q);
    if (!t) return;
    t->has = false;
    t->changed = false;
    t->lead_requested = false;
    t->text[0] = '\0';
}

bool st_sched_on_foreign(st_sched_t *s, uint8_t cmd, bool has_value, int64_t now_ms)
{
    st_slot_t *sl = find_slot(s, cmd);
    if (!sl) return false;
    sl->native_seen_ms = now_ms;
    if (has_value) sl->native_value_ms = now_ms;
    sl->st.rx_foreign++;
    return sl->cfg.mode == ST_MODE_TO_SK || sl->cfg.mode == ST_MODE_BOTH || sl->cfg.mode == ST_MODE_AUTO;
}

bool st_sched_native_active(const st_sched_t *s, uint8_t cmd, int64_t now_ms)
{
    const st_slot_t *sl = st_sched_slot(s, cmd);
    return sl && native_active_slot(sl, now_ms);
}

bool st_sched_held_by(const st_sched_t *s, uint8_t cmd, int64_t now_ms, uint8_t *by)
{
    const st_slot_t *sl = st_sched_slot(s, cmd);
    const st_slot_t *h;
    if (!sl || !sl->info->can_encode || sl->cfg.period_ms == 0) return false;
    h = holder(s, sl, now_ms);
    if (!h) return false;
    if (by) *by = h->cmd;
    return true;
}

uint8_t st_sched_next(st_sched_t *s, int64_t now_ms, uint8_t *out, uint8_t *cmd, int64_t *next_due_ms)
{
    uint8_t result = 0;
    uint8_t i;

    s->now_ms = now_ms;
    for (;;) {
        st_slot_t *best = NULL;
        st_text_slot_t *txt;
        uint8_t len;

        for (i = 0; i < s->n_slots; i++) {
            st_slot_t *sl = &s->slot[i];
            if (!slot_sendable(sl) || sl->due_ms > now_ms) continue;
            if (!best || sl->prio > best->prio || (sl->prio == best->prio && sl->due_ms < best->due_ms)) best = sl;
        }
        if (!best) break;
        best->lead_wait = false; /* due now: any wait for a lead is over */

        if (native_holds(s, best, now_ms)) {
            best->st.native_pauses++;
            best->retries = 0; /* the next datagram is a new one */
            next_period(best, now_ms);
            continue;
        }

        len = encode_slot(s, best, now_ms, out);
        if (len == 0) {
            best->st.stale_skips++;
            best->retries = 0;
            next_period(best, now_ms);
            continue;
        }
        txt = changed_text(s, best);
        if (txt) {
            /* A new text (waypoint) goes after its lead (82 after 85). */
            uint8_t lead_cmd = 0;
            st_slot_t *lead = st_codec_lead(best->cmd, &lead_cmd) ? find_slot(s, lead_cmd) : NULL;
            if (lead && lead != best && slot_sendable(lead) &&
                !native_holds(s, lead, now_ms) &&
                encode_slot(s, lead, now_ms, out) > 0) {
                if (!txt->lead_requested) {
                    /* once per change: the lead goes now */
                    txt->lead_requested = true;
                    lead->due_ms = now_ms;
                }
                /* wait for the lead (after a failed attempt: at its own pace) */
                best->due_ms = (lead->due_ms > now_ms ? lead->due_ms : now_ms) + 1;
                best->lead_wait = true;
                continue;
            }
            /* No lead to wait for: go on its own. The text stays changed
             * until this datagram is sent (st_sched_done), so after a failed
             * attempt the next one checks again whether the lead can go
             * first. */
            len = encode_slot(s, best, now_ms, out);
        }
        best->text_gen = s->text_gen;
        if (cmd) *cmd = best->cmd;
        result = len;
        break;
    }

    if (next_due_ms) {
        int64_t min_due = INT64_MAX;
        for (i = 0; i < s->n_slots; i++) {
            const st_slot_t *sl = &s->slot[i];
            if (slot_sendable(sl) && sl->due_ms < min_due) min_due = sl->due_ms;
        }
        *next_due_ms = min_due;
    }
    return result;
}

bool st_sched_has_value(const st_sched_t *s, uint8_t cmd, int64_t now_ms)
{
    const st_slot_t *sl = st_sched_slot(s, cmd);
    uint8_t scratch[ST_SCHED_ENCODE_MAX];
    if (!sl || !sl->info->can_encode) return false;
    return encode_slot(s, sl, now_ms, scratch) > 0;
}

uint8_t st_sched_recheck(st_sched_t *s, uint8_t cmd, int64_t now_ms, uint8_t *out, uint8_t len)
{
    st_slot_t *sl = find_slot(s, cmd);
    uint8_t i, lead_cmd = 0, n;
    bool is_lead = false;
    const bool has_lead = st_codec_lead(cmd, &lead_cmd);
    if (!sl) return len;
    /* A native sender appeared during the wait: st_sched_next() pauses the
     * slot. For every type: two bridges, one with a 20 and one with a 26
     * waiting, must not both send and then hold each other. Only this slot's
     * own hold counts: a native 85 does not hold an 82, which then goes on
     * its own (as st_sched_next() decides). */
    if (native_holds(s, sl, now_ms)) return 0;
    for (i = 0; i < s->n_slots && !is_lead; i++) {
        is_lead = st_codec_lead(s->slot[i].cmd, &lead_cmd) && lead_cmd == cmd;
    }
    if (!has_lead && !is_lead) return len;
    if (has_lead && sl->text_gen != s->text_gen) return 0; /* a newer text: its lead goes first */
    n = encode_slot(s, sl, now_ms, out);
    if (n > 0) sl->text_gen = s->text_gen; /* the frame is what is held now */
    return n;
}

uint8_t st_sched_retries(const st_sched_t *s, uint8_t cmd)
{
    const st_slot_t *sl = st_sched_slot(s, cmd);
    return sl ? sl->retries : 0;
}

void st_sched_done(st_sched_t *s, uint8_t cmd, st_tx_result_t r, int64_t now_ms)
{
    st_slot_t *sl = find_slot(s, cmd);
    if (!sl) return;

    switch (r) {
    case ST_TX_OK: {
        uint8_t i, lead;
        sl->st.sent++;
        if (sl->retries > 0) sl->st.retried_ok++;
        sl->retries = 0;
        next_period(sl, now_ms);
        /* The lead went out: the texts it leads may follow, unless a text
         * changed after it was encoded (that change needs its own lead). A
         * datagram that carries a text and was sent without its lead (none
         * could go) delivered that text: it is no longer changed either. A
         * text slot waiting for this lead (parked at the lead's pace after a
         * failed attempt) follows at once. */
        for (i = 0; i < s->n_slots && sl->text_gen == s->text_gen; i++) {
            st_slot_t *d = &s->slot[i];
            st_text_slot_t *t;
            const bool led = st_codec_lead(d->cmd, &lead) && lead == cmd;
            if (d == sl || led) {
                while ((t = changed_text(s, d)) != NULL) t->changed = false;
            }
            if (led && d->lead_wait) {
                d->lead_wait = false;
                if (d->due_ms > now_ms) d->due_ms = now_ms;
            }
        }
        break;
    }
    case ST_TX_COLLISION:
        sl->st.collisions++;
        if (sl->retries >= ST_SCHED_MAX_RETRIES) {
            sl->st.dropped++;
            sl->retries = 0;
            next_period(sl, now_ms);
        } else {
            sl->retries++;
        }
        break;
    default: /* NO_ECHO, NOT_READY: no retry */
        sl->st.dropped++;
        sl->retries = 0;
        next_period(sl, now_ms);
        break;
    }
}

const st_slot_t *st_sched_slot(const st_sched_t *s, uint8_t cmd)
{
    uint8_t i;
    for (i = 0; i < s->n_slots; i++) {
        if (s->slot[i].cmd == cmd) return &s->slot[i];
    }
    return NULL;
}

double st_sched_planned_rate(const st_sched_t *s)
{
    double rate = 0.0;
    uint8_t i;
    for (i = 0; i < s->n_slots; i++) {
        const st_slot_t *sl = &s->slot[i];
        if (slot_sendable(sl)) rate += 1000.0 / (double)sl->cfg.period_ms;
    }
    return rate;
}

void st_sched_reset_stats(st_sched_t *s)
{
    uint8_t i;
    for (i = 0; i < s->n_slots; i++) memset(&s->slot[i].st, 0, sizeof(s->slot[i].st));
}

static const char *const k_mode_names[] = {"off", "to_sk", "to_bus", "both", "auto"};

st_once_step_t st_sched_once_step(st_once_result_t last, uint8_t retries, uint8_t max_retries, int64_t now_us,
                                  int64_t expires_us)
{
    switch (last) {
    case ST_ONCE_OK:
        return ST_ONCE_SENT;
    case ST_ONCE_EXPIRED:
        return ST_ONCE_GONE;
    case ST_ONCE_COLLISION:
        if (retries >= max_retries) {
            return ST_ONCE_DROPPED;
        }
        break;
    case ST_ONCE_NONE:
        break;
    default: /* ST_ONCE_FAILED, or anything unknown: never retried */
        return ST_ONCE_DROPPED;
    }
    return now_us < expires_us ? ST_ONCE_ATTEMPT : ST_ONCE_GONE;
}

uint32_t st_sched_no_echo_pause_ms(uint32_t streak)
{
    if (streak <= ST_SCHED_NO_ECHO_STEADY) {
        return ST_SCHED_NO_ECHO_PAUSE_MS;
    }
    uint32_t ms = ST_SCHED_NO_ECHO_PAUSE_MS;
    for (uint32_t i = ST_SCHED_NO_ECHO_STEADY; i < streak && ms < ST_SCHED_NO_ECHO_MAX_MS; i++) {
        ms *= 2;
    }
    return ms < ST_SCHED_NO_ECHO_MAX_MS ? ms : ST_SCHED_NO_ECHO_MAX_MS;
}

bool st_sched_deaf(uint32_t streak, int64_t rx_idle_ms)
{
    return streak >= ST_SCHED_DEAF_STREAK && rx_idle_ms >= ST_SCHED_DEAF_RX_IDLE_MS;
}

st_tx_state_t st_sched_tx_state(bool rx_only, bool bus_held_low, bool deaf, bool no_echo_pause, bool paused)
{
    if (rx_only) return ST_TX_STATE_RX_ONLY;
    if (bus_held_low) return ST_TX_STATE_BUS_HELD_LOW;
    if (deaf) return ST_TX_STATE_DEAF;
    if (no_echo_pause) return ST_TX_STATE_NO_ECHO;
    if (paused) return ST_TX_STATE_PAUSED;
    return ST_TX_STATE_OK;
}

const char *st_tx_state_name(st_tx_state_t s)
{
    switch (s) {
    case ST_TX_STATE_OK: return "ok";
    case ST_TX_STATE_RX_ONLY: return "rx_only";
    case ST_TX_STATE_BUS_HELD_LOW: return "bus_held_low";
    case ST_TX_STATE_DEAF: return "deaf";
    case ST_TX_STATE_NO_ECHO: return "no_echo";
    case ST_TX_STATE_PAUSED: return "paused";
    default: return "?";
    }
}

const char *st_mode_name(st_mode_t m)
{
    if (!mode_valid(m)) return "?";
    return k_mode_names[(int)m];
}

bool st_mode_from_name(const char *name, st_mode_t *out)
{
    int i;
    if (!name) return false;
    for (i = 0; i < 5; i++) {
        if (strcmp(name, k_mode_names[i]) == 0) {
            if (out) *out = (st_mode_t)i;
            return true;
        }
    }
    return false;
}
