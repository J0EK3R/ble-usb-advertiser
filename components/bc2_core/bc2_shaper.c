/**
 * @file bc2_shaper.c
 * @brief Implementation of the advertising shaper, see bc2_shaper.h and docs/protocol.md sections 23-26.
 *
 * Rules in short:
 *  - Direct mode is exactly the pre-1.3 behaviour: virtual set i takes lane i (or the lowest free lane) and the
 *    adapter calls are the same as before.
 *  - Shaped mode leases lanes for slots of SLOT_EVENTS advertising events. Credit only comes from confirmed
 *    completions; every new value needs MIN_SENDS confirmed events before it is considered delivered.
 *  - Everything that silences the stick (stop_all) is immediate and unconditional.
 */
#include <string.h>

#include "bc2_shaper.h"

/* ------------------------------------------------------------------------- */
/* Small helpers                                                              */
/* ------------------------------------------------------------------------- */

/** True if time @p a is strictly before @p b (wrap-safe for differences below 2^31 ms). */
static bool earlier(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b) < 0;
}

/** Number of lanes of the adapter, capped by the compile-time bound. */
static uint8_t lane_count(const bc2_shaper_t *s)
{
    const uint8_t n = s->ble->max_sets(s->ble->ctx);
    return n > BC2_SHAPER_MAX_LANES ? (uint8_t)BC2_SHAPER_MAX_LANES : n;
}

/**
 * True if a failed adapter start / update only waited for the BLE controller reset the adapter runs (task 243b): nothing
 * was changed, nothing failed. The caller keeps the set and asks again at the next service round.
 */
static bool is_deferred(bc2_status_t st, uint16_t rc)
{
    return st == BC2_ERR_BLE_ERROR && rc == BC2_RC_RESETTING;
}

/** Add @p add to the credit of @p v, saturating at 255. */
static void add_credit(bc2_vset_t *v, uint8_t add)
{
    const unsigned sum = (unsigned)v->credit + add;
    v->credit = sum > 255u ? 255u : (uint8_t)sum;
}

/** Forget a virtual set entirely (it must not be on a lane any more). */
static void free_vset(bc2_vset_t *v)
{
    memset(v, 0, sizeof(*v));
    v->lane = -1;
}

/** Reset the bookkeeping of a lane to "nothing on it". The adapter instance state is NOT touched. */
static void lane_release(bc2_shaper_t *s, uint8_t lane)
{
    bc2_lane_t *l = &s->lane[lane];
    if (l->set >= 0) {
        s->vs[l->set].lane = -1;
    }
    l->state = BC2_LANE_IDLE;
    l->set = -1;
    l->slot_counts = false;
}

/**
 * Stop the adapter instance of a lane. A failed stop is retried once; if the controller may still be
 * advertising a chip reset is requested, because silence is more important than the session.
 */
static void lane_stop(bc2_shaper_t *s, uint8_t lane)
{
    if (!s->ble->stop(s->ble->ctx, lane) && !s->ble->stop(s->ble->ctx, lane)) {
        s->resets++;
    }
    lane_release(s, lane);
    s->lane[lane].configured = false;
}

/**
 * A scheduler start on @p lane failed: keep the scheduler away from the lane for BC2_SHAPER_LANE_RETRY_MS and, after
 * BC2_SHAPER_LANE_FAIL_LIMIT failures in a row on this lane or BC2_SHAPER_GLOBAL_FAIL_LIMIT on all lanes together, request a chip reset. The reset is the safety net for any state of
 * the controller / host that only a reboot cures: the endless error loop can no longer persist.
 */
static void lane_start_failed(bc2_shaper_t *s, uint8_t lane, uint32_t now_ms)
{
    bc2_lane_t *l = &s->lane[lane];
    s->stats->ble_errors++;
    l->retry_at_ms = now_ms + BC2_SHAPER_LANE_RETRY_MS;
    l->retry_wait = true;
    const bool lane_limit = ++l->fail_streak >= BC2_SHAPER_LANE_FAIL_LIMIT;
    const bool global_limit = ++s->fail_run >= BC2_SHAPER_GLOBAL_FAIL_LIMIT;
    if (lane_limit || global_limit) {
        l->fail_streak = 0;
        s->fail_run = 0;
        if (s->breaker_resets < 255u) {
            s->breaker_resets++;                  /* consumed by the core: hard reset (unless suspended) */
        }
        if (s->lane_resets < 0xFFFFu) {
            s->lane_resets++;
        }
    }
}

/** True if the scheduler may start something on @p lane now (idle and not in its back-off after a failure). */
static bool lane_available(const bc2_shaper_t *s, uint8_t lane, uint32_t now_ms)
{
    const bc2_lane_t *l = &s->lane[lane];
    return l->state == BC2_LANE_IDLE && !(l->retry_wait && earlier(now_ms, l->retry_at_ms));
}

/** Count the sets of the host view (running) and of the pending stops. */
static void count_sets(const bc2_shaper_t *s, unsigned *running, unsigned *stopping)
{
    *running = 0;
    *stopping = 0;
    for (unsigned i = 0; i < BC2_SHAPER_MAX_VSETS; i++) {
        if (s->vs[i].active) {
            if (s->vs[i].stopping) {
                (*stopping)++;
            } else {
                (*running)++;
            }
        }
    }
}

/* ------------------------------------------------------------------------- */
/* Starting lanes                                                             */
/* ------------------------------------------------------------------------- */

/** Fill the key that decides whether an adapter instance can be reused for the next slot. */
static void make_key(const bc2_set_params_t *p, uint8_t key[4])
{
    key[0] = p->flags;
    key[1] = (uint8_t)p->tx_power;
    key[2] = p->chan_map;
    key[3] = (uint8_t)(p->interval_spread & 0xFFu);
}

/**
 * Start virtual set @p id on @p lane. @p slot selects a limited slot (interval 20 ms, SLOT_EVENTS events) or an
 * unlimited direct start with the host interval. On success the lane and the set are bound.
 */
static bc2_status_t start_on_lane(bc2_shaper_t *s, uint8_t lane, uint8_t id, bool slot, const bc2_tuning_t *t,
                                  uint32_t now_ms, int8_t *applied_tx, uint16_t *rc)
{
    bc2_vset_t *v = &s->vs[id];
    bc2_lane_t *l = &s->lane[lane];
    bc2_set_params_t p = {.flags = v->flags, .interval = slot ? BC2_SHAPER_SLOT_INTERVAL : v->interval,
                          .tx_power = v->tx_power, .mfr_id = v->mfr_id, .data_len = v->data_len,
                          .data = v->data, .chan_map = t->chan_map, .interval_spread = t->interval_spread,
                          .max_events = slot ? t->slot_events : 0u};
    uint8_t key[4];
    make_key(&p, key);
    /* An existing instance with the identical configuration only needs new data and a start. */
    p.reuse = l->configured && memcmp(key, l->profile_key, sizeof(key)) == 0 && l->cfg_interval == p.interval;

    int8_t tx = p.tx_power;
    uint16_t dummy_rc = 0;
    uint16_t *rcp = rc != NULL ? rc : &dummy_rc;
    *rcp = 0;
    const bc2_status_t st = s->ble->start(s->ble->ctx, lane, &p, &tx, rcp);
    if (st != BC2_OK) {
        l->configured = false;                    /* the adapter removes the instance after a failed start */
        if (is_deferred(st, *rcp)) {
            return st;                            /* waiting for the controller reset: not a failure of the lane */
        }
        if (s->lane_fail[lane] < 255u) {
            s->lane_fail[lane]++;                 /* diagnostics: which lane keeps failing */
        }
        return st;
    }
    l->configured = true;
    l->fail_streak = 0;                           /* a start worked: the lane is healthy (circuit breaker) */
    s->fail_run = 0;
    l->retry_wait = false;
    memcpy(l->profile_key, key, sizeof(key));
    l->cfg_interval = p.interval;
    l->state = slot ? BC2_LANE_SLOT : BC2_LANE_DIRECT;
    l->set = (int8_t)id;
    l->slot_counts = true;
    l->events = p.max_events;
    l->slot_deadline_ms = now_ms + (uint32_t)p.max_events * BC2_SHAPER_EVENT_MAX_MS + BC2_SHAPER_SLOT_MARGIN_MS;
    v->lane = (int8_t)lane;
    s->last_applied_tx = tx;
    s->tx_known = true;
    if (applied_tx != NULL) {
        *applied_tx = tx;
    }
    return BC2_OK;
}

/**
 * Choose a free lane for a direct start: lane == id if free, otherwise the lowest free one.
 * @return lane number or -1
 */
static int find_free_lane(const bc2_shaper_t *s, uint8_t id, uint32_t now_ms)
{
    const uint8_t n = lane_count(s);
    if (id < n && lane_available(s, id, now_ms)) {
        return id;
    }
    for (uint8_t i = 0; i < n; i++) {
        if (lane_available(s, i, now_ms)) {
            return i;
        }
    }
    return -1;
}

/**
 * Direct start: choose a lane for @p id like find_free_lane(), but never hand out a lane that another waiting set needs.
 * Direct sets that have no lane yet (they wait for the BLE controller reset to finish, see assign_direct()) will take
 * the free lanes first; without this rule a newcomer could take "their" lane and leave them without one for good.
 * @return lane number or -1
 */
static int find_lane_for_new(const bc2_shaper_t *s, uint8_t id, uint32_t now_ms)
{
    unsigned waiting = 0;
    unsigned free_lanes = 0;
    for (unsigned i = 0; i < BC2_SHAPER_MAX_VSETS; i++) {
        if (i != id && s->vs[i].active && !s->vs[i].stopping && s->vs[i].lane < 0) {
            waiting++;
        }
    }
    for (uint8_t i = 0; i < lane_count(s); i++) {
        if (lane_available(s, i, now_ms)) {
            free_lanes++;
        }
    }
    return free_lanes > waiting ? find_free_lane(s, id, now_ms) : -1;
}

/** Store a SET_START in the entry of @p id (takes over an entry that is still flushing a stop). */
static void store_start(bc2_shaper_t *s, uint8_t id, const bc2_set_params_t *p, uint32_t now_ms)
{
    bc2_vset_t *v = &s->vs[id];
    const int8_t keep_lane = v->active ? v->lane : (int8_t)-1;   /* a flushing stop may still sit on a lane */
    memset(v, 0, sizeof(*v));
    v->active = true;
    v->flags = p->flags;
    v->interval = p->interval;
    v->tx_power = p->tx_power;
    v->mfr_id = p->mfr_id;
    v->data_len = p->data_len;
    memcpy(v->data, p->data, p->data_len);
    v->lane = keep_lane;
    v->last_served_ms = now_ms;
    if (keep_lane >= 0) {
        s->lane[keep_lane].slot_counts = false;   /* the running slot carries the old data: no credit for it */
    }
    s->dropped_mask = (uint16_t)(s->dropped_mask & ~(1u << id));
}

/* ------------------------------------------------------------------------- */
/* Mode switch                                                                */
/* ------------------------------------------------------------------------- */

/** Enter shaped mode: every direct lane is stopped once, its set waits for a slot (credit 0 = new value). */
static void enter_shaped(bc2_shaper_t *s, uint32_t now_ms)
{
    s->shaped = true;
    s->leave_timer = false;
    for (uint8_t i = 0; i < lane_count(s); i++) {
        if (s->lane[i].state == BC2_LANE_DIRECT) {
            bc2_vset_t *v = &s->vs[s->lane[i].set];
            v->credit = 0;
            v->last_served_ms = now_ms;
            lane_stop(s, i);
        }
    }
}

/** Evaluate the mode switch from the tuning and the set counts (hysteresis on the way back). */
static void update_mode(bc2_shaper_t *s, const bc2_tuning_t *t, uint32_t now_ms)
{
    unsigned running, stopping;
    count_sets(s, &running, &stopping);
    if (!s->shaped) {
        if (t->shaper_mode == 2u && running + stopping > 0) {
            enter_shaped(s, now_ms);
        }
        return;
    }
    const bool can_leave = t->shaper_mode != 2u && running <= lane_count(s) && stopping == 0;
    if (!can_leave) {
        s->leave_timer = false;
    } else if (!s->leave_timer) {
        s->leave_timer = true;
        s->leave_since_ms = now_ms;
    } else if ((uint32_t)(now_ms - s->leave_since_ms) >= BC2_SHAPER_LEAVE_HOLD_MS) {
        s->shaped = false;                        /* slots in flight are rebound when they complete */
        s->leave_timer = false;
    }
}

/* ------------------------------------------------------------------------- */
/* Scheduler steps                                                            */
/* ------------------------------------------------------------------------- */

/** Step 1: completed slots give credit and free their lane. */
static void drain_completions(bc2_shaper_t *s, uint32_t now_ms)
{
    if (s->ble->take_done == NULL) {
        return;
    }
    uint8_t lane = 0;
    while (s->ble->take_done(s->ble->ctx, &lane)) {
        if (lane >= BC2_SHAPER_MAX_LANES || s->lane[lane].state != BC2_LANE_SLOT) {
            continue;                             /* late event of a lane that was stopped meanwhile */
        }
        bc2_vset_t *v = &s->vs[s->lane[lane].set];
        if (s->lane[lane].slot_counts) {
            add_credit(v, s->lane[lane].events);
        }
        v->last_served_ms = now_ms;
        v->fail_streak = 0;
        s->stats->shaper_completes++;
        lane_release(s, lane);
    }
}

/** Step 2: a slot without completion is stopped by the shaper, so a lost event never leaves a telegram on air. */
static void check_deadlines(bc2_shaper_t *s, uint32_t now_ms)
{
    for (uint8_t i = 0; i < lane_count(s); i++) {
        bc2_lane_t *l = &s->lane[i];
        if (l->state == BC2_LANE_SLOT && earlier(l->slot_deadline_ms, now_ms)) {
            s->vs[l->set].last_served_ms = now_ms;   /* served as far as we know, but without credit */
            lane_stop(s, i);
            s->stats->shaper_slot_timeouts++;
        }
    }
}

/** Step 3: pending stops that were delivered (or waited too long) disappear. */
static void free_finished_stops(bc2_shaper_t *s, const bc2_tuning_t *t, uint32_t now_ms)
{
    for (unsigned i = 0; i < BC2_SHAPER_MAX_VSETS; i++) {
        bc2_vset_t *v = &s->vs[i];
        if (!v->active || !v->stopping || v->lane >= 0) {
            continue;
        }
        if (v->credit >= t->min_sends) {
            free_vset(v);
        } else if ((uint32_t)(now_ms - v->stop_since_ms) > BC2_SHAPER_STOP_FLUSH_MAX_MS) {
            s->stats->shaper_stop_late++;
            free_vset(v);
        }
    }
}

/** Priority class of a waiting set: 3 pending stop, 2 hot or aged, 1 idle. */
static unsigned priority_class(const bc2_vset_t *v, const bc2_tuning_t *t, uint32_t now_ms)
{
    const bool hot = v->credit < t->min_sends;
    if (v->stopping && hot) {
        return 3;
    }
    if (hot || (uint32_t)(now_ms - v->last_served_ms) >= t->max_age_ms) {
        return 2;
    }
    return 1;
}

/** Distance of @p id from the round-robin pointer (0 = the id the pointer sits on), modulo the table size. */
static unsigned rr_distance(const bc2_shaper_t *s, unsigned id)
{
    return (id - s->rr_next) & (BC2_SHAPER_MAX_VSETS - 1u);
}

/**
 * Best waiting set: highest class, then least recently served, then the next id after the one picked last
 * (a round-robin pointer, because completions of parallel lanes often arrive in the same millisecond).
 * @return id or -1
 */
static int pick_candidate(const bc2_shaper_t *s, const bc2_tuning_t *t, uint32_t now_ms)
{
    int best = -1;
    unsigned best_class = 0;
    for (unsigned i = 0; i < BC2_SHAPER_MAX_VSETS; i++) {
        const bc2_vset_t *v = &s->vs[i];
        if (!v->active || v->lane >= 0) {
            continue;
        }
        const unsigned cls = priority_class(v, t, now_ms);
        const bool older = earlier(v->last_served_ms, s->vs[best < 0 ? 0 : best].last_served_ms);
        const bool tie = v->last_served_ms == s->vs[best < 0 ? 0 : best].last_served_ms;
        if (best < 0 || cls > best_class ||
            (cls == best_class && (older || (tie && rr_distance(s, i) < rr_distance(s, (unsigned)best))))) {
            best = (int)i;
            best_class = cls;
        }
    }
    return best;
}

/** Drop a set after repeated failures; the core reports it as EVT_SET_STOPPED. */
static void drop_vset(bc2_shaper_t *s, uint8_t id)
{
    free_vset(&s->vs[id]);
    s->dropped_mask = (uint16_t)(s->dropped_mask | (1u << id));
}

/** Step 5 (direct mode): every running set that has no lane yet (after leaving shaped mode) gets one. */
static void assign_direct(bc2_shaper_t *s, const bc2_tuning_t *t, uint32_t now_ms)
{
    for (uint8_t i = 0; i < BC2_SHAPER_MAX_VSETS; i++) {
        bc2_vset_t *v = &s->vs[i];
        if (!v->active || v->lane >= 0) {
            continue;
        }
        const int lane = find_free_lane(s, i, now_ms);
        if (lane < 0) {
            continue;                             /* a slot is still finishing, try again at its completion */
        }
        uint16_t rc = 0;
        const bc2_status_t st = start_on_lane(s, (uint8_t)lane, i, false, t, now_ms, NULL, &rc);
        if (is_deferred(st, rc)) {
            return;                               /* controller reset running: every other start waits too, ask again later */
        }
        if (st != BC2_OK) {
            lane_start_failed(s, (uint8_t)lane, now_ms);
            drop_vset(s, i);
        }
    }
}

/** Step 6 (shaped mode): every idle lane gets the best waiting set for one slot. */
static void fill_slots(bc2_shaper_t *s, const bc2_tuning_t *t, uint32_t now_ms)
{
    for (uint8_t lane = 0; lane < lane_count(s); lane++) {
        if (!lane_available(s, lane, now_ms)) {
            continue;                             /* busy, or backing off after a failed start */
        }
        const int id = pick_candidate(s, t, now_ms);
        if (id < 0) {
            return;                               /* nothing waiting */
        }
        bc2_vset_t *v = &s->vs[id];
        s->rr_next = (uint8_t)(((unsigned)id + 1u) % BC2_SHAPER_MAX_VSETS);
        const uint32_t gap = (uint32_t)(now_ms - v->last_served_ms);
        uint16_t rc = 0;
        const bc2_status_t st = start_on_lane(s, lane, (uint8_t)id, true, t, now_ms, NULL, &rc);
        if (st == BC2_OK) {
            s->stats->shaper_slots++;
            if (gap > s->stats->shaper_gap_ms_max) {
                s->stats->shaper_gap_ms_max = gap;
            }
            continue;
        }
        if (is_deferred(st, rc)) {
            return;                               /* controller reset running: no ble_error, no back-off, no fail_streak */
        }
        lane_start_failed(s, lane, now_ms);
        v->last_served_ms = now_ms;               /* let the others have their turn before retrying */
        if (++v->fail_streak >= BC2_SHAPER_FAIL_LIMIT) {
            drop_vset(s, (uint8_t)id);
        }
    }
}

/* ------------------------------------------------------------------------- */
/* Public API                                                                 */
/* ------------------------------------------------------------------------- */

void bc2_shaper_init(bc2_shaper_t *s, const bc2_ble_ops_t *ble, bc2_stats_t *stats)
{
    memset(s, 0, sizeof(*s));
    s->ble = ble;
    s->stats = stats;
    bc2_shaper_reset(s);
}

void bc2_shaper_reset(bc2_shaper_t *s)
{
    for (unsigned i = 0; i < BC2_SHAPER_MAX_LANES; i++) {
        memset(&s->lane[i], 0, sizeof(s->lane[i]));
        s->lane[i].set = -1;
    }
    for (unsigned i = 0; i < BC2_SHAPER_MAX_VSETS; i++) {
        free_vset(&s->vs[i]);
    }
    s->shaped = false;
    s->leave_timer = false;
    s->tx_known = false;
    s->dropped_mask = 0;
    s->rr_next = 0;
}

bc2_status_t bc2_shaper_start(bc2_shaper_t *s, uint8_t id, const bc2_set_params_t *p, const bc2_tuning_t *t,
                              int8_t *applied_tx, uint16_t *rc, uint32_t now_ms)
{
    uint16_t local_rc = 0;
    if (rc == NULL) {
        rc = &local_rc;
    }
    if (!s->shaped && t->shaper_mode == 2u) {
        enter_shaped(s, now_ms);
    }
    if (!s->shaped) {
        const int lane = find_lane_for_new(s, id, now_ms);
        if (lane >= 0) {
            store_start(s, id, p, now_ms);       /* direct: exactly today's adapter call */
            bc2_status_t st = start_on_lane(s, (uint8_t)lane, id, false, t, now_ms, applied_tx, rc);
            if (is_deferred(st, *rc)) {
                /* The BLE controller is being reset right now. The set is accepted and started by assign_direct()
                 * when the sync is back (the host gets its ACK and a set that runs a few ms later, not a BLE error). */
                *applied_tx = s->tx_known ? s->last_applied_tx : p->tx_power;
                st = BC2_OK;
            } else if (st != BC2_OK) {
                free_vset(&s->vs[id]);
            } else {
                s->vs[id].tx_power = *applied_tx;  /* restarts (update mode 1) use the applied power */
            }
            return st;
        }
        if (t->shaper_mode == 0u) {
            return BC2_ERR_NO_RESOURCES;
        }
        enter_shaped(s, now_ms);                  /* no free lane: from now on the lanes are shared */
    }
    store_start(s, id, p, now_ms);
    *applied_tx = s->tx_known ? s->last_applied_tx : p->tx_power;
    return BC2_OK;
}

bc2_status_t bc2_shaper_update(bc2_shaper_t *s, uint8_t id, uint16_t mfr_id, const uint8_t *data, uint8_t len,
                               const bc2_tuning_t *t, uint16_t *rc, uint32_t now_ms)
{
    bc2_vset_t *v = &s->vs[id];
    if (s->shaped) {
        v->mfr_id = mfr_id;
        v->data_len = len;
        memcpy(v->data, data, len);
        v->credit = 0;                            /* a new value has to be confirmed on air again */
        if (v->lane >= 0) {
            /* The set is on air right now: change the data in place (best effort), this slot does not count. */
            uint16_t ignored = 0;
            s->lane[v->lane].slot_counts = false;
            (void)s->ble->update(s->ble->ctx, (uint8_t)v->lane, mfr_id, data, len, &ignored);
        }
        return BC2_OK;
    }
    if (v->lane < 0) {
        /* Direct mode but no lane yet (just left shaped mode, a slot is still finishing): the new data is
         * used when the set gets its lane. */
        v->mfr_id = mfr_id;
        v->data_len = len;
        memcpy(v->data, data, len);
        return BC2_OK;
    }
    const uint8_t lane = (uint8_t)v->lane;
    if (t->update_mode != 1u) {
        const bc2_status_t st = s->ble->update(s->ble->ctx, lane, mfr_id, data, len, rc);
        if (st == BC2_OK || is_deferred(st, *rc)) {
            /* Deferred: the BLE controller is being reset, the set restarts with this data when the sync is back. */
            v->mfr_id = mfr_id;
            v->data_len = len;
            memcpy(v->data, data, len);
        }
        return is_deferred(st, *rc) ? BC2_OK : st;
    }
    /* Update mode 1: stop and start again with the new data and the parameters the set was started with. */
    v->mfr_id = mfr_id;
    v->data_len = len;
    memcpy(v->data, data, len);
    if (!s->ble->stop(s->ble->ctx, lane)) {
        s->resets++;                              /* may still be advertising: silence first */
    }
    s->lane[lane].configured = false;
    lane_release(s, lane);
    const bc2_status_t st = start_on_lane(s, lane, id, false, t, now_ms, NULL, rc);
    if (is_deferred(st, *rc)) {
        return BC2_OK;                            /* controller reset running: assign_direct() starts the set afterwards */
    }
    if (st != BC2_OK) {
        free_vset(v);                             /* the set is gone */
    }
    return st;
}

void bc2_shaper_stop(bc2_shaper_t *s, uint8_t id, const bc2_tuning_t *t, uint32_t now_ms)
{
    bc2_vset_t *v = &s->vs[id];
    if (!s->shaped) {
        if (v->lane >= 0) {
            lane_stop(s, (uint8_t)v->lane);
        }
        free_vset(v);
        return;
    }
    v->stopping = true;                           /* the last data is flushed first, see free_finished_stops() */
    v->stop_since_ms = now_ms;
    if (v->lane < 0 && v->credit >= t->min_sends) {
        free_vset(v);                             /* nothing left to deliver */
    }
}

void bc2_shaper_stop_all(bc2_shaper_t *s)
{
    for (uint8_t i = 0; i < lane_count(s); i++) {
        if (s->lane[i].state != BC2_LANE_IDLE || s->lane[i].configured) {
            lane_stop(s, i);
        }
    }
    bc2_shaper_reset(s);                          /* pending stops are lost on purpose: silence beats delivery */
}

int bc2_shaper_on_failure(bc2_shaper_t *s, uint8_t lane, uint8_t reason)
{
    if (lane >= BC2_SHAPER_MAX_LANES || s->lane[lane].state == BC2_LANE_IDLE) {
        return -1;
    }
    const int id = s->lane[lane].set;
    if (reason == BC2_FAILURE_CTRL_RESET) {
        /* The adapter reset the BLE controller: the instance is gone, the set is fine. A direct set keeps its entry
         * (parameters and the latest data) and gets a lane again from assign_direct() as soon as the host is synced,
         * so the host never sees EVT_SET_STOPPED for it. A slot set simply waits for its next slot; the reset is not
         * counted as a failure of the set (fail_streak). A set whose stop is pending stays "stopping" and is flushed or
         * dropped by the usual rules, so a stop is never undone. */
        if (s->lane[lane].state == BC2_LANE_DIRECT) {
            lane_release(s, lane);
            s->lane[lane].configured = false;
        } else {
            lane_stop(s, lane);
        }
        return -1;
    }
    if (s->lane[lane].state == BC2_LANE_DIRECT) {
        lane_release(s, lane);                    /* the adapter already marked the instance as gone */
        s->lane[lane].configured = false;
        free_vset(&s->vs[id]);
        return id;
    }
    bc2_vset_t *v = &s->vs[id];
    lane_stop(s, lane);                           /* unknown state of the instance: make sure it is silent */
    if (++v->fail_streak >= BC2_SHAPER_FAIL_LIMIT) {
        free_vset(v);
        return id;
    }
    return -1;
}

int bc2_shaper_take_dropped(bc2_shaper_t *s)
{
    for (unsigned i = 0; i < BC2_SHAPER_MAX_VSETS; i++) {
        if ((s->dropped_mask & (1u << i)) != 0) {
            s->dropped_mask = (uint16_t)(s->dropped_mask & ~(1u << i));
            return (int)i;
        }
    }
    return -1;
}

bool bc2_shaper_take_breaker_reset(bc2_shaper_t *s)
{
    if (s->breaker_resets == 0) {
        return false;
    }
    s->breaker_resets--;
    return true;
}

bool bc2_shaper_take_reset(bc2_shaper_t *s)
{
    if (s->resets == 0) {
        return false;
    }
    s->resets--;
    return true;
}

void bc2_shaper_service(bc2_shaper_t *s, const bc2_tuning_t *t, uint32_t now_ms)
{
    drain_completions(s, now_ms);
    check_deadlines(s, now_ms);
    free_finished_stops(s, t, now_ms);
    update_mode(s, t, now_ms);
    if (s->shaped) {
        fill_slots(s, t, now_ms);
    } else {
        assign_direct(s, t, now_ms);
    }
}

void bc2_shaper_fill_diag(const bc2_shaper_t *s, bc2_diag_t *diag)
{
    for (unsigned i = 0; i < BC2_SHAPER_MAX_LANES && i < BC2_DIAG_LANES; i++) {
        diag->lane_fail[i] = s->lane_fail[i];
    }
    diag->lane_resets = s->lane_resets;
}

bool bc2_shaper_shaped(const bc2_shaper_t *s)
{
    return s->shaped;
}
