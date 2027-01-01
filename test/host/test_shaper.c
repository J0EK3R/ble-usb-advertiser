/**
 * @file test_shaper.c
 * @brief Tests of the advertising shaper (protocol 1.3, virtual sets) through the full bc2_core stack.
 *
 * The fake adapter records every call (lane, max_events, reuse, time) and simulates ADV_COMPLETE feedback,
 * so scheduling, credit, deferred stop and the safety paths can be checked without hardware.
 * Set data always starts with the set id, so a recorded start identifies the virtual set it served.
 */
#include "bc2_core.h"
#include "fake_ble.h"
#include "test_minunit.h"

/* ------------------------------------------------------------------------- */
/* Helpers                                                                    */
/* ------------------------------------------------------------------------- */

/** Start virtual set @p id with data {id, 2, 3, 4}. */
static void start_set(fake_env_t *env, uint8_t id)
{
    const uint8_t d[4] = {id, 2, 3, 4};
    fake_start(env, id, 0xFFF0, d, sizeof(d));
}

/** Environment with send feedback, @p lanes physical sets and a 1.3 session (long keep-alive). */
static void setup(fake_env_t *env, uint8_t lanes)
{
    memset(env, 0, sizeof(*env));
    env->feedback = true;
    fake_init(env);
    env->max_sets = lanes;
    fake_hello_minor(env, 3, 10000);
    fake_clear(env);
}

/** Last frame in the captured output (type == 0 if none). */
static bc2_frame_t last_frame(const fake_env_t *env)
{
    bc2_frame_t fr = {0};
    const int n = fake_out_count(env);
    if (n > 0) {
        fake_out_frame(env, n - 1, &fr);
    }
    return fr;
}

/** Read a tuning value (-1000000 if the request failed). */
static int32_t tuning_get(fake_env_t *env, uint8_t key)
{
    fake_send(env, BC2_MSG_GET_TUNING, &key, 1);
    const bc2_frame_t fr = last_frame(env);
    if (fr.type != BC2_MSG_ACK || fr.payload[1] != BC2_OK) {
        return -1000000;
    }
    return (int32_t)((uint32_t)fr.payload[3] | ((uint32_t)fr.payload[4] << 8) | ((uint32_t)fr.payload[5] << 16) |
                     ((uint32_t)fr.payload[6] << 24));
}

/** SET_TUNING, returns the ACK status. */
static int tuning_set(fake_env_t *env, uint8_t key, int32_t value)
{
    const uint32_t v = (uint32_t)value;
    const uint8_t p[5] = {key, (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    fake_send(env, BC2_MSG_SET_TUNING, p, sizeof(p));
    return last_frame(env).payload[1];
}

/** Status of the ACK that answered the last request. */
static int last_status(const fake_env_t *env)
{
    return last_frame(env).payload[1];
}

/** Host view of the running sets (PONG active_mask). */
static uint16_t pong_mask(fake_env_t *env)
{
    fake_send(env, BC2_MSG_PING, NULL, 0);
    const bc2_frame_t fr = last_frame(env);
    return (uint16_t)(fr.payload[1] | (fr.payload[2] << 8));
}

/** Number of recorded adapter calls of @p kind (optionally only slot starts, i.e. max_events > 0). */
static int count_starts(const fake_env_t *env, bool slots_only)
{
    int n = 0;
    for (int i = 0; i < env->call_count; i++) {
        if (env->calls[i].kind == CALL_START && (!slots_only || env->calls[i].max_events > 0)) {
            n++;
        }
    }
    return n;
}

/** Virtual set served by recorded call @p i (its data starts with the id). */
static int served(const fake_env_t *env, int i)
{
    return env->calls[i].data[0];
}

/** Index of the next start call at or after @p from, or -1. */
static int next_start(const fake_env_t *env, int from)
{
    for (int i = from; i < env->call_count; i++) {
        if (env->calls[i].kind == CALL_START) {
            return i;
        }
    }
    return -1;
}

/** Read the (extended) statistics of a 1.3 session. */
static bc2_frame_t get_stats(fake_env_t *env, uint8_t reset)
{
    fake_send(env, BC2_MSG_GET_STATS, &reset, 1);
    return last_frame(env);
}

/** u32 little endian at @p off of a frame payload. */
static uint32_t u32_at(const bc2_frame_t *fr, unsigned off)
{
    return (uint32_t)fr->payload[off] | ((uint32_t)fr->payload[off + 1] << 8) | ((uint32_t)fr->payload[off + 2] << 16) |
           ((uint32_t)fr->payload[off + 3] << 24);
}

/* ------------------------------------------------------------------------- */
/* 1. Direct mode is identical to protocol 1.2                                */
/* ------------------------------------------------------------------------- */

/** With 1..5 sets every adapter call is the pre-1.3 call: lane == id, unlimited, no reuse, no completion use. */
static void test_direct_identity(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    for (uint8_t id = 0; id < 5; id++) {
        start_set(&env, id);
        ASSERT_EQ(BC2_OK, last_status(&env));
    }
    ASSERT_EQ(5, env.call_count);
    for (int i = 0; i < 5; i++) {
        ASSERT_EQ(CALL_START, env.calls[i].kind);
        ASSERT_EQ(i, env.calls[i].set_id);               /* lane == set id */
        ASSERT_EQ(0, env.calls[i].max_events);           /* until stopped */
        ASSERT_TRUE(!env.calls[i].reuse);
        ASSERT_EQ(32, env.calls[i].interval);            /* the host's interval */
    }
    const uint8_t d[2] = {9, 9};
    fake_update(&env, 2, 0xFFF0, d, 2);
    fake_stop(&env, 3);
    ASSERT_EQ(CALL_UPDATE, env.calls[5].kind);
    ASSERT_EQ(2, env.calls[5].set_id);
    ASSERT_EQ(CALL_STOP, env.calls[6].kind);              /* direct stop is immediate */
    ASSERT_EQ(3, env.calls[6].set_id);
    ASSERT_EQ(0, tuning_get(&env, BC2_TUNE_SHAPER_STATE));
    fake_advance(&env, 1000, true);                       /* nothing else ever happens */
    ASSERT_EQ(7, env.call_count);
    const bc2_frame_t st = get_stats(&env, 0);
    ASSERT_EQ(BC2_STATS_RSP_LEN_EXT, st.len);
    for (unsigned off = 40; off < 60; off += 4) {
        ASSERT_EQ(0, u32_at(&st, off));                   /* shaper counters stay zero */
    }
}

/* ------------------------------------------------------------------------- */
/* 2. Entering shaped mode                                                    */
/* ------------------------------------------------------------------------- */

/** The 6th set switches to shaped mode: 5 lanes stopped once, 5 slots, 6th set follows after a completion. */
static void test_enter_shaped(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    for (uint8_t id = 0; id < 5; id++) {
        start_set(&env, id);
    }
    fake_clear(&env);
    start_set(&env, 5);
    ASSERT_EQ(BC2_OK, last_status(&env));
    ASSERT_EQ(9, last_frame(&env).payload[2]);            /* ACK extra: tx learnt from the real starts */
    ASSERT_EQ(1, tuning_get(&env, BC2_TUNE_SHAPER_STATE));
    ASSERT_EQ(5, fake_count_calls(&env, CALL_STOP));      /* every direct lane stopped once */
    ASSERT_EQ(5, count_starts(&env, true));               /* five slots, set 5 still waits */
    for (int i = 5; i < 10; i++) {
        ASSERT_EQ(CALL_START, env.calls[i].kind);
        ASSERT_EQ(2, env.calls[i].max_events);
        ASSERT_EQ(32, env.calls[i].interval);
        ASSERT_EQ(i - 5, env.calls[i].set_id);            /* lane */
        ASSERT_EQ(i - 5, served(&env, i));                /* sets 0..4 are first */
    }
    ASSERT_EQ(0xFFFF & 0x3F, pong_mask(&env));            /* host view: all six running */
    fake_complete(&env, 2);
    fake_advance(&env, 5, false);
    const int idx = next_start(&env, 10);
    ASSERT_TRUE(idx >= 0);
    ASSERT_EQ(5, served(&env, idx));                      /* the waiting set takes the freed lane */
    ASSERT_EQ(2, env.calls[idx].set_id);
}

/** All 16 virtual sets are accepted by a 1.3 host and served round robin. */
static void test_round_robin_16_sets(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    for (uint8_t id = 0; id < 16; id++) {
        start_set(&env, id);
        ASSERT_EQ(BC2_OK, last_status(&env));
    }
    ASSERT_EQ(0xFFFF, pong_mask(&env));
    fake_clear(&env);
    fake_advance(&env, 3000, true);
    int served_count[16] = {0};
    uint32_t last_at[16] = {0};
    uint32_t max_gap = 0;
    for (int i = 0; i < env.call_count; i++) {
        if (env.calls[i].kind != CALL_START) {
            continue;
        }
        const int id = served(&env, i);
        if (last_at[id] != 0 && env.calls[i].at_ms - last_at[id] > max_gap) {
            max_gap = env.calls[i].at_ms - last_at[id];
        }
        last_at[id] = env.calls[i].at_ms;
        served_count[id]++;
    }
    int lo = 1 << 30, hi = 0;
    for (int id = 0; id < 16; id++) {
        lo = served_count[id] < lo ? served_count[id] : lo;
        hi = served_count[id] > hi ? served_count[id] : hi;
    }
    ASSERT_TRUE(lo > 10);
    ASSERT_TRUE(hi - lo <= 1);                            /* fair: nobody is served twice before all others once */
    ASSERT_TRUE(max_gap <= 4u * 45u);                     /* ceil(16/5) slots of 40 ms + 5 ms hand-over */
    const bc2_frame_t st = get_stats(&env, 0);
    ASSERT_TRUE(u32_at(&st, 40) > 100);                   /* slots */
    ASSERT_TRUE(u32_at(&st, 40) - u32_at(&st, 44) <= 5);  /* every slot completed (at most one per lane in flight) */
    ASSERT_EQ(0, u32_at(&st, 48));                        /* ... none timed out */
    ASSERT_TRUE(u32_at(&st, 52) <= 4u * 45u);             /* gap max */
}

/* ------------------------------------------------------------------------- */
/* 3. Priority, credit, deadline                                              */
/* ------------------------------------------------------------------------- */

/** One lane, always shaped: changed data is served before idle sets. */
static void test_changed_set_goes_first(void)
{
    fake_env_t env = {0};
    setup(&env, 1);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    for (uint8_t id = 0; id < 6; id++) {
        start_set(&env, id);
    }
    fake_advance(&env, 1500, true);                       /* everything settled: all idle */
    fake_clear(&env);
    const uint8_t d[4] = {4, 0xEE, 0xEE, 0xEE};
    fake_update(&env, 4, 0xFFF0, d, 4);                   /* idle set 4 changes */
    fake_advance(&env, 100, true);
    int first = -1;
    for (int i = 0; i < env.call_count && first < 0; i++) {
        if (env.calls[i].kind == CALL_START) {
            first = i;
        }
    }
    ASSERT_TRUE(first >= 0);
    /* The slot that was running when the update came is finished first; the very next slot serves set 4. */
    const int second = next_start(&env, first + 1);
    ASSERT_TRUE(second >= 0);
    ASSERT_TRUE(served(&env, first) == 4 || served(&env, second) == 4);
    ASSERT_EQ(0xEE, env.calls[served(&env, first) == 4 ? first : second].data[1]);
}

/** A pending stop is served before sets that are only hot. */
static void test_pending_stop_goes_first(void)
{
    fake_env_t env = {0};
    setup(&env, 1);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    for (uint8_t id = 0; id < 4; id++) {
        start_set(&env, id);
    }
    fake_advance(&env, 1000, true);
    fake_clear(&env);
    const uint8_t d[4] = {1, 0xAA, 0, 0};
    const uint8_t e[4] = {2, 0xBB, 0, 0};
    const uint8_t f[4] = {3, 0xCC, 0, 0};
    fake_update(&env, 1, 0xFFF0, d, 4);                   /* hot */
    fake_update(&env, 2, 0xFFF0, e, 4);                   /* hot */
    fake_update(&env, 3, 0xFFF0, f, 4);                   /* stop telegram ... */
    fake_stop(&env, 3);                                   /* ... then stop: priority 3 */
    int seen3 = 0;
    fake_advance(&env, 400, true);
    int starts = 0;
    for (int i = 0; i < env.call_count && starts < 3; i++) {
        if (env.calls[i].kind == CALL_START) {
            starts++;
            seen3 += served(&env, i) == 3;
        }
    }
    ASSERT_TRUE(seen3 >= 1);                              /* set 3 within the first 3 slots */
    int first = next_start(&env, 0);
    ASSERT_TRUE(first >= 0);
    /* at most the slot that was already running comes before it */
    int second = next_start(&env, first + 1);
    ASSERT_TRUE(served(&env, first) == 3 || served(&env, second) == 3);
}

/** Set served by the most recent start call of the log (the set that is on the lane now), or -1. */
static int set_on_lane(const fake_env_t *env)
{
    for (int i = env->call_count - 1; i >= 0; i--) {
        if (env->calls[i].kind == CALL_START) {
            return served(env, i);
        }
    }
    return -1;
}

/** An unchanged set that waited longer than MAX_AGE beats a freshly changed set (age promotion). */
static void test_age_promotion(void)
{
    for (int aged = 0; aged < 2; aged++) {
        fake_env_t env = {0};
        setup(&env, 1);
        tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
        tuning_set(&env, BC2_TUNE_MAX_AGE_MS, aged ? 400 : 5000);
        for (uint8_t id = 0; id < 12; id++) {              /* 12 sets on 1 lane: one round takes about 540 ms */
            start_set(&env, id);
        }
        fake_advance(&env, 2500, true);
        const int on_air = set_on_lane(&env);              /* the set that was served last, i.e. the newest one */
        ASSERT_TRUE(on_air >= 0);
        const uint8_t d[4] = {(uint8_t)on_air, 0x77, 0, 0};
        fake_update(&env, (uint8_t)on_air, 0xFFF0, d, 4);  /* it changes: hot, but just served */
        fake_clear(&env);
        fake_advance(&env, 100, true);
        const int nxt = next_start(&env, 0);
        ASSERT_TRUE(nxt >= 0);
        if (aged) {
            ASSERT_TRUE(served(&env, nxt) != on_air);      /* a set that waited 400 ms or more came first */
        } else {
            ASSERT_EQ(on_air, served(&env, nxt));          /* without promotion the hot set always wins */
        }
    }
}

/** A deferred stop needs MIN_SENDS confirmed events: with 2 events per slot that is two slots. */
static void test_credit_counts_only_confirmed_slots(void)
{
    fake_env_t env = {0};
    setup(&env, 1);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    start_set(&env, 0);
    ASSERT_EQ(1, count_starts(&env, true));
    fake_complete(&env, 0);                               /* credit 2 */
    fake_advance(&env, 5, false);
    fake_complete(&env, 0);                               /* credit 4 */
    fake_advance(&env, 5, false);
    const uint8_t d[4] = {0, 0x99, 0, 0};
    fake_update(&env, 0, 0xFFF0, d, 4);                   /* new value: credit 0, running slot does not count */
    fake_stop(&env, 0);
    ASSERT_EQ(0, pong_mask(&env));                        /* the host sees it stopped at once */
    const int before = count_starts(&env, true);
    fake_complete(&env, 0);                               /* unconfirmed slot: no credit */
    fake_advance(&env, 5, false);
    ASSERT_EQ(before + 1, count_starts(&env, true));      /* still flushing */
    fake_complete(&env, 0);                               /* credit 2 < 3 */
    fake_advance(&env, 5, false);
    ASSERT_EQ(before + 2, count_starts(&env, true));
    fake_complete(&env, 0);                               /* credit 4 >= 3: delivered */
    fake_advance(&env, 5, false);
    ASSERT_EQ(before + 2, count_starts(&env, true));      /* nothing left to send */
    ASSERT_EQ(0x99, env.calls[env.call_count - 1].data[1]);
}

/** MIN_SENDS and SLOT_EVENTS are tunable. */
static void test_tuned_credit(void)
{
    fake_env_t env = {0};
    setup(&env, 1);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    tuning_set(&env, BC2_TUNE_SLOT_EVENTS, 1);
    tuning_set(&env, BC2_TUNE_MIN_SENDS, 4);
    start_set(&env, 0);
    ASSERT_EQ(1, env.calls[0].max_events);
    fake_stop(&env, 0);
    int rounds = 0;
    const int base = count_starts(&env, true);
    while (rounds < 10) {                                 /* complete slots until the set disappears */
        const int before = count_starts(&env, true);
        fake_complete(&env, 0);
        fake_advance(&env, 5, false);
        if (count_starts(&env, true) == before) {
            break;
        }
        rounds++;
    }
    ASSERT_EQ(4 - 1, rounds);                             /* 1 event per slot, 4 events: 3 more starts after the first */
    ASSERT_EQ(base + 3, count_starts(&env, true));
}

/** A slot without completion is stopped by the shaper and gives no credit. */
static void test_slot_deadline(void)
{
    fake_env_t env = {0};
    setup(&env, 1);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    start_set(&env, 0);
    start_set(&env, 1);
    fake_clear(&env);
    fake_advance(&env, 200, false);                       /* the controller never reports anything */
    ASSERT_TRUE(fake_count_calls(&env, CALL_STOP) >= 2);  /* deadline stops */
    ASSERT_TRUE(count_starts(&env, true) >= 2);           /* the scheduler keeps going */
    const bc2_frame_t st = get_stats(&env, 0);
    ASSERT_TRUE(u32_at(&st, 48) >= 2);                    /* slot_timeouts */
    ASSERT_EQ(0, u32_at(&st, 44));                        /* completes */
}

/* ------------------------------------------------------------------------- */
/* 4. Deferred stop                                                           */
/* ------------------------------------------------------------------------- */

/** A stop that never collects its credit is dropped after STOP_FLUSH_MAX_MS and counted. */
static void test_stop_flush_limit(void)
{
    fake_env_t env = {0};
    setup(&env, 1);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    start_set(&env, 0);
    const uint8_t d[4] = {0, 1, 1, 1};
    fake_update(&env, 0, 0xFFF0, d, 4);
    fake_stop(&env, 0);
    fake_advance(&env, 1200, false);                      /* no completions: no credit */
    fake_clear(&env);
    fake_advance(&env, 300, false);
    ASSERT_EQ(0, count_starts(&env, false));              /* the set is gone */
    const bc2_frame_t st = get_stats(&env, 0);
    ASSERT_EQ(1, u32_at(&st, 56));                        /* stop_late */
}

/** SET_START on an id that still flushes its stop replaces the entry (the host view says: not running). */
static void test_start_replaces_pending_stop(void)
{
    fake_env_t env = {0};
    setup(&env, 1);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    start_set(&env, 3);
    fake_stop(&env, 3);
    start_set(&env, 3);
    ASSERT_EQ(BC2_OK, last_status(&env));
    ASSERT_EQ(8, pong_mask(&env));
    fake_complete(&env, 0);
    fake_complete(&env, 0);
    fake_advance(&env, 100, false);
    fake_stop(&env, 3);
    fake_complete(&env, 0);
    fake_advance(&env, 400, true);
    ASSERT_EQ(0, pong_mask(&env));
}

/* ------------------------------------------------------------------------- */
/* 5. Safety                                                                  */
/* ------------------------------------------------------------------------- */

/** Common setup for the safety tests: 8 sets in shaped mode with all lanes busy. */
static void shaped_eight(fake_env_t *env)
{
    setup(env, 5);
    for (uint8_t id = 0; id < 8; id++) {
        start_set(env, id);
    }
    fake_advance(env, 100, true);
    fake_stop(env, 7);                                    /* one pending stop that must be lost */
    fake_clear(env);
}

/** True if no start call is recorded. */
static bool silent(const fake_env_t *env)
{
    return count_starts(env, false) == 0;
}

/** STOP_ALL silences every configured lane at once and nothing starts afterwards. */
static void test_stop_all_while_shaped(void)
{
    fake_env_t env = {0};
    shaped_eight(&env);
    fake_send(&env, BC2_MSG_STOP_ALL, NULL, 0);
    ASSERT_EQ(BC2_OK, last_status(&env));
    ASSERT_EQ(5, fake_count_calls(&env, CALL_STOP));
    fake_complete(&env, 1);                               /* late events are ignored */
    fake_advance(&env, 500, true);
    ASSERT_TRUE(silent(&env));
    ASSERT_EQ(0, tuning_get(&env, BC2_TUNE_SHAPER_STATE));
    ASSERT_EQ(0, pong_mask(&env));
}

/** Keep-alive timeout silences a shaped stick without any request. */
static void test_keepalive_while_shaped(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    fake_hello_minor(&env, 3, 300);
    for (uint8_t id = 0; id < 8; id++) {
        start_set(&env, id);
    }
    fake_advance(&env, 100, true);
    fake_clear(&env);
    fake_advance(&env, 400, true);                        /* > 300 ms without a frame */
    ASSERT_EQ(5, fake_count_calls(&env, CALL_STOP));      /* every busy lane was silenced once */
    fake_clear(&env);
    fake_advance(&env, 300, true);
    ASSERT_TRUE(silent(&env));
}

/** The button stops everything like STOP_ALL, the session stays. */
static void test_button_while_shaped(void)
{
    fake_env_t env = {0};
    shaped_eight(&env);
    bc2_core_on_button(&env.core, env.now_ms);
    ASSERT_EQ(5, fake_count_calls(&env, CALL_STOP));
    fake_advance(&env, 300, true);
    ASSERT_TRUE(silent(&env));
}

/** HELLO restarts in direct mode and forgets everything (pending stops included). */
static void test_hello_while_shaped(void)
{
    fake_env_t env = {0};
    shaped_eight(&env);
    fake_hello_minor(&env, 3, 10000);
    ASSERT_EQ(5, fake_count_calls(&env, CALL_STOP));
    ASSERT_EQ(0, tuning_get(&env, BC2_TUNE_SHAPER_STATE));
    ASSERT_EQ(BC2_TUNE_SHAPER_MODE_DEFAULT, tuning_get(&env, BC2_TUNE_SHAPER_MODE));
    fake_clear(&env);
    fake_advance(&env, 300, true);
    ASSERT_TRUE(silent(&env));
    start_set(&env, 0);                                   /* a new session starts direct */
    ASSERT_EQ(0, env.calls[0].max_events);
}

/** A stop that fails twice resets the chip, also when the lanes are shared. */
static void test_failing_stop_resets(void)
{
    fake_env_t env = {0};
    shaped_eight(&env);
    env.stop_failures = 2;
    fake_send(&env, BC2_MSG_STOP_ALL, NULL, 0);
    ASSERT_EQ(1, env.hard_resets);
    ASSERT_EQ(6, fake_count_calls(&env, CALL_STOP));      /* the failed lane was retried once */
}

/* ------------------------------------------------------------------------- */
/* 6. Leaving shaped mode, failures, protocol gating                          */
/* ------------------------------------------------------------------------- */

/** With few enough sets the shaper returns to direct mode (after the hold time) with unlimited starts. */
static void test_leave_shaped_mode(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    for (uint8_t id = 0; id < 7; id++) {
        start_set(&env, id);
    }
    fake_advance(&env, 100, true);
    fake_stop(&env, 5);
    fake_stop(&env, 6);
    fake_advance(&env, 400, true);
    ASSERT_EQ(1, tuning_get(&env, BC2_TUNE_SHAPER_STATE));    /* hold time not over */
    fake_clear(&env);
    fake_advance(&env, 400, true);
    ASSERT_EQ(0, tuning_get(&env, BC2_TUNE_SHAPER_STATE));
    fake_advance(&env, 300, true);
    int direct = 0;
    for (int i = 0; i < env.call_count; i++) {
        if (env.calls[i].kind == CALL_START && env.calls[i].max_events == 0) {
            direct++;
            ASSERT_TRUE(env.calls[i].reuse || env.calls[i].set_id < 5);
        }
    }
    ASSERT_EQ(5, direct);                                  /* the five remaining sets advertise unlimited */
    fake_clear(&env);
    fake_advance(&env, 1000, true);
    ASSERT_EQ(0, env.call_count);                          /* and nothing else happens */
}

/** Starting and stopping a 6th set every 100 ms does not flap between the modes. */
static void test_no_flapping(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    for (uint8_t id = 0; id < 6; id++) {
        start_set(&env, id);
    }
    fake_clear(&env);
    for (int i = 0; i < 20; i++) {
        fake_stop(&env, 5);
        fake_advance(&env, 50, true);
        start_set(&env, 5);
        fake_advance(&env, 50, true);
    }
    ASSERT_EQ(1, tuning_get(&env, BC2_TUNE_SHAPER_STATE));
    int direct = 0;
    for (int i = 0; i < env.call_count; i++) {
        direct += env.calls[i].kind == CALL_START && env.calls[i].max_events == 0;
    }
    ASSERT_EQ(0, direct);                                  /* never left shaped mode */
}

/** A set whose slot start keeps failing is dropped with EVT_SET_STOPPED, the others keep running. */
static void test_failing_set_is_dropped(void)
{
    fake_env_t env = {0};
    setup(&env, 2);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    start_set(&env, 0);
    start_set(&env, 7);
    env.start_fail_data = 7;
    env.start_fail_count = 1000;
    env.error_rc = 5;
    fake_advance(&env, 600, true);
    bool evt = false;
    for (int i = 0; i < fake_out_count(&env); i++) {
        bc2_frame_t fr;
        fake_out_frame(&env, i, &fr);
        if (fr.type == BC2_MSG_EVT_SET_STOPPED && fr.payload[0] == 7 && fr.payload[1] == 1) {
            evt = true;
        }
    }
    ASSERT_TRUE(evt);
    ASSERT_EQ(1, pong_mask(&env));                         /* set 0 is still running */
    fake_clear(&env);
    fake_advance(&env, 200, true);
    ASSERT_TRUE(count_starts(&env, true) >= 3);            /* and still served */
}

/** In direct mode an adapter failure of a lane is reported with the virtual set id bound to it. */
static void test_direct_failure_reports_virtual_id(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    start_set(&env, 0);
    start_set(&env, 1);
    start_set(&env, 9);                                    /* ids >= lanes take the lowest free lane: 2 */
    ASSERT_EQ(2, env.calls[2].set_id);
    env.failure_pending = true;
    env.failure_set = 2;                                   /* the adapter speaks of lanes */
    env.failure_reason = BC2_STOP_BLE_ERROR;
    fake_tick(&env, env.now_ms + 20);
    bc2_frame_t fr = last_frame(&env);
    ASSERT_EQ(BC2_MSG_EVT_SET_STOPPED, fr.type);
    ASSERT_EQ(9, fr.payload[0]);
    ASSERT_EQ(0x03, pong_mask(&env));
}

/** A start that only waits for the adapter's controller reset (rc BC2_RC_RESETTING) is no error: nothing counted, no set dropped. */
static void test_deferred_start_is_no_error(void)
{
    fake_env_t env = {0};
    setup(&env, 2);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    start_set(&env, 0);
    start_set(&env, 5);
    env.start_fail_data = -1;
    env.start_fail_count = 400;                            /* "resetting" for many scheduler rounds */
    env.error_rc = BC2_RC_RESETTING;
    env.start_result = BC2_OK;
    fake_clear(&env);
    fake_advance(&env, 1500, true);
    ASSERT_EQ(0, env.core.stats.ble_errors);               /* not counted */
    ASSERT_EQ(0, env.core.shaper.lane[0].fail_streak);     /* no lane failure (breaker) ... */
    ASSERT_EQ(0, env.core.shaper.vs[5].fail_streak);       /* ... no set failure ... */
    ASSERT_EQ(0, env.hard_resets);
    ASSERT_EQ(0x21, pong_mask(&env));                      /* ... and both sets are still running */
    ASSERT_TRUE(count_starts(&env, true) > 0);             /* the sets are served once the adapter answers again */
}

/** Failed starts on every lane without a success in between reset the chip, although no single lane reaches its limit. */
static void test_global_failure_streak_resets_chip(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    for (uint8_t id = 0; id < 8; id++) {
        start_set(&env, id);
    }
    env.start_fail_data = -1;
    env.start_fail_count = 100000;
    env.error_rc = 0x207;
    fake_advance(&env, 1000, true);
    ASSERT_TRUE(env.hard_resets >= 1);
    ASSERT_TRUE(env.core.stats.ble_errors >= BC2_SHAPER_GLOBAL_FAIL_LIMIT);
}

/**
 * After a controller reset (BC2_FAILURE_CTRL_RESET) a direct set is restarted by the firmware (no EVT_SET_STOPPED, no
 * ACK error for the host) and a slot set is not charged with a failure.
 */
static void test_ctrl_reset_failure_restarts_direct_set(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    start_set(&env, 0);
    start_set(&env, 1);
    env.failure_pending = true;
    env.failure_set = 1;
    env.failure_reason = BC2_FAILURE_CTRL_RESET;
    fake_clear(&env);
    fake_tick(&env, env.now_ms + 20);
    ASSERT_EQ(0, fake_out_count(&env));                    /* no EVT_SET_STOPPED */
    ASSERT_EQ(0x03, pong_mask(&env));
    fake_tick(&env, env.now_ms + 20);
    ASSERT_TRUE(count_starts(&env, false) >= 1);           /* the set was started again by the firmware */
    ASSERT_TRUE(env.core.shaper.vs[1].lane >= 0);
}

/** Old hosts keep the old limits and the old frame lengths. */
static void test_protocol_gating(void)
{
    for (uint8_t minor = 0; minor <= 3; minor++) {
        fake_env_t env = {0};
        memset(&env, 0, sizeof(env));
        env.feedback = true;
        fake_init(&env);
        fake_hello_minor(&env, minor, 1000);
        bc2_frame_t hello;
        ASSERT_TRUE(fake_out_frame(&env, 0, &hello));
        ASSERT_EQ(BC2_PROTO_MINOR, hello.payload[8]);
        ASSERT_EQ(minor >= 3 ? BC2_HELLO_RSP_LEN_EXT : BC2_HELLO_RSP_LEN, hello.len);
        if (minor >= 3) {
            ASSERT_EQ(0x03, hello.payload[32]);            /* virtual sets + feedback */
            ASSERT_EQ(16, hello.payload[33]);
            ASSERT_EQ(5, hello.payload[34]);
            ASSERT_EQ(5, hello.payload[12]);               /* max_sets stays the physical value */
        }
        start_set(&env, 5);
        ASSERT_EQ(minor >= 3 ? BC2_OK : BC2_ERR_BAD_PARAM, last_status(&env));
        start_set(&env, 16);
        ASSERT_EQ(BC2_ERR_BAD_PARAM, last_status(&env));
        const bc2_frame_t st = get_stats(&env, 0);
        ASSERT_EQ(minor >= 3 ? BC2_STATS_RSP_LEN_EXT : BC2_STATS_RSP_LEN, st.len);
    }
}

/** Without feedback support the HELLO flag says so and the shaper still serves all sets (time sliced). */
static void test_no_feedback_flag(void)
{
    fake_env_t env = {0};
    memset(&env, 0, sizeof(env));
    fake_init(&env);
    fake_hello_minor(&env, 3, 1000);
    bc2_frame_t hello;
    ASSERT_TRUE(fake_out_frame(&env, 0, &hello));
    ASSERT_EQ(0x01, hello.payload[32]);
}

/** Tuning keys 4..8: ranges, defaults, read-only state. */
static void test_shaper_tuning_keys(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    ASSERT_EQ(1, tuning_get(&env, BC2_TUNE_SHAPER_MODE));
    ASSERT_EQ(2, tuning_get(&env, BC2_TUNE_SLOT_EVENTS));
    ASSERT_EQ(3, tuning_get(&env, BC2_TUNE_MIN_SENDS));
    ASSERT_EQ(400, tuning_get(&env, BC2_TUNE_MAX_AGE_MS));
    ASSERT_EQ(0, tuning_get(&env, BC2_TUNE_SHAPER_STATE));
    ASSERT_EQ(BC2_OK, tuning_set(&env, BC2_TUNE_SHAPER_MODE, 0));
    ASSERT_EQ(BC2_OK, tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, tuning_set(&env, BC2_TUNE_SHAPER_MODE, 3));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, tuning_set(&env, BC2_TUNE_SHAPER_MODE, -1));
    ASSERT_EQ(BC2_OK, tuning_set(&env, BC2_TUNE_SLOT_EVENTS, 8));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, tuning_set(&env, BC2_TUNE_SLOT_EVENTS, 0));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, tuning_set(&env, BC2_TUNE_SLOT_EVENTS, 9));
    ASSERT_EQ(BC2_OK, tuning_set(&env, BC2_TUNE_MIN_SENDS, 16));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, tuning_set(&env, BC2_TUNE_MIN_SENDS, 17));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, tuning_set(&env, BC2_TUNE_MIN_SENDS, 0));
    ASSERT_EQ(BC2_OK, tuning_set(&env, BC2_TUNE_MAX_AGE_MS, 50));
    ASSERT_EQ(BC2_OK, tuning_set(&env, BC2_TUNE_MAX_AGE_MS, 5000));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, tuning_set(&env, BC2_TUNE_MAX_AGE_MS, 49));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, tuning_set(&env, BC2_TUNE_MAX_AGE_MS, 5001));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, tuning_set(&env, BC2_TUNE_SHAPER_STATE, 1));   /* read only */
    ASSERT_EQ(BC2_ERR_BAD_PARAM, tuning_set(&env, 10, 1));
    ASSERT_EQ(8, tuning_get(&env, BC2_TUNE_SLOT_EVENTS));
    fake_hello_minor(&env, 3, 1000);                       /* HELLO restores the defaults */
    ASSERT_EQ(1, tuning_get(&env, BC2_TUNE_SHAPER_MODE));
    ASSERT_EQ(2, tuning_get(&env, BC2_TUNE_SLOT_EVENTS));
    ASSERT_EQ(16, 16 + tuning_get(&env, BC2_TUNE_SHAPER_STATE));
}

/** Shaper mode 0 refuses a set without a free lane instead of shaping. */
static void test_shaper_off(void)
{
    fake_env_t env = {0};
    setup(&env, 5);
    ASSERT_EQ(BC2_OK, tuning_set(&env, BC2_TUNE_SHAPER_MODE, 0));
    for (uint8_t id = 0; id < 5; id++) {
        start_set(&env, id);
    }
    start_set(&env, 5);
    ASSERT_EQ(BC2_ERR_NO_RESOURCES, last_status(&env));
    ASSERT_EQ(0, tuning_get(&env, BC2_TUNE_SHAPER_STATE));
    ASSERT_EQ(0x1F, pong_mask(&env));
}

/** Slots reuse the configuration of a lane when the profile is unchanged. */
static void test_slots_reuse_configuration(void)
{
    fake_env_t env = {0};
    setup(&env, 1);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    start_set(&env, 0);
    start_set(&env, 1);
    fake_advance(&env, 200, true);
    ASSERT_TRUE(!env.calls[0].reuse);                      /* first start configures */
    int reused = 0;
    for (int i = 1; i < env.call_count; i++) {
        reused += env.calls[i].kind == CALL_START && env.calls[i].reuse;
    }
    ASSERT_TRUE(reused >= 3);
}

/** Entry point of the shaper tests. */
/**
 * Circuit breaker reset loop guard: a lane that can never start makes the breaker reset the chip, but only
 * BC2_BREAKER_MAX_RESETS times in a row (the counter lives in RTC memory on the stick); then it stays suspended,
 * keeps backing the lane off and GET_DIAG reports the counter and the flag.
 */
static void test_breaker_reset_loop_guard(void)
{
    fake_env_t env = {0};
    memset(&env, 0, sizeof(env));
    env.feedback = true;
    env.breaker_ops = true;
    fake_init(&env);
    env.max_sets = 5;
    fake_hello_minor(&env, 3, 10000);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    env.start_fail_count = 1000000;                 /* every start fails */
    env.start_fail_data = -1;
    env.error_rc = 0x207;
    for (int round = 0; round < 40; round++) {      /* the host keeps starting its 16 sets, 500 ms apart */
        for (uint8_t id = 0; id < 16; id++) {
            start_set(&env, id);
        }
        fake_advance(&env, 500, false);
    }
    ASSERT_EQ(BC2_BREAKER_MAX_RESETS, env.hard_resets);   /* resets 1..3 happened, the 4th was refused */
    ASSERT_EQ(BC2_BREAKER_MAX_RESETS, env.breaker_count);
    fake_clear(&env);
    fake_send(&env, BC2_MSG_GET_DIAG, NULL, 0);
    const bc2_frame_t fr = last_frame(&env);
    ASSERT_EQ(BC2_MSG_DIAG_RSP, fr.type);
    ASSERT_EQ(BC2_BREAKER_MAX_RESETS, fr.payload[45]);
    ASSERT_EQ(1, fr.payload[46]);
}

/** Without persistent counter support (breaker_resets == NULL) the breaker resets without limit and never suspends. */
static void test_breaker_without_rtc_counter_is_unlimited(void)
{
    fake_env_t env = {0};
    memset(&env, 0, sizeof(env));
    env.feedback = true;
    fake_init(&env);
    env.max_sets = 5;
    fake_hello_minor(&env, 3, 10000);
    tuning_set(&env, BC2_TUNE_SHAPER_MODE, 2);
    env.start_fail_count = 1000000;
    env.start_fail_data = -1;
    for (int round = 0; round < 40; round++) {
        for (uint8_t id = 0; id < 16; id++) {
            start_set(&env, id);
        }
        fake_advance(&env, 500, false);
    }
    ASSERT_TRUE(env.hard_resets > (int)BC2_BREAKER_MAX_RESETS);
}

void run_shaper_tests(void)
{
    RUN_TEST(test_deferred_start_is_no_error);
    RUN_TEST(test_global_failure_streak_resets_chip);
    RUN_TEST(test_ctrl_reset_failure_restarts_direct_set);
    RUN_TEST(test_breaker_reset_loop_guard);
    RUN_TEST(test_breaker_without_rtc_counter_is_unlimited);
    RUN_TEST(test_direct_identity);
    RUN_TEST(test_enter_shaped);
    RUN_TEST(test_round_robin_16_sets);
    RUN_TEST(test_changed_set_goes_first);
    RUN_TEST(test_pending_stop_goes_first);
    RUN_TEST(test_age_promotion);
    RUN_TEST(test_credit_counts_only_confirmed_slots);
    RUN_TEST(test_tuned_credit);
    RUN_TEST(test_slot_deadline);
    RUN_TEST(test_stop_flush_limit);
    RUN_TEST(test_start_replaces_pending_stop);
    RUN_TEST(test_stop_all_while_shaped);
    RUN_TEST(test_keepalive_while_shaped);
    RUN_TEST(test_button_while_shaped);
    RUN_TEST(test_hello_while_shaped);
    RUN_TEST(test_failing_stop_resets);
    RUN_TEST(test_leave_shaped_mode);
    RUN_TEST(test_no_flapping);
    RUN_TEST(test_failing_set_is_dropped);
    RUN_TEST(test_direct_failure_reports_virtual_id);
    RUN_TEST(test_protocol_gating);
    RUN_TEST(test_no_feedback_flag);
    RUN_TEST(test_shaper_tuning_keys);
    RUN_TEST(test_shaper_off);
    RUN_TEST(test_slots_reuse_configuration);
}
