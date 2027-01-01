/**
 * @file test_shaper_stress.c
 * @brief Stress and race tests of the shaper running on the REAL BLE adapter (components/bc2_ble/bc2_ble.c)
 *        against the simulated NimBLE host + controller of nimble_stub.c (task 243, "ble_errors leak").
 *
 * The normal host tests use a fake adapter, which cannot show a disagreement between the adapter's slot
 * bookkeeping and the NimBLE instance state. Here the adapter code itself is compiled for the host and talks to
 * a model that follows the state rules of ESP-IDF 5.5.6 ble_gap.c (delayed ADV_COMPLETE, EBUSY / HCI "command
 * disallowed" when host and controller disagree, mbuf pool).
 *
 * Every case runs in its own process (`bc2_stress_tests <case>`), because the adapter keeps its state in statics.
 * Time advances in 1 ms steps: the simulated controller, the host events and the shaper service run in lock step.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bc2_ble.h"
#include "bc2_core.h"
#include "bc2_shaper.h"
#include "host/ble_hs.h"
#include "nimble_stub.h"

void bc2_ble_host_test_reset(void);
extern void (*bc2_ble_host_test_race_hook)(void);   /* bc2_ble.c: runs where the host task could preempt the core task */

/* ------------------------------------------------------------------------- */
/* Rig: shaper + real adapter + simulated NimBLE                              */
/* ------------------------------------------------------------------------- */

#define CHECK(cond)                                                                          \
    do {                                                                                     \
        if (!(cond)) {                                                                       \
            printf("  FAIL %s:%d: %s (t=%u ms)\n", __FILE__, __LINE__, #cond, (unsigned)g_rig.now); \
            return 1;                                                                        \
        }                                                                                    \
    } while (0)

/** Everything one test needs. */
typedef struct {
    bc2_shaper_t sh;
    bc2_stats_t stats;
    bc2_tuning_t tuning;
    const bc2_ble_ops_t *ble;
    uint32_t now;                      /**< simulated time in ms */
    int chip_resets_honoured;          /**< chip resets the shaper asked for (the rig performs them) */
    int wakes;
} rig_t;

static rig_t g_rig;

static void on_wake(void) { g_rig.wakes++; }

/** Fresh chip, fresh adapter, fresh shaper. */
static void rig_boot(uint32_t seed)
{
    nstub_reset(seed);
    bc2_ble_host_test_reset();
    bc2_ble_init();
    bc2_ble_set_wake(on_wake);
    nstub_sync();
    g_rig.ble = bc2_ble_ops();
    memset(&g_rig.stats, 0, sizeof(g_rig.stats));
    bc2_shaper_init(&g_rig.sh, g_rig.ble, &g_rig.stats);
}

static void rig_init(uint32_t seed)
{
    memset(&g_rig, 0, sizeof(g_rig));
    g_rig.tuning = bc2_tuning_defaults();
    rig_boot(seed);
}

/** What bc2_core_tick() does with the adapter and the shaper, plus the chip reset of settle_shaper(). */
static void rig_pump(void)
{
    uint8_t lane, reason;
    while (g_rig.ble->take_failure(g_rig.ble->ctx, &lane, &reason)) {
        bc2_shaper_on_failure(&g_rig.sh, lane, reason);
    }
    bc2_shaper_service(&g_rig.sh, &g_rig.tuning, g_rig.now);
    while (bc2_shaper_take_reset(&g_rig.sh) || bc2_shaper_take_breaker_reset(&g_rig.sh)) {
        g_rig.chip_resets_honoured++;
        nstub_chip_reset();                  /* the chip reboots: adapter and shaper start from scratch */
        bc2_ble_host_test_reset();
        bc2_ble_init();
        nstub_sync();
        bc2_shaper_reset(&g_rig.sh);
    }
}

/** Advance @p ms milliseconds: simulated hardware first, then the core task. */
static void rig_run(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        nstub_tick(1);
        g_rig.now++;
        rig_pump();
    }
}

/** Start virtual set @p id with the given SET_START flags (the data starts with the id). */
static bc2_status_t rig_start(uint8_t id, uint8_t flags)
{
    const uint8_t data[4] = {id, 2, 3, 4};
    uint16_t rc = 0;
    int8_t tx = 0;
    const bc2_set_params_t p = {.flags = flags, .interval = 32, .tx_power = BC2_TX_POWER_MAX, .mfr_id = 0xFFF0,
                                .data_len = sizeof(data), .data = data};
    return bc2_shaper_start(&g_rig.sh, id, &p, &g_rig.tuning, &tx, &rc, g_rig.now);
}

static void rig_update(uint8_t id, uint8_t counter)
{
    const uint8_t data[4] = {id, counter, 3, 4};
    uint16_t rc = 0;
    bc2_shaper_update(&g_rig.sh, id, 0xFFF0, data, sizeof(data), &g_rig.tuning, &rc, g_rig.now);
}

/**
 * Invariants that must hold after every step:
 *  - an IDLE lane does not transmit (a slot that was released while the controller still runs is the desync
 *    that makes the next start fail with EBUSY / "command disallowed"),
 *  - the shaper never counted an adapter error and never had to stop a slot by timeout,
 *  - the shared mbuf pool never runs low.
 * @return 0 if all hold
 */
static int check_invariants(void)
{
    for (uint8_t lane = 0; lane < 5; lane++) {
        if (g_rig.sh.lane[lane].state == BC2_LANE_IDLE && nstub_ctrl_on(lane)) {
            printf("  lane %u is IDLE but the controller transmits\n", lane);
            return 1;
        }
    }
    if (g_rig.stats.ble_errors != 0) {
        bc2_diag_t d;
        memset(&d, 0, sizeof(d));
        g_rig.ble->get_diag(g_rig.ble->ctx, &d);
        printf("  ble_errors = %u (last failing call: op %u rc %u lane %u)\n", (unsigned)g_rig.stats.ble_errors,
               d.last_op, d.last_rc, d.last_lane);
        return 1;
    }
    if (g_rig.stats.shaper_slot_timeouts != 0) {
        printf("  slot timeouts = %u\n", (unsigned)g_rig.stats.shaper_slot_timeouts);
        return 1;
    }
    if (nstub_mbuf_free_min() < 2) {
        printf("  mbuf pool low-water mark %d\n", nstub_mbuf_free_min());
        return 1;
    }
    return 0;
}

/** Same as check_invariants() but tolerates the errors counted while a ghost instance is being healed. */
static int check_invariants_no_errors(void)
{
    for (uint8_t lane = 0; lane < 5; lane++) {
        if (g_rig.sh.lane[lane].state == BC2_LANE_IDLE && nstub_ctrl_on(lane)) {
            printf("  lane %u is IDLE but the controller transmits\n", lane);
            return 1;
        }
    }
    return 0;
}

/** Start @p n sets (ids 0..n-1), flags alternate so that neighbouring sets cannot share an instance configuration. */
static int start_many(unsigned n)
{
    static const uint8_t kinds[3] = {0x01, 0x03, 0x05};
    for (unsigned i = 0; i < n; i++) {
        CHECK(rig_start((uint8_t)i, kinds[i % 3]) == BC2_OK);
    }
    return 0;
}

/* ------------------------------------------------------------------------- */
/* Deterministic cases                                                        */
/* ------------------------------------------------------------------------- */

/** Baseline: 12 sets, nothing unusual, events delayed by 0..3 ms. No errors, no desync. */
static int case_baseline(void)
{
    rig_init(1);
    nstub_set_event_delay(0, 3);
    CHECK(start_many(12) == 0);
    for (int i = 0; i < 5000; i++) {
        rig_run(1);
        CHECK(check_invariants() == 0);
    }
    CHECK(g_rig.stats.shaper_completes > 100);
    return 0;
}

/**
 * H1a: a slot ends, its ADV_COMPLETE is still on its way to the host task, and an update of that set arrives
 * whose in-place set_data fails. The update fallback then restarts the instance although the slot is over; the
 * queued completion releases the lane while the restarted instance still transmits.
 */
static int case_h1_update_fallback_race(void)
{
    rig_init(2);
    nstub_set_event_delay(12, 12);
    CHECK(start_many(12) == 0);
    for (int round = 0; round < 400; round++) {
        /* run until some lane's controller run ended (instance off) but the host still believes it advertises */
        for (int t = 0; t < 300; t++) {
            rig_run(1);
            for (uint8_t lane = 0; lane < 5; lane++) {
                if (g_rig.sh.lane[lane].state == BC2_LANE_SLOT && !nstub_ctrl_on(lane) && nstub_pending_events() > 0) {
                    nstub_fail_next(NSTUB_FN_SET_DATA, 1, BLE_HS_HCI_ERR(0x0C));
                    rig_update((uint8_t)g_rig.sh.lane[lane].set, (uint8_t)round);
                    nstub_fail_next(NSTUB_FN_SET_DATA, 0, 0);
                    goto raced;
                }
            }
        }
raced:
        rig_run(40);
        CHECK(check_invariants() == 0);
    }
    return 0;
}

/**
 * H1b: a slot ends, its ADV_COMPLETE is still on its way, the host silences everything (stop_all) and starts the
 * sets again. The stale completion reaches the instance of the NEW slot and releases its lane while it transmits.
 */
static int case_h1_stale_event_after_stop(void)
{
    rig_init(3);
    g_rig.tuning.shaper_mode = 2;
    nstub_set_event_delay(15, 15);
    for (int round = 0; round < 60; round++) {
        CHECK(start_many(8) == 0);
        for (int t = 0; t < 400; t++) {
            rig_run(1);
            if (nstub_pending_events() > 0) {
                break;
            }
        }
        bc2_shaper_stop_all(&g_rig.sh);             /* what HELLO / STOP_ALL do */
        CHECK(start_many(8) == 0);                  /* the host immediately starts again */
        for (int t = 0; t < 120; t++) {
            rig_run(1);
            CHECK(check_invariants() == 0);
        }
        bc2_shaper_stop_all(&g_rig.sh);
        rig_run(60);
    }
    return 0;
}

/**
 * H1c: a run terminates while op_stop() is in the middle of stopping its lane. The completion is queued behind
 * the guard marker if the marker was posted BEFORE the stop, and is then taken for the completion of the next
 * run on that lane (the marker has to be posted after stop / remove).
 */
static int case_h1_termination_during_stop(void)
{
    rig_init(8);
    g_rig.tuning.shaper_mode = 2;
    nstub_set_event_delay(15, 15);
    for (int round = 0; round < 40; round++) {
        CHECK(start_many(8) == 0);
        rig_run(60);
        nstub_terminate_during_stop(true);
        bc2_shaper_stop_all(&g_rig.sh);
        nstub_terminate_during_stop(false);
        CHECK(start_many(8) == 0);
        for (int t = 0; t < 120; t++) {
            rig_run(1);
            CHECK(check_invariants() == 0);
        }
        bc2_shaper_stop_all(&g_rig.sh);
        rig_run(60);
    }
    return 0;
}

/**
 * A ghost instance (an instance that transmits although the shaper believes its lane idle) must not poison the
 * lane: the next full start of that lane heals it (stop + remove + configure) instead of failing with EBUSY.
 */
static int case_h4_ghost_instance_heals(void)
{
    rig_init(4);
    g_rig.tuning.shaper_mode = 2;
    CHECK(start_many(8) == 0);                      /* all 5 lanes get an instance configured for kind 0x03 / 0x05 */
    rig_run(400);
    for (uint8_t id = 0; id < 8; id++) {
        bc2_shaper_stop(&g_rig.sh, id, &g_rig.tuning, g_rig.now);
    }
    rig_run(1500);
    const uint8_t lane = 4;
    CHECK(g_rig.sh.lane[lane].state == BC2_LANE_IDLE);
    /* stop_all removed the instances: configure one again with a slot, let it end, then enable it behind our back */
    CHECK(rig_start(0, 0x03) == BC2_OK);
    rig_run(200);
    CHECK(rig_start(1, 0x03) == BC2_OK && rig_start(2, 0x03) == BC2_OK);
    CHECK(rig_start(3, 0x03) == BC2_OK && rig_start(4, 0x03) == BC2_OK && rig_start(5, 0x03) == BC2_OK);
    rig_run(300);
    for (uint8_t id = 1; id < 6; id++) {
        bc2_shaper_stop(&g_rig.sh, id, &g_rig.tuning, g_rig.now);
    }
    rig_run(1500);                                  /* one set left, lanes 1..4 idle but configured (kind 0x03) */
    CHECK(g_rig.sh.lane[lane].state == BC2_LANE_IDLE && g_rig.sh.lane[lane].configured);
    CHECK(ble_gap_ext_adv_start(lane, 0, 0) == 0);  /* unlimited ghost: host op S_ADV, controller on */
    CHECK(rig_start(6, 0x05) == BC2_OK && rig_start(7, 0x05) == BC2_OK);   /* other kind: no reuse, full configure */
    CHECK(rig_start(8, 0x05) == BC2_OK && rig_start(9, 0x05) == BC2_OK && rig_start(10, 0x05) == BC2_OK);
    rig_run(600);
    CHECK(g_rig.stats.ble_errors == 0);             /* healed in place by the start itself (no error reaches the shaper) ... */
    CHECK(check_invariants_no_errors() == 0);      /* ... and no lane transmits without being leased */
    return 0;
}

/**
 * Circuit breaker: lane 2 cannot start any more (controller error that only a chip reset cures). The errors per
 * second stay bounded and the shaper asks for a chip reset instead of failing endlessly.
 */
static int case_breaker_poisoned_lane(void)
{
    rig_init(5);
    g_rig.tuning.shaper_mode = 2;
    CHECK(start_many(8) == 0);
    rig_run(300);
    nstub_poison_lane(2, BLE_HS_HCI_ERR(0x07));
    rig_run(3000);
    const unsigned errors = g_rig.stats.ble_errors;
    printf("  ble_errors after 3 s on a poisoned lane: %u, chip resets: %d\n", errors, g_rig.chip_resets_honoured);
    CHECK(g_rig.chip_resets_honoured >= 1);         /* the circuit breaker reset the chip ... */
    CHECK(errors <= 100);                           /* ... after a bounded number of errors (back-off 100 ms) */
    return 0;
}

/** The diagnostics name the failing call: after a poisoned start the top entry is (start, rc). */
static int case_diag_names_the_failure(void)
{
    rig_init(6);
    g_rig.tuning.shaper_mode = 2;
    CHECK(start_many(8) == 0);
    rig_run(100);
    nstub_poison_lane(1, BLE_HS_HCI_ERR(0x07));
    rig_run(60);
    bc2_diag_t d;
    memset(&d, 0, sizeof(d));
    g_rig.ble->get_diag(g_rig.ble->ctx, &d);
    CHECK(d.last_op == BC2_DIAG_OP_START);
    CHECK(d.last_rc == BLE_HS_HCI_ERR(0x07));
    CHECK(d.last_lane == 1);
    CHECK(d.top[0].op == BC2_DIAG_OP_START && d.top[0].rc == BLE_HS_HCI_ERR(0x07) && d.top[0].count >= 1);
    CHECK(d.mbuf_free_min <= 24);
    return 0;
}

/**
 * A momentary "memory capacity exceeded" (HCI 0x07) of the controller on set_data (task 243 bench: rc 519 on a fresh
 * configure) is retried once by the adapter: the set runs, no ble_error is counted, only the transient counter.
 */
static int case_transient_memory_error_recovers(void)
{
    rig_init(7);
    g_rig.tuning.shaper_mode = 2;
    nstub_fail_next(NSTUB_FN_SET_DATA, 1, BLE_HS_HCI_ERR(0x07));
    CHECK(start_many(8) == 0);
    rig_run(500);
    bc2_diag_t d;
    memset(&d, 0, sizeof(d));
    g_rig.ble->get_diag(g_rig.ble->ctx, &d);
    printf("  transient %u, ble_errors %u, slots %u\n", d.transient, g_rig.stats.ble_errors, g_rig.stats.shaper_slots);
    CHECK(d.transient == 1);
    CHECK(g_rig.stats.ble_errors == 0);
    CHECK(g_rig.stats.shaper_slots > 0);
    CHECK(d.top[0].op == BC2_DIAG_OP_SET_DATA && d.top[0].rc == BLE_HS_HCI_ERR(0x07));   /* still visible in the history */
    return 0;
}

/**
 * A shortage that outlasts all retries resets the controller at once; the condition is gone afterwards (the stub
 * models the cure), the interrupted start is repeated and the sets run.
 */
static int case_transient_memory_error_persists(void)
{
    rig_init(8);
    g_rig.tuning.shaper_mode = 2;
    nstub_fail_next(NSTUB_FN_SET_DATA, 100, BLE_HS_HCI_ERR(0x07));   /* outlasts every retry */
    CHECK(start_many(8) == 0);
    rig_run(500);
    bc2_diag_t d;
    memset(&d, 0, sizeof(d));
    g_rig.ble->get_diag(g_rig.ble->ctx, &d);
    CHECK(d.transient == 2);                         /* the set_data retries, then the whole-start retry (after the reset) */
    CHECK(d.ctrl_resets == 1 && nstub_host_resets() == 1);
    CHECK(g_rig.stats.ble_errors == 0);              /* the start worked after the controller reset */
    CHECK(g_rig.chip_resets_honoured == 0);
    CHECK(g_rig.stats.shaper_slots > 0);
    return 0;
}

/**
 * Direct mode: the in-place update of a running set hits HCI 0x07 (the bench saw 219 of them in 4 minutes, and the host
 * got BLE_ERROR for its SET_UPDATE). The adapter waits and repeats set_data: the update succeeds.
 */
static int case_transient_update_recovers(void)
{
    rig_init(10);
    CHECK(start_many(3) == 0);
    rig_run(100);
    const uint8_t data[4] = {1, 99, 3, 4};
    uint16_t rc = 0;
    nstub_fail_next(NSTUB_FN_SET_DATA, 3, BLE_HS_HCI_ERR(0x07));
    const bc2_status_t st = bc2_shaper_update(&g_rig.sh, 1, 0xFFF0, data, sizeof(data), &g_rig.tuning, &rc, g_rig.now);
    bc2_diag_t d;
    memset(&d, 0, sizeof(d));
    g_rig.ble->get_diag(g_rig.ble->ctx, &d);
    CHECK(st == BC2_OK);
    CHECK(d.transient == 1);
    CHECK(g_rig.stats.ble_errors == 0);
    return 0;
}

/**
 * The controller degrades (task 243 bench): a large share of set_data calls answers HCI 0x07 from one moment on, and
 * only a reset cures it. The adapter notices the share, resets the controller through the host and the shaper restarts
 * its sets: afterwards the slots run again and no chip reset was needed.
 */
static int case_degraded_controller_is_reset(void)
{
    rig_init(11);
    g_rig.tuning.shaper_mode = 2;
    CHECK(start_many(8) == 0);
    rig_run(500);
    nstub_fail_next(NSTUB_FN_SET_DATA, 100000, BLE_HS_HCI_ERR(0x07));   /* from now on (until the reset) every set_data fails */
    rig_run(3000);
    bc2_diag_t d;
    memset(&d, 0, sizeof(d));
    g_rig.ble->get_diag(g_rig.ble->ctx, &d);
    printf("  controller resets %u (host %d), chip resets %d, ble_errors %u\n", d.ctrl_resets, nstub_host_resets(),
           g_rig.chip_resets_honoured, g_rig.stats.ble_errors);
    CHECK(d.ctrl_resets == 1);
    CHECK(nstub_host_resets() == 1);
    CHECK(g_rig.chip_resets_honoured == 0);          /* the soft reset was enough: no chip reset, no endless errors */
    const unsigned slots_after_reset = g_rig.stats.shaper_slots;
    rig_run(1000);
    CHECK(g_rig.stats.shaper_slots > slots_after_reset + 50);   /* the sets run again */
    return 0;
}

/**
 * Several controller resets far apart never cost a set: its failures are only counted while they are consecutive.
 * "Far apart" = at least the rate guard distance (10 s) of the adapter, the normal bench rate is one per 3 - 5 minutes.
 */
static int case_repeated_controller_resets_keep_the_sets(void)
{
    rig_init(13);
    g_rig.tuning.shaper_mode = 2;
    CHECK(start_many(8) == 0);
    for (int i = 0; i < 4; i++) {
        rig_run(11000);
        nstub_fail_next(NSTUB_FN_SET_DATA, 100000, BLE_HS_HCI_ERR(0x07));
        rig_run(1500);
    }
    rig_run(1000);
    CHECK(nstub_host_resets() == 4);
    for (unsigned i = 0; i < 8; i++) {
        CHECK(g_rig.sh.vs[i].active);                /* no set was dropped */
    }
    return 0;
}

/** A single stray shortage among many calls never resets the controller. */
static int case_rare_shortage_does_not_reset(void)
{
    rig_init(12);
    g_rig.tuning.shaper_mode = 2;
    CHECK(start_many(8) == 0);
    for (int i = 0; i < 20; i++) {
        nstub_fail_next(NSTUB_FN_SET_DATA, 1, BLE_HS_HCI_ERR(0x07));
        rig_run(300);
    }
    CHECK(nstub_host_resets() == 0);
    CHECK(g_rig.stats.ble_errors == 0);
    return 0;
}

/** An error that is not a memory shortage (EBUSY-like HCI 0x0C) is not retried by the transient path. */
static int case_other_error_not_transient(void)
{
    rig_init(9);
    g_rig.tuning.shaper_mode = 2;
    nstub_fail_next(NSTUB_FN_SET_DATA, 1, BLE_HS_HCI_ERR(0x0C));
    CHECK(start_many(8) == 0);
    rig_run(500);
    bc2_diag_t d;
    memset(&d, 0, sizeof(d));
    g_rig.ble->get_diag(g_rig.ble->ctx, &d);
    CHECK(d.transient == 0);
    CHECK(g_rig.stats.ble_errors == 1);
    return 0;
}

/* ------------------------------------------------------------------------- */
/* Controller reset with an ASYNCHRONOUS sync (task 243b)                     */
/* ------------------------------------------------------------------------- */

/** Fetch the adapter diagnostics. */
static bc2_diag_t get_diag(void)
{
    bc2_diag_t d;
    memset(&d, 0, sizeof(d));
    g_rig.ble->get_diag(g_rig.ble->ctx, &d);
    return d;
}

/** The shortage that degrades the controller (every set_data answers HCI 0x07 until the next controller reset). */
static void degrade_controller(void)
{
    nstub_fail_next(NSTUB_FN_SET_DATA, 100000, BLE_HS_HCI_ERR(0x07));
}

/** True if no advertising instance of the simulated controller transmits. */
static bool air_is_silent(void)
{
    for (uint8_t lane = 0; lane < 5; lane++) {
        if (nstub_ctrl_on(lane)) {
            return false;
        }
    }
    return true;
}

/**
 * Run until the controller reset is under way (the sync is pending) or @p max_ms passed.
 * @return 1 if the reset window opened
 */
static int run_until_window(uint32_t max_ms)
{
    for (uint32_t i = 0; i < max_ms && !nstub_sync_pending(); i++) {
        rig_run(1);
    }
    return nstub_sync_pending() ? 1 : 0;
}

/**
 * The sync after a controller reset takes @p sync_ms (the stub used to sync inside the call, so the whole-start retry never
 * met the "not synced" window; the reviewer's finding 1). Nothing that waits for the reset may count as an error: no
 * ble_error, no lane failure (breaker), no fail_streak of any set, no dropped set - and the sets run again afterwards.
 */
static int slow_sync_case(uint32_t sync_ms, uint32_t seed)
{
    rig_init(seed);
    g_rig.tuning.shaper_mode = 2;
    nstub_set_sync_delay(sync_ms);
    CHECK(start_many(8) == 0);
    rig_run(500);
    degrade_controller();
    CHECK(run_until_window(2000) == 1);
    const uint32_t until = g_rig.now + sync_ms + 3000;
    while (g_rig.now < until) {
        rig_run(1);
        CHECK(check_invariants() == 0);              /* includes ble_errors == 0 */
        for (unsigned i = 0; i < 8; i++) {
            CHECK(g_rig.sh.vs[i].active);
            CHECK(g_rig.sh.vs[i].fail_streak == 0);
        }
        CHECK(bc2_shaper_take_dropped(&g_rig.sh) < 0);
    }
    const bc2_diag_t d = get_diag();
    CHECK(d.ctrl_resets == 1 && nstub_host_resets() == 1);
    CHECK(g_rig.stats.ble_errors == 0 && g_rig.sh.lane_resets == 0 && g_rig.chip_resets_honoured == 0);
    const unsigned slots = g_rig.stats.shaper_slots;
    rig_run(1000);
    CHECK(g_rig.stats.shaper_slots > slots + 50);    /* the slots run again */
    return 0;
}

/** A sync after 50 ms (several ticks, far above the old fixed 10 ms). */
static int case_ctrl_reset_slow_sync_50ms(void) { return slow_sync_case(50, 21); }

/** A sync after 400 ms (longer than any short bound a blocking wait could use, still inside the 1 s limit). */
static int case_ctrl_reset_slow_sync_400ms(void) { return slow_sync_case(400, 22); }

/**
 * The host never comes back after the reset: that is a real fault. Inside the 1 s window nothing counts; afterwards
 * the starts fail as "not synced" errors, the lane circuit breaker asks for a chip reset and a stop reports "may still advertise".
 */
static int case_ctrl_reset_sync_never_comes(void)
{
    rig_init(23);
    g_rig.tuning.shaper_mode = 2;
    nstub_set_sync_delay(UINT32_MAX);
    CHECK(start_many(8) == 0);
    rig_run(500);
    degrade_controller();
    CHECK(run_until_window(2000) == 1);
    rig_run(800);
    CHECK(g_rig.stats.ble_errors == 0);              /* still inside the window */
    for (int i = 0; i < 3000 && g_rig.stats.ble_errors == 0; i++) {
        rig_run(1);
    }
    CHECK(g_rig.stats.ble_errors > 0);               /* window over: counted */
    const bc2_diag_t d = get_diag();
    CHECK(d.last_rc == 0xFFFF);                      /* "not synced" is visible in GET_DIAG */
    rig_run(5000);
    CHECK(g_rig.chip_resets_honoured >= 1);          /* the global breaker reset the chip: no endless limbo */
    return 0;
}

/**
 * Inside the reset window the adapter trusts the HCI reset and reports a stop as done; after the window (the sync never
 * came) it no longer claims silence ("may still advertise"), so the shaper would reset the chip.
 */
static int case_ctrl_reset_stop_after_window_resets_chip(void)
{
    rig_init(24);
    nstub_set_sync_delay(UINT32_MAX);
    CHECK(start_many(3) == 0);
    rig_run(100);
    degrade_controller();
    rig_update(1, 7);                                /* direct update: the reset happens inside this call */
    CHECK(nstub_sync_pending());
    CHECK(g_rig.ble->stop(g_rig.ble->ctx, 0));       /* inside the window: nothing to stop */
    rig_run(1200);                                   /* beyond the window */
    CHECK(!g_rig.ble->stop(g_rig.ble->ctx, 2));      /* the HCI reset never finished: unknown, not "silent" */
    return 0;
}

/** Race hook: the host task finishes the controller reset (on_sync) right now. */
static void hook_finish_reset(void)
{
    bc2_ble_host_test_race_hook = NULL;              /* once */
    nstub_sync();
}

/**
 * Interleaving (task 243, 0.4.4): the core task saw "not synced" and refuses a start, then the host task delivers the
 * sync before the refusal chooses its rc. The reset is over, so the answer must be RESETTING (no error, the shaper
 * retries); 0.4.3 answered NOT_READY 0xFFFF there, which counted as a ble_error although the reset was 2 s old news.
 */
static int case_ctrl_reset_sync_arrives_during_refusal(void)
{
    rig_init(40);
    g_rig.tuning.shaper_mode = 2;
    nstub_set_sync_delay(300);
    CHECK(start_many(4) == 0);
    rig_run(200);
    CHECK(g_rig.ble->bench_ctrl_reset(g_rig.ble->ctx));
    CHECK(nstub_sync_pending());
    const uint8_t data[4] = {7, 2, 3, 4};
    uint16_t rc = 0;
    int8_t tx = 0;
    const bc2_set_params_t p = {.flags = 0x01, .interval = 32, .tx_power = BC2_TX_POWER_MAX, .mfr_id = 0xFFF0,
                                .data_len = sizeof(data), .data = data};
    bc2_ble_host_test_race_hook = hook_finish_reset;
    CHECK(g_rig.ble->start(g_rig.ble->ctx, 5, &p, &tx, &rc) == BC2_ERR_BLE_ERROR);
    CHECK(!nstub_sync_pending());                    /* the hook ran: the sync arrived in between */
    CHECK(rc == BC2_RC_RESETTING);
    CHECK(get_diag().last_op != BC2_DIAG_OP_START || get_diag().last_rc != 0xFFFF);   /* nothing recorded as a fault */
    return 0;
}

/**
 * Stops win during the reset window (shaped mode): SET_STOP of one set and STOP_ALL while the sync is pending. Afterwards
 * the stopped sets never transmit again (no slot may bring them back), the others do.
 */
static int case_ctrl_reset_stop_in_window(void)
{
    rig_init(25);
    g_rig.tuning.shaper_mode = 2;
    nstub_set_sync_delay(300);
    CHECK(start_many(8) == 0);
    rig_run(500);
    degrade_controller();
    CHECK(run_until_window(2000) == 1);
    rig_run(20);
    CHECK(nstub_sync_pending());
    bc2_shaper_stop(&g_rig.sh, 3, &g_rig.tuning, g_rig.now);   /* SET_STOP in the window */
    rig_run(2500);
    CHECK(!g_rig.sh.vs[3].active);                   /* gone, never restarted */
    CHECK(g_rig.sh.vs[2].active && g_rig.sh.vs[4].active);
    CHECK(g_rig.stats.ble_errors == 0 && g_rig.chip_resets_honoured == 0);
    CHECK(g_rig.stats.shaper_slots > 0);
    return 0;
}

/** STOP_ALL in the window: not a single lane transmits at any moment afterwards, no set comes back. */
static int case_ctrl_reset_stop_all_in_window(void)
{
    rig_init(26);
    g_rig.tuning.shaper_mode = 2;
    nstub_set_sync_delay(300);
    CHECK(start_many(8) == 0);
    rig_run(500);
    degrade_controller();
    CHECK(run_until_window(2000) == 1);
    rig_run(20);
    bc2_shaper_stop_all(&g_rig.sh);
    CHECK(!bc2_shaper_take_reset(&g_rig.sh));        /* stopping inside the window needs no chip reset */
    const unsigned slots = g_rig.stats.shaper_slots;
    for (int i = 0; i < 2500; i++) {
        rig_run(1);
        CHECK(air_is_silent());
    }
    CHECK(g_rig.stats.shaper_slots == slots);
    CHECK(g_rig.stats.ble_errors == 0);
    return 0;
}

/**
 * Direct mode (3 sets, protocol 1.0 behaviour): an update runs into the shortage and resets the controller. The firmware
 * restarts the sets itself once the sync is back, the host sees no EVT_SET_STOPPED; an update and a new SET_START that arrive
 * during the window are accepted (ACK OK) and take effect after the sync.
 */
static int direct_restart_case(uint32_t sync_ms, uint32_t seed)
{
    rig_init(seed);
    nstub_set_sync_delay(sync_ms);
    CHECK(start_many(3) == 0);
    rig_run(200);
    degrade_controller();
    const uint8_t data[4] = {1, 99, 3, 4};
    uint16_t rc = 0;
    CHECK(bc2_shaper_update(&g_rig.sh, 1, 0xFFF0, data, sizeof(data), &g_rig.tuning, &rc, g_rig.now) == BC2_OK);
    CHECK(sync_ms == 0 || nstub_sync_pending());
    rig_run(5);                                      /* the adapter's failure report reaches the shaper */
    CHECK(rig_start(3, 0x01) == BC2_OK);             /* SET_START during the window */
    const uint8_t data2[4] = {2, 77, 3, 4};
    CHECK(bc2_shaper_update(&g_rig.sh, 2, 0xFFF0, data2, sizeof(data2), &g_rig.tuning, &rc, g_rig.now) == BC2_OK);
    rig_run(sync_ms + 500);
    CHECK(bc2_shaper_take_dropped(&g_rig.sh) < 0);   /* no EVT_SET_STOPPED for any set */
    for (uint8_t i = 0; i < 4; i++) {
        CHECK(g_rig.sh.vs[i].active && g_rig.sh.vs[i].lane >= 0);
        CHECK(nstub_ctrl_on((uint8_t)g_rig.sh.vs[i].lane));   /* and it transmits again */
    }
    CHECK(g_rig.sh.vs[1].data[1] == 99 && g_rig.sh.vs[2].data[1] == 77);   /* the data of the updates is what restarts */
    CHECK(g_rig.stats.ble_errors == 0 && g_rig.chip_resets_honoured == 0);
    CHECK(get_diag().ctrl_resets == 1);
    return 0;
}

static int case_ctrl_reset_direct_sets_restart(void) { return direct_restart_case(0, 27); }
static int case_ctrl_reset_direct_sets_restart_slow(void) { return direct_restart_case(120, 28); }

/** A stop in the window of a direct set wins over the restart: the set is gone and stays silent. */
static int case_ctrl_reset_direct_stop_in_window(void)
{
    rig_init(29);
    nstub_set_sync_delay(200);
    CHECK(start_many(3) == 0);
    rig_run(200);
    degrade_controller();
    rig_update(0, 5);
    CHECK(nstub_sync_pending());
    rig_run(5);
    bc2_shaper_stop(&g_rig.sh, 1, &g_rig.tuning, g_rig.now);
    rig_run(1000);
    CHECK(!g_rig.sh.vs[1].active);
    CHECK(g_rig.sh.vs[0].active && g_rig.sh.vs[2].active);
    CHECK(nstub_ctrl_on(0) && nstub_ctrl_on(2) && !nstub_ctrl_on(1));
    return 0;
}

/**
 * Rate guard: a shortage that comes back after every controller reset must not loop. The first reset is performed, the
 * following ones are refused for 10 s; the failing starts count as errors and the circuit breaker resets the chip.
 */
static int case_ctrl_reset_rate_limit(void)
{
    rig_init(30);
    g_rig.tuning.shaper_mode = 2;
    CHECK(start_many(8) == 0);
    rig_run(500);
    int soft_resets_at_chip_reset = -1;
    for (int i = 0; i < 20000 && g_rig.chip_resets_honoured == 0; i++) {
        degrade_controller();                        /* the shortage comes back at once, after every reset */
        rig_run(1);
        if (g_rig.chip_resets_honoured > 0) {
            soft_resets_at_chip_reset = nstub_host_resets();
        }
    }
    printf("  soft resets before the chip reset: %d, ble_errors %u\n", soft_resets_at_chip_reset, g_rig.stats.ble_errors);
    CHECK(g_rig.chip_resets_honoured == 1);          /* escalated to the breaker */
    CHECK(soft_resets_at_chip_reset == 1);           /* exactly one soft reset, the others were refused */
    CHECK(g_rig.stats.ble_errors > 0);               /* the failure is visible */
    return 0;
}

/** A shortage 5 s after a reset is refused (inside 10 s), one 11 s after is served; the bench hook ignores the guard. */
static int case_ctrl_reset_rate_distance(void)
{
    rig_init(31);
    g_rig.tuning.shaper_mode = 2;
    CHECK(start_many(8) == 0);
    rig_run(500);
    CHECK(g_rig.ble->bench_ctrl_reset(g_rig.ble->ctx));           /* bench hook: starts a reset */
    rig_run(5000);
    CHECK(nstub_host_resets() == 1);
    nstub_fail_next(NSTUB_FN_SET_DATA, 20, BLE_HS_HCI_ERR(0x07));   /* a shortage that ends by itself after 20 calls */
    rig_run(3000);                                                /* about 8.5 s after the bench reset: refused */
    CHECK(nstub_host_resets() == 1);
    rig_run(3000);
    CHECK(g_rig.ble->bench_ctrl_reset(g_rig.ble->ctx));           /* the hook is not rate limited */
    CHECK(nstub_host_resets() == 2);
    rig_run(11000);
    degrade_controller();
    rig_run(1500);
    CHECK(nstub_host_resets() == 3);                              /* 10 s later an automatic reset is allowed again */
    return 0;
}

/* ------------------------------------------------------------------------- */
/* The same through bc2_core (HELLO, keep-alive, button) on the real adapter  */
/* ------------------------------------------------------------------------- */

/** bc2_core + real adapter + simulated NimBLE. */
typedef struct {
    bc2_core_t core;
    bc2_framer_t out;                  /**< parses what the core writes */
    uint32_t now;                      /**< simulated ms */
    uint8_t seq;
    int set_stopped_events;            /**< EVT_SET_STOPPED frames seen */
    int timeout_events;
    int hard_resets;
    uint16_t last_pong_mask;           /**< active_mask of the last PONG */
    int last_ack_status;               /**< status of the last ACK, -1 = none */
} crig_t;

static crig_t g_cr;

#define CCHECK(cond)                                                                           \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            printf("  FAIL %s:%d: %s (t=%u ms)\n", __FILE__, __LINE__, #cond, (unsigned)g_cr.now); \
            return 1;                                                                          \
        }                                                                                      \
    } while (0)

static void cr_write(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    bc2_frame_t fr;
    for (size_t i = 0; i < len; i++) {
        bc2_framer_push(&g_cr.out, data[i], 0);
        while (bc2_framer_next(&g_cr.out, &fr)) {
            if (fr.type == BC2_MSG_EVT_SET_STOPPED) {
                g_cr.set_stopped_events++;
            } else if (fr.type == BC2_MSG_EVT_TIMEOUT) {
                g_cr.timeout_events++;
            } else if (fr.type == BC2_MSG_PONG && fr.len >= 3) {
                g_cr.last_pong_mask = (uint16_t)(fr.payload[1] | (fr.payload[2] << 8));
            } else if (fr.type == BC2_MSG_ACK && fr.len >= 2) {
                g_cr.last_ack_status = fr.payload[1];
            }
        }
    }
}

static uint32_t cr_now_us(void *ctx) { (void)ctx; return g_cr.now * 1000u; }
static void cr_hard_reset(void *ctx) { (void)ctx; g_cr.hard_resets++; }

static void crig_init(uint32_t seed)
{
    memset(&g_cr, 0, sizeof(g_cr));
    g_cr.last_ack_status = -1;
    bc2_framer_init(&g_cr.out);
    nstub_reset(seed);
    bc2_ble_host_test_reset();
    bc2_ble_init();
    nstub_sync();
    const bc2_io_ops_t io = {.ctx = NULL, .write = cr_write, .now_us = cr_now_us, .hard_reset = cr_hard_reset};
    bc2_core_init(&g_cr.core, bc2_ble_ops(), NULL, &io);
    bc2_ble_set_wake(on_wake);
}

/** Send one request to the core. */
static void crig_send(uint8_t type, const uint8_t *payload, uint8_t len)
{
    bc2_frame_t fr = {.type = type, .seq = g_cr.seq++, .len = len};
    uint8_t wire[BC2_MAX_FRAME];
    if (len > 0) {
        memcpy(fr.payload, payload, len);
    }
    const size_t n = bc2_frame_encode(&fr, wire, sizeof(wire));
    bc2_core_on_bytes(&g_cr.core, wire, n, g_cr.now);
}

static void crig_hello(uint16_t keepalive_ms)
{
    const uint8_t p[4] = {BC2_PROTO_MAJOR, BC2_PROTO_MINOR, (uint8_t)(keepalive_ms & 0xFFu), (uint8_t)(keepalive_ms >> 8)};
    crig_send(BC2_MSG_HELLO, p, sizeof(p));
}

static void crig_tuning(uint8_t key, int32_t value)
{
    const uint8_t p[5] = {key, (uint8_t)(value & 0xFF), (uint8_t)((value >> 8) & 0xFF), 0, 0};
    crig_send(BC2_MSG_SET_TUNING, p, sizeof(p));
}

static void crig_start(uint8_t id)
{
    const uint8_t p[12] = {id, 0x01, 32, 0, 127, 0xF0, 0xFF, 4, id, 2, 3, 4};
    crig_send(BC2_MSG_SET_START, p, sizeof(p));
}

/** Advance @p ms; the host sends a PING every 100 ms while @p keepalive_pings is set. */
static void crig_run(uint32_t ms, bool keepalive_pings)
{
    for (uint32_t i = 0; i < ms; i++) {
        nstub_tick(1);
        g_cr.now++;
        if (keepalive_pings && g_cr.now % 100u == 0) {
            crig_send(BC2_MSG_PING, NULL, 0);
        }
        bc2_core_tick(&g_cr.core, g_cr.now);
    }
}

static int crig_run_until_window(uint32_t max_ms)
{
    for (uint32_t i = 0; i < max_ms && !nstub_sync_pending(); i++) {
        crig_run(1, true);
    }
    return nstub_sync_pending() ? 1 : 0;
}

/** Eight shaped sets running, the controller degrades, the reset window is open (sync after @p sync_ms). */
static int crig_open_window(uint16_t keepalive_ms, uint32_t sync_ms, uint32_t seed)
{
    crig_init(seed);
    nstub_set_sync_delay(sync_ms);
    crig_hello(keepalive_ms);
    crig_tuning(BC2_TUNE_SHAPER_MODE, 2);
    for (uint8_t i = 0; i < 8; i++) {
        crig_start(i);
    }
    crig_run(500, true);
    nstub_fail_next(NSTUB_FN_SET_DATA, 100000, BLE_HS_HCI_ERR(0x07));
    CCHECK(crig_run_until_window(2000) == 1);
    return 0;
}

/**
 * Whatever happened in the window: from now on nothing transmits, no set is running (PONG active_mask 0 while the session
 * lives) and the core did not reset the chip.
 */
static int crig_expect_silence(uint32_t ms, bool session_alive)
{
    for (uint32_t i = 0; i < ms; i++) {
        crig_run(1, session_alive);
        CCHECK(air_is_silent());
    }
    if (session_alive) {
        g_cr.last_pong_mask = 0xFFFFu;
        crig_send(BC2_MSG_PING, NULL, 0);
        CCHECK(g_cr.last_pong_mask == 0);
    }
    CCHECK(g_cr.hard_resets == 0);
    return 0;
}

static int case_core_stop_all_in_window(void)
{
    CHECK(crig_open_window(1000, 300, 40) == 0);
    crig_run(20, true);
    crig_send(BC2_MSG_STOP_ALL, NULL, 0);
    CCHECK(g_cr.last_ack_status == BC2_OK);
    return crig_expect_silence(2000, true);
}

static int case_core_hello_in_window(void)
{
    CHECK(crig_open_window(1000, 300, 41) == 0);
    crig_run(20, true);
    crig_hello(1000);                                /* a new session: HELLO starts from silence */
    return crig_expect_silence(2000, true);
}

static int case_core_keepalive_lost_in_window(void)
{
    CHECK(crig_open_window(200, 900, 42) == 0);      /* shortest keep-alive, a window that outlasts it */
    g_cr.timeout_events = 0;
    for (uint32_t i = 0; i < 1500; i++) {            /* the host goes silent from here on */
        crig_run(1, false);
        if (g_cr.timeout_events > 0) {
            CCHECK(air_is_silent());
        }
    }
    CCHECK(g_cr.timeout_events == 1);
    return crig_expect_silence(1500, false);
}

static int case_core_button_in_window(void)
{
    CHECK(crig_open_window(1000, 300, 43) == 0);
    crig_run(20, true);
    bc2_core_on_button(&g_cr.core, g_cr.now);
    return crig_expect_silence(2000, true);
}

/** The host sees no EVT_SET_STOPPED for direct sets that the firmware restarts; the bench key triggers a reset. */
static int case_core_bench_key_direct_sets_survive(void)
{
    crig_init(44);
    nstub_set_sync_delay(80);
    crig_hello(1000);
    for (uint8_t i = 0; i < 3; i++) {
        crig_start(i);
    }
    crig_run(300, true);
    crig_send(BC2_MSG_PING, NULL, 0);
    CCHECK(g_cr.last_pong_mask == 0x7);
    crig_tuning(BC2_TUNE_BENCH_CTRL_RESET, 1);
    CCHECK(g_cr.last_ack_status == BC2_OK);
    CCHECK(nstub_sync_pending());
    crig_run(600, true);
    CCHECK(g_cr.set_stopped_events == 0);
    crig_send(BC2_MSG_PING, NULL, 0);
    CCHECK(g_cr.last_pong_mask == 0x7);
    for (uint8_t lane = 0; lane < 3; lane++) {
        CCHECK(nstub_ctrl_on(lane));
    }
    CCHECK(nstub_host_resets() == 1);
    return 0;
}

/* ------------------------------------------------------------------------- */
/* Randomized run                                                             */
/* ------------------------------------------------------------------------- */

static uint32_t g_rng;

static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

/**
 * Random host behaviour for @p ms milliseconds: starts with mixed PDU kinds, update bursts (2 % with a failing
 * in-place set_data), stops, stop_all, sets counts around the direct / shaped border of 5 / 6.
 */
static int random_run(uint32_t seed, uint32_t ms)
{
    static const uint8_t kinds[4] = {0x01, 0x03, 0x05, 0x00};
    bool running[16] = {false};
    rig_init(seed);
    g_rng = seed * 2654435761u + 1u;
    nstub_set_event_delay(0, 8);
    for (uint32_t t = 0; t < ms; t++) {
        if (t % 2 == 0) {
            const uint8_t id = (uint8_t)(rnd() % 16u);
            const uint32_t pick = rnd() % 100u;
            if (pick < 45 && !running[id]) {
                running[id] = rig_start(id, kinds[rnd() % 4u]) == BC2_OK;
            } else if (pick < 80 && running[id]) {
                const bool fail = rnd() % 10u == 0 && g_rig.sh.vs[id].lane >= 0;
                if (fail) {
                    nstub_fail_next(NSTUB_FN_SET_DATA, 1, BLE_HS_HCI_ERR(0x0C));
                }
                rig_update(id, (uint8_t)t);
                nstub_fail_next(NSTUB_FN_SET_DATA, 0, 0);
            } else if (pick < 85 && running[id]) {
                bc2_shaper_stop(&g_rig.sh, id, &g_rig.tuning, g_rig.now);
                running[id] = false;
            }
            if (rnd() % 400u == 0) {                 /* a reconnect of the host: everything off, then it starts again */
                bc2_shaper_stop_all(&g_rig.sh);
                memset(running, 0, sizeof(running));
            }
        }
        int dropped;
        while ((dropped = bc2_shaper_take_dropped(&g_rig.sh)) >= 0) {
            running[dropped] = false;
        }
        rig_run(1);
        if (check_invariants() != 0) {
            printf("  seed %u failed at step %u\n", (unsigned)seed, (unsigned)t);
            return 1;
        }
    }
    return 0;
}

static int case_random(void)
{
    for (uint32_t seed = 1; seed <= 20; seed++) {
        if (random_run(seed, 200000) != 0) {
            return 1;
        }
        printf("  seed %u ok: %u slots, %u completes, %d chip resets\n", (unsigned)seed, (unsigned)g_rig.stats.shaper_slots,
               (unsigned)g_rig.stats.shaper_completes, g_rig.chip_resets_honoured);
    }
    return 0;
}

/* ------------------------------------------------------------------------- */

static const struct {
    const char *name;
    int (*fn)(void);
} CASES[] = {
    {"baseline", case_baseline},
    {"h1_update_fallback_race", case_h1_update_fallback_race},
    {"h1_stale_event_after_stop", case_h1_stale_event_after_stop},
    {"h1_termination_during_stop", case_h1_termination_during_stop},
    {"h4_ghost_instance_heals", case_h4_ghost_instance_heals},
    {"breaker_poisoned_lane", case_breaker_poisoned_lane},
    {"diag_names_the_failure", case_diag_names_the_failure},
    {"transient_memory_error_recovers", case_transient_memory_error_recovers},
    {"transient_memory_error_persists", case_transient_memory_error_persists},
    {"transient_update_recovers", case_transient_update_recovers},
    {"degraded_controller_is_reset", case_degraded_controller_is_reset},
    {"repeated_controller_resets_keep_the_sets", case_repeated_controller_resets_keep_the_sets},
    {"rare_shortage_does_not_reset", case_rare_shortage_does_not_reset},
    {"other_error_not_transient", case_other_error_not_transient},
    {"ctrl_reset_slow_sync_50ms", case_ctrl_reset_slow_sync_50ms},
    {"ctrl_reset_slow_sync_400ms", case_ctrl_reset_slow_sync_400ms},
    {"ctrl_reset_sync_never_comes", case_ctrl_reset_sync_never_comes},
    {"ctrl_reset_stop_after_window_resets_chip", case_ctrl_reset_stop_after_window_resets_chip},
    {"ctrl_reset_sync_arrives_during_refusal", case_ctrl_reset_sync_arrives_during_refusal},
    {"ctrl_reset_stop_in_window", case_ctrl_reset_stop_in_window},
    {"ctrl_reset_stop_all_in_window", case_ctrl_reset_stop_all_in_window},
    {"ctrl_reset_direct_sets_restart", case_ctrl_reset_direct_sets_restart},
    {"ctrl_reset_direct_sets_restart_slow", case_ctrl_reset_direct_sets_restart_slow},
    {"ctrl_reset_direct_stop_in_window", case_ctrl_reset_direct_stop_in_window},
    {"ctrl_reset_rate_limit", case_ctrl_reset_rate_limit},
    {"ctrl_reset_rate_distance", case_ctrl_reset_rate_distance},
    {"core_stop_all_in_window", case_core_stop_all_in_window},
    {"core_hello_in_window", case_core_hello_in_window},
    {"core_keepalive_lost_in_window", case_core_keepalive_lost_in_window},
    {"core_button_in_window", case_core_button_in_window},
    {"core_bench_key_direct_sets_survive", case_core_bench_key_direct_sets_survive},
    {"random", case_random},
};

int main(int argc, char **argv)
{
    if (argc != 2) {
        printf("usage: %s <case>\n", argv[0]);
        return 2;
    }
    for (size_t i = 0; i < sizeof(CASES) / sizeof(CASES[0]); i++) {
        if (strcmp(argv[1], CASES[i].name) == 0) {
            const int rc = CASES[i].fn();
            printf("%s: %s\n", CASES[i].name, rc == 0 ? "PASS" : "FAIL");
            return rc;
        }
    }
    printf("unknown case %s\n", argv[1]);
    return 2;
}
