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
#include "bc2_shaper.h"
#include "host/ble_hs.h"
#include "nimble_stub.h"

void bc2_ble_host_test_reset(void);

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
