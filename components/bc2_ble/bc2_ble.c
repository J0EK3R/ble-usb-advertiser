/**
 * @file bc2_ble.c
 * @brief NimBLE extended-advertising adapter used with legacy PDUs only (see docs/protocol.md).
 *
 * Every LANE (the ops speak of "set_id", which since protocol 1.3 is the lane number chosen by the
 * shaper) maps to one NimBLE instance with legacy_pdu = 1, so only 31 byte legacy PDUs on channels
 * 37/38/39 appear on air. Updates change the data of the running instance in place (legal for legacy
 * PDUs), which keeps the latency to a few milliseconds.
 *
 * Slots (protocol 1.3): a lane started with max_events > 0 stops by itself after that many advertising
 * events. NimBLE reports this as BLE_GAP_EVENT_ADV_COMPLETE (ble_gap_rx_adv_set_terminated(): the
 * controller status 0x43 "limit reached" arrives as reason BLE_HS_ETIMEOUT, whereas an ended connectable
 * advertisement has reason 0 and a connection handle). The adapter queues the lane in a bit mask that the
 * shaper polls with take_done() and wakes the core task through the wake callback.
 *
 * Stale completions: NimBLE clears its per-instance "advertising" state when it PROCESSES the controller's
 * termination event, not when the controller ends the run. A termination that is still queued in the host task
 * while the lane is stopped (and maybe started again) would otherwise be taken for the completion of the new
 * slot, release the lane while it still transmits and make the next start fail with EBUSY / "command
 * disallowed". op_stop() therefore queues a marker event behind it (the host task works in arrival order):
 * every completion that is delivered before the marker belongs to a run that was stopped and is ignored.
 *
 * Controller reset (task 243, firmware 0.4.2 / 0.4.3): a memory shortage of the controller that outlasts the retries is
 * cured by an HCI reset through the host (recover_controller()). The reset is asynchronous: until on_sync() the adapter
 * answers start / update with RC_RESETTING (no error, nobody waits), the shaper restarts the sets afterwards, stops need no
 * NimBLE call, and a rate guard keeps resets at least 10 s apart.
 *
 * Threading: bc2_core calls the ops from the USB/core task, NimBLE calls gap_event() from the
 * host task. Shared state is guarded by a short critical section that is never held while
 * calling into NimBLE, so no lock-order problems with the host mutex can arise.
 */
#include "bc2_ble.h"

#include <string.h>

#include "esp_mac.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "esp_rom_sys.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "sdkconfig.h"

/** Number of usable instances: NimBLE has 1 + CONFIG_BT_NIMBLE_MAX_EXT_ADV_INSTANCES. */
#define NIMBLE_INSTANCES (CONFIG_BT_NIMBLE_MAX_EXT_ADV_INSTANCES + 1)
/** Sets offered to the host: Kconfig limit capped by the compiled-in instance count. */
#define MAX_SETS ((CONFIG_BC2ADV_MAX_SETS) < (NIMBLE_INSTANCES) ? (CONFIG_BC2ADV_MAX_SETS) : (NIMBLE_INSTANCES))
/** rc value reported when the host is not synced yet (and no controller reset of ours is the reason). */
#define RC_NOT_READY 0xFFFFu
/** rc value of a start / update refused only because our own controller reset is still running: BC2_RC_RESETTING. */
#define RC_RESETTING BC2_RC_RESETTING
/**
 * How long a controller reset may take until the host is synced again before the adapter calls it a failure (ms).
 * Measured resets finish within one 10 ms tick. The bound is a trade-off: the lanes do not transmit during the window,
 * so it must stay below the shortest sensible keep-alive (200 ms is the protocol minimum, the default is 1000 ms) times
 * a few and it must be long enough for a controller that needs the 100 ms resync retry of NimBLE a few times.
 * Nobody waits in it: the adapter answers RESETTING at once and wakes the core task when the sync is back.
 */
#define CTRL_SYNC_LIMIT_US (1000LL * 1000LL)
/**
 * Minimum distance between two automatic controller resets (us). A controller reset ends every advertising instance,
 * every GATT link and the scan; the bench needed 6 - 9 of them in 30 minutes (one per 3 - 5 minutes). A shortage that
 * comes back within 10 s is not cured by a reset: the adapter then refuses the next one and the calls fail as ordinary
 * errors, which the lane circuit breaker turns into a chip reset (see recover_controller()).
 */
#define CTRL_RESET_MIN_GAP_US (10LL * 1000LL * 1000LL)

/** Per-instance state shared between the core task and the NimBLE host task. */
typedef struct {
    bool active;          /**< set is supposed to advertise (a restart is wanted when it stops) */
    bool needs_restart;   /**< restart failed while a connection was still open, retry on disconnect */
    uint8_t flags;        /**< SET_START flags (AD flags bit, PDU type) */
    uint8_t max_events;   /**< event limit the lane was started with (0 = until stopped = not a slot) */
    bool slot;            /**< a limited slot is on air: its ADV_COMPLETE means "slot done" */
    bool guard;           /**< a marker is queued: completions delivered before it are stale (stopped run) */
    bool marker_queued;   /**< the guard marker event of this lane is in the host task queue */
    uint32_t stop_seq;    /**< number of op_stop() calls (a stop while the marker is queued needs a second round) */
    uint32_t marker_seq;  /**< stop_seq the queued marker was posted for */
    bool cfg_valid;       /**< the NimBLE instance is configured with @c cfg (so a slot may reuse it) */
    bool lost;            /**< a controller reset removed the instance: op_stop() has nothing to stop any more (set on every lane,
                               *   also idle ones: the HCI reset of the controller ends all advertising) */
    struct {
        uint8_t flags;
        int8_t tx_power;
        uint8_t chan_map;
        uint16_t interval;
        uint16_t spread;
    } cfg;                /**< parameters of the configured instance */
} inst_t;

/** Asynchronous failure of a set, collected for bc2_core_tick(). */
typedef struct {
    bool pending;
    uint8_t reason;
} failure_t;

static inst_t s_inst[MAX_SETS];
static failure_t s_fail[MAX_SETS];
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;   /* guards s_inst / s_fail / counters */
static uint32_t s_done;                                      /* lanes whose slot completed, bit n = lane n (s_mux) */
static void (*s_wake)(void);                                 /* called after a slot completed (host task) */
static volatile bool s_synced;                               /* host synced with the controller */
static bool s_resetting;                                     /* we reset the controller and wait for the sync (s_mux) */
static int64_t s_reset_start_us;                             /* when that reset began (s_mux) */
static int64_t s_last_reset_us;                              /* start of the last controller reset (s_mux) */
static bool s_reset_seen;                                    /* s_last_reset_us is valid (s_mux) */
static int s_connections;                                    /* currently open (to be terminated) links */
static uint8_t s_mac[6];                                     /* Bluetooth MAC, display order */
static struct ble_npl_event s_guard_ev[MAX_SETS];            /* marker events (one per lane, reused) */
static uint64_t s_sd_hist;                                   /* last 64 set_data calls, bit set = first try hit HCI 0x07 (s_mux) */
static uint32_t s_fallback_updates;                          /* debug: updates needing stop/set/start */

/** Failure statistics of the adapter, reported by GET_DIAG (guarded by s_mux). */
#define DIAG_TABLE 8u                                        /* distinct (operation, rc) pairs that are counted */
static struct {
    uint8_t last_op, last_lane;                              /* the last failed NimBLE call */
    uint16_t last_rc;
    struct { uint8_t op; uint16_t rc; uint32_t count; } rc_hist[DIAG_TABLE];
    uint32_t stale_events, heals, mbuf_alloc_fail, transient, ctrl_resets;
    int mbuf_free_min;                                       /* lowest os_msys_num_free() seen, -1 = never sampled */
} s_diag = {.mbuf_free_min = -1};

/* ------------------------------------------------------------------------- */
/* Helpers                                                                    */
/* ------------------------------------------------------------------------- */

/** Record an asynchronous failure and mark the set inactive. */
static void report_failure(uint8_t id, uint8_t reason)
{
    portENTER_CRITICAL(&s_mux);
    s_inst[id].active = false;
    s_inst[id].needs_restart = false;
    s_fail[id].pending = true;
    s_fail[id].reason = reason;
    portEXIT_CRITICAL(&s_mux);
}

/**
 * Record the result of a NimBLE call that can fail: successes are ignored, a failure becomes the "last failure" and
 * is counted in a small table of (operation, rc) pairs. Returns @p rc so calls can be wrapped in place.
 */
static int note_rc(bc2_diag_op_t op, uint8_t lane, int rc)
{
    if (rc == 0) {
        return rc;
    }
    portENTER_CRITICAL(&s_mux);
    s_diag.last_op = (uint8_t)op;
    s_diag.last_lane = lane;
    s_diag.last_rc = (uint16_t)(rc & 0xFFFF);
    unsigned slot = DIAG_TABLE;                              /* matching entry, else a free one, else the weakest */
    unsigned weakest = 0;
    for (unsigned i = 0; i < DIAG_TABLE; i++) {
        if (s_diag.rc_hist[i].count == 0 || (s_diag.rc_hist[i].op == (uint8_t)op && s_diag.rc_hist[i].rc == s_diag.last_rc)) {
            slot = i;
            break;
        }
        if (s_diag.rc_hist[i].count < s_diag.rc_hist[weakest].count) {
            weakest = i;
        }
    }
    if (slot == DIAG_TABLE) {
        slot = weakest;                                      /* table full: the least frequent pair makes room */
        s_diag.rc_hist[slot].count = 0;
    }
    s_diag.rc_hist[slot].op = (uint8_t)op;
    s_diag.rc_hist[slot].rc = s_diag.last_rc;
    s_diag.rc_hist[slot].count++;
    portEXIT_CRITICAL(&s_mux);
    return rc;
}

/** Copy the advertising bytes into a fresh mbuf (ownership passes to the NimBLE call). */
static struct os_mbuf *make_mbuf(const uint8_t *bytes, size_t len)
{
    const int free_now = os_msys_num_free();                 /* diagnostics: low-water mark of the shared pool */
    portENTER_CRITICAL(&s_mux);
    if (s_diag.mbuf_free_min < 0 || free_now < s_diag.mbuf_free_min) {
        s_diag.mbuf_free_min = free_now;
    }
    portEXIT_CRITICAL(&s_mux);
    struct os_mbuf *m = os_msys_get_pkthdr((uint16_t)len, 0);
    if (m == NULL) {
        portENTER_CRITICAL(&s_mux);
        s_diag.mbuf_alloc_fail++;
        portEXIT_CRITICAL(&s_mux);
    }
    if (m != NULL && len > 0 && os_mbuf_append(m, bytes, (uint16_t)len) != 0) {
        os_mbuf_free_chain(m);
        return NULL;
    }
    return m;
}

/** Distinct static random address per instance, derived from the MAC (top two bits set). */
static void make_address(uint8_t id, ble_addr_t *addr)
{
    addr->type = BLE_ADDR_RANDOM;
    for (int i = 0; i < 6; i++) {
        addr->val[i] = s_mac[5 - i];             /* NimBLE stores addresses little endian */
    }
    addr->val[0] = (uint8_t)(addr->val[0] ^ (id + 1u));   /* last byte differs per instance */
    addr->val[5] |= 0xC0;                         /* static random address marker */
}

/** Ask the core task to run now (a slot completed, the next one should start without waiting for the tick). */
static void wake_core(void)
{
    if (s_wake != NULL) {
        s_wake();
    }
}

/** Try to (re)start an instance after its advertising ended (connection attempt). */
static void restart_instance(uint8_t id)
{
    bool active;
    portENTER_CRITICAL(&s_mux);
    active = s_inst[id].active;
    portEXIT_CRITICAL(&s_mux);
    if (!active) {
        return;                                   /* stopped by the host in the meantime */
    }
    const int rc = note_rc(BC2_DIAG_OP_RESTART, id, ble_gap_ext_adv_start(id, 0, 0));
    if (rc == 0 || rc == BLE_HS_EALREADY) {
        return;
    }
    bool connected;
    portENTER_CRITICAL(&s_mux);
    connected = s_connections > 0;
    if (connected) {
        s_inst[id].needs_restart = true;          /* the open link may block us, retry on disconnect */
    }
    portEXIT_CRITICAL(&s_mux);
    if (!connected) {
        report_failure(id, BC2_STOP_BLE_ERROR);
    }
}

/** Retry all restarts that were postponed because of an open connection. */
static void retry_pending_restarts(void)
{
    for (uint8_t id = 0; id < MAX_SETS; id++) {
        bool retry;
        portENTER_CRITICAL(&s_mux);
        retry = s_inst[id].active && s_inst[id].needs_restart;
        s_inst[id].needs_restart = false;
        portEXIT_CRITICAL(&s_mux);
        if (retry) {
            const int rc = note_rc(BC2_DIAG_OP_RESTART, id, ble_gap_ext_adv_start(id, 0, 0));
            if (rc != 0 && rc != BLE_HS_EALREADY) {
                report_failure(id, BC2_STOP_DISCONNECT_FAILED);
            }
        }
    }
}

/**
 * Host task: the guard marker of a lane arrived, so every completion queued before the last op_stop() of the lane
 * has been delivered (and ignored). If the lane was stopped again meanwhile the marker goes round once more.
 */
static void guard_marker(struct ble_npl_event *ev)
{
    const uint8_t id = (uint8_t)(uintptr_t)ble_npl_event_get_arg(ev);
    bool again;
    portENTER_CRITICAL(&s_mux);
    again = s_inst[id].stop_seq != s_inst[id].marker_seq;
    if (again) {
        s_inst[id].marker_seq = s_inst[id].stop_seq;
    } else {
        s_inst[id].guard = false;
        s_inst[id].marker_queued = false;
    }
    portEXIT_CRITICAL(&s_mux);
    if (again) {
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), ev);
    }
}

/**
 * GAP callback of every instance (arg = instance id). The stick does not offer any service:
 * a connection attempt on the connectable ADV_IND is terminated immediately and advertising
 * continues.
 */
static int gap_event(struct ble_gap_event *event, void *arg)
{
    const uint8_t id = (uint8_t)(uintptr_t)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            portENTER_CRITICAL(&s_mux);
            s_connections++;
            portEXIT_CRITICAL(&s_mux);
            /* If the terminate request fails the link stays open and the connectable set stays
             * down: tell the host instead of failing silently. */
            if (ble_gap_terminate(event->connect.conn_handle, BLE_ERR_REM_USER_CONN_TERM) != 0) {
                report_failure(id, BC2_STOP_DISCONNECT_FAILED);
            }
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        portENTER_CRITICAL(&s_mux);
        if (s_connections > 0) {
            s_connections--;
        }
        portEXIT_CRITICAL(&s_mux);
        retry_pending_restarts();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE: {
        bool slot;
        portENTER_CRITICAL(&s_mux);
        if (s_inst[id].guard) {                   /* completion of a run that op_stop() already ended: ignore it */
            s_diag.stale_events++;
            const bool running_again = s_inst[id].active;
            const uint8_t limit = s_inst[id].max_events;
            portEXIT_CRITICAL(&s_mux);
            if (running_again) {
                /* NimBLE cleared its "advertising" state for this instance when it processed the stale event,
                 * although a newer run is on air. Enabling an enabled instance is legal (the controller restarts
                 * its event counter): that puts the host state right again. */
                note_rc(BC2_DIAG_OP_RESTART, id, ble_gap_ext_adv_start(id, 0, limit));
                portENTER_CRITICAL(&s_mux);
                s_diag.heals++;
                portEXIT_CRITICAL(&s_mux);
            }
            break;
        }
        slot = s_inst[id].slot;
        if (slot) {
            s_inst[id].slot = false;
            s_done |= 1u << id;                   /* reason BLE_HS_ETIMEOUT = events sent; 0 = a peer connected */
        }
        portEXIT_CRITICAL(&s_mux);
        if (slot) {
            wake_core();                          /* the shaper starts the next slot, no restart here */
        } else {
            restart_instance(id);                 /* advertising ended because a peer connected */
        }
        break;
    }
    default:
        break;
    }
    return 0;
}

/** Set the (empty) scan response that the controller requires for scannable legacy sets. */
static int set_empty_scan_response(uint8_t id)
{
    return note_rc(BC2_DIAG_OP_RSP_SET_DATA, id, ble_gap_ext_adv_rsp_set_data(id, make_mbuf(NULL, 0)));
}

/** Convert a NimBLE return code to the 16 bit value reported to the host. */
static uint16_t rc16(int rc)
{
    return (uint16_t)(rc & 0xFFFF);
}

/**
 * True if @p rc says "the controller / host is out of memory right now": HCI 0x07 (Memory Capacity Exceeded) or
 * the host's own ENOMEM. These are momentary shortages (the controller frees the memory of a removed instance
 * lazily, a burst of configure / set_data can overtake it), not a broken lane, so a start is retried once.
 */
static bool is_transient_memory_error(uint16_t rc)
{
    return rc == BLE_HS_HCI_ERR(BLE_ERR_MEM_CAPACITY) || rc == BLE_HS_ENOMEM || rc == BLE_HS_ENOMEM_EVT;
}

/** Pause before the retry of a whole start that failed for lack of memory (one FreeRTOS tick at 100 Hz: 0 - 10 ms). */
#define TRANSIENT_RETRY_DELAY_MS 10u
/**
 * Pauses before the retries of set_data after HCI 0x07 (task 243 bench: the shortage lasts about 3 ms, rarely
 * longer than 20 ms). Pauses below 5 ms busy-wait (1 + 2 + 4 = 7 ms). The 8 ms and the 16 ms rung sleep, and with
 * CONFIG_FREERTOS_HZ = 100 (tick 10 ms) both are ONE tick, which ends at the next tick edge (0 - 10 ms): the whole ladder
 * takes about 27 ms at most (7 ms busy + 2 ticks), not 31 ms.
 */
static const uint32_t SET_DATA_RETRY_US[] = {1000u, 2000u, 4000u, 8000u, 16000u};
#define SET_DATA_RETRIES ((unsigned)(sizeof(SET_DATA_RETRY_US) / sizeof(SET_DATA_RETRY_US[0])))
#define SLEEP_THRESHOLD_US 5000u

/** Wait @p us microseconds: spin for short pauses, give the CPU away (at least one tick) for long ones. */
static void pause_us(uint32_t us)
{
    if (us < SLEEP_THRESHOLD_US) {
        esp_rom_delay_us(us);
        return;
    }
    const uint32_t ticks = pdMS_TO_TICKS(us / 1000u);
    vTaskDelay(ticks > 0 ? ticks : 1);
}

/** The controller counts as degraded when this many of the last 64 set_data calls hit HCI 0x07 (normal: 0 - 2). */
#define DEGRADED_FAILS 16

/**
 * True while our own controller reset may still finish: the host is not synced, we asked for the reset and
 * CTRL_SYNC_LIMIT_US have not passed. In this window a refused start / update is no error ("resetting"); outside it
 * a missing sync is a real fault ("not synced", counted by the shaper, escalated by the circuit breaker).
 */
static bool reset_window_open(void)
{
    bool open;
    portENTER_CRITICAL(&s_mux);
    open = !s_synced && s_resetting && (esp_timer_get_time() - s_reset_start_us) < CTRL_SYNC_LIMIT_US;
    portEXIT_CRITICAL(&s_mux);
    return open;
}

/**
 * Test seam for the interleaving tests (task 243): called where the host task may preempt the core task between
 * "the sync was missing" (the caller's check) and the decision about the rc. A no-op in the firmware.
 */
#ifdef BC2_HOST_TEST
void (*bc2_ble_host_test_race_hook)(void);
#define RACE_POINT() do { if (bc2_ble_host_test_race_hook) bc2_ble_host_test_race_hook(); } while (0)
#else
#define RACE_POINT() do { } while (0)
#endif

/**
 * The rc a refused (not synced) start / update reports: RESETTING inside the reset window, NOT_READY otherwise.
 * The caller saw s_synced == false a moment ago, but on_sync() (host task, other core or higher priority) may have run
 * since then. The state is therefore read once, under one lock: a sync that arrived in between means our reset just
 * finished, so the answer is RESETTING (not an error, the caller retries) and never NOT_READY. A sync that is really
 * missing (no reset of ours, or CTRL_SYNC_LIMIT_US over) still answers NOT_READY.
 */
static uint16_t not_synced_rc(void)
{
    RACE_POINT();
    bool our_reset;
    portENTER_CRITICAL(&s_mux);
    our_reset = s_synced ? s_reset_seen
                         : (s_resetting && (esp_timer_get_time() - s_reset_start_us) < CTRL_SYNC_LIMIT_US);
    portEXIT_CRITICAL(&s_mux);
    return our_reset ? RC_RESETTING : RC_NOT_READY;
}

/**
 * Reset the controller through the host (HCI Reset): every instance is gone afterwards, the lanes that were on air are
 * reported as failed with BC2_FAILURE_CTRL_RESET (the shaper restarts them after the sync), and op_stop() accepts the
 * vanished instances. The reset runs asynchronously in the host task: until on_sync() the adapter answers RC_RESETTING.
 *
 * Rate guard: an automatic reset (@p forced false) is refused when the previous one started less than
 * CTRL_RESET_MIN_GAP_US ago, or while a reset is still running. A refused reset changes nothing: the failing NimBLE calls
 * keep failing, they count as ordinary errors, and after 8 failed starts of a lane the circuit breaker resets the chip
 * (at most 3 times in a row, then it is suspended and the stick stays up and reports it in GET_DIAG). So a shortage that
 * a controller reset does not cure can neither loop forever nor hide. @p forced is the bench hook: no distance check.
 *
 * @return true if a reset was started
 */
static bool recover_controller(bool forced)
{
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_mux);
    if (!s_synced || (!forced && s_reset_seen && (now - s_last_reset_us) < CTRL_RESET_MIN_GAP_US)) {
        portEXIT_CRITICAL(&s_mux);
        return false;
    }
    s_diag.ctrl_resets++;
    s_sd_hist = 0;
    s_synced = false;                                        /* ops answer RESETTING until the host synced again */
    s_resetting = true;
    s_reset_start_us = now;
    s_last_reset_us = now;
    s_reset_seen = true;
    for (uint8_t id = 0; id < MAX_SETS; id++) {
        const bool was_active = s_inst[id].active;
        s_inst[id].cfg_valid = false;
        s_inst[id].lost = true;
        s_inst[id].slot = false;
        s_inst[id].needs_restart = false;
        s_inst[id].active = false;
        s_done &= ~(1u << id);
        if (was_active) {
            s_fail[id].pending = true;
            s_fail[id].reason = BC2_FAILURE_CTRL_RESET;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    ble_hs_sched_reset(BLE_HS_ECONTROLLER);
    return true;
}

/** Record whether a set_data call hit a memory shortage; true if the controller now counts as degraded. */
static bool note_set_data_outcome(bool shortage)
{
    portENTER_CRITICAL(&s_mux);
    s_sd_hist = (s_sd_hist << 1) | (shortage ? 1u : 0u);
    const bool degraded = __builtin_popcountll(s_sd_hist) >= DEGRADED_FAILS;
    portEXIT_CRITICAL(&s_mux);
    return degraded;
}

/**
 * ble_gap_ext_adv_set_data() with up to @p retries retries after a momentary memory shortage of the controller.
 * The bench (task 243) showed HCI 0x07 on 4 % of the set_data calls while an instance was just configured, had just
 * ended its slot or was updated during an advertising event: the controller needs a moment to release the data buffer
 * of the previous event. Every retry builds a new mbuf (the call consumes it).
 */
static int set_data_retry(bc2_diag_op_t op, uint8_t id, const uint8_t *ad, size_t ad_len, unsigned retries)
{
    int rc = note_rc(op, id, ble_gap_ext_adv_set_data(id, make_mbuf(ad, ad_len)));
    const bool shortage = rc != 0 && is_transient_memory_error(rc16(rc));
    if (note_set_data_outcome(shortage) && recover_controller(false)) {
        return rc != 0 ? rc : BLE_HS_ECONTROLLER;           /* the instance is gone with the reset: report the start as failed */
    }
    if (!shortage || retries == 0) {
        return rc;
    }
    portENTER_CRITICAL(&s_mux);
    s_diag.transient++;
    portEXIT_CRITICAL(&s_mux);
    for (unsigned i = 0; i < retries && i < SET_DATA_RETRIES && rc != 0 && is_transient_memory_error(rc16(rc)); i++) {
        pause_us(SET_DATA_RETRY_US[i]);
        rc = note_rc(op, id, ble_gap_ext_adv_set_data(id, make_mbuf(ad, ad_len)));
    }
    if (rc != 0 && is_transient_memory_error(rc16(rc))) {
        recover_controller(false);                          /* a shortage that outlasts the ladder is no hiccup any more */
    }
    return rc;
}

/* ------------------------------------------------------------------------- */
/* bc2_ble_ops_t implementation                                               */
/* ------------------------------------------------------------------------- */

static bool op_ready(void *ctx) { (void)ctx; return s_synced; }

static uint8_t op_max_sets(void *ctx) { (void)ctx; return MAX_SETS; }

static void op_device_id(void *ctx, uint8_t out[6]) { (void)ctx; memcpy(out, s_mac, 6); }

/** Build the NimBLE parameters of a set from the protocol parameters. */
static struct ble_gap_ext_adv_params make_params(const bc2_set_params_t *p)
{
    const unsigned pdu = (p->flags & BC2_FLAG_PDU_MASK) >> BC2_FLAG_PDU_SHIFT;
    struct ble_gap_ext_adv_params params;
    memset(&params, 0, sizeof(params));
    params.legacy_pdu = 1;                                   /* 31 byte legacy PDU, no AUX channels */
    params.connectable = (pdu == BC2_PDU_ADV_IND);
    params.scannable = (pdu == BC2_PDU_ADV_IND || pdu == BC2_PDU_ADV_SCAN_IND);
    params.itvl_min = p->interval;                           /* 0.625 ms units */
    /* spread 0 (default) = min == max: no jitter band; the tuning key INTERVAL_SPREAD widens it */
    const uint32_t itvl_max = (uint32_t)p->interval + p->interval_spread;
    params.itvl_max = itvl_max > BC2_MAX_INTERVAL ? BC2_MAX_INTERVAL : (uint16_t)itvl_max;
    params.channel_map = p->chan_map == 0 ? 0x07 : p->chan_map;   /* default: channels 37, 38 and 39 */
    params.own_addr_type = BLE_OWN_ADDR_RANDOM;
    params.primary_phy = BLE_HCI_LE_PHY_1M;
    params.secondary_phy = BLE_HCI_LE_PHY_1M;                /* unused for legacy, must still be valid */
    params.tx_power = p->tx_power;                           /* 127 = no preference = controller maximum */
    return params;
}

/** Remove an instance after a failed start (best effort). */
static void abort_start(uint8_t id)
{
    portENTER_CRITICAL(&s_mux);
    s_inst[id].active = false;
    s_inst[id].slot = false;
    s_inst[id].cfg_valid = false;
    portEXIT_CRITICAL(&s_mux);
    if (!s_synced) {
        return;                                      /* a controller reset removed the instance (and every call would fail) */
    }
    ble_gap_ext_adv_stop(id);                        /* a failed start may have left the instance running */
    note_rc(BC2_DIAG_OP_REMOVE, id, ble_gap_ext_adv_remove(id));
}

/** True if the instance is already configured exactly as @p p asks (the reuse decision of a slot). */
static bool same_config(const inst_t *inst, const bc2_set_params_t *p)
{
    return inst->cfg_valid && inst->cfg.flags == p->flags && inst->cfg.tx_power == p->tx_power &&
           inst->cfg.chan_map == p->chan_map && inst->cfg.interval == p->interval &&
           inst->cfg.spread == p->interval_spread;
}

/** Configure the instance from scratch: parameters, address, data and the empty scan response if needed. */
static int configure_instance(uint8_t id, const bc2_set_params_t *p, const uint8_t *ad, size_t ad_len, int8_t *applied_tx)
{
    struct ble_gap_ext_adv_params params = make_params(p);
    ble_addr_t addr;
    make_address(id, &addr);
    int rc = note_rc(BC2_DIAG_OP_CONFIGURE, id, ble_gap_ext_adv_configure(id, &params, applied_tx, gap_event, (void *)(uintptr_t)id));
    if (rc == 0) {
        rc = note_rc(BC2_DIAG_OP_SET_ADDR, id, ble_gap_ext_adv_set_addr(id, &addr));
    }
    if (rc == 0) {
        rc = set_data_retry(BC2_DIAG_OP_SET_DATA, id, ad, ad_len, SET_DATA_RETRIES);
    }
    if (rc == 0 && params.scannable) {
        rc = set_empty_scan_response(id);
    }
    return rc;
}

/**
 * Answer of start / update while the host is not synced: RESETTING inside our own reset window (not an error, nothing
 * recorded), NOT_READY otherwise (a real fault: recorded as the last failure so GET_DIAG shows it).
 */
static bc2_status_t refuse_not_synced(uint8_t id, uint16_t *rc_out)
{
    *rc_out = not_synced_rc();
    if (*rc_out == RC_NOT_READY) {
        note_rc(BC2_DIAG_OP_START, id, RC_NOT_READY);
    }
    return BC2_ERR_BLE_ERROR;
}

/** One start attempt: configure (or reuse), set the data, start. On failure the instance is removed again. */
static bc2_status_t start_once(uint8_t id, const bc2_set_params_t *p, int8_t *applied_tx, uint16_t *rc_out)
{
    if (!s_synced) {
        return refuse_not_synced(id, rc_out);
    }
    uint8_t ad[BC2_LEGACY_ADV_MAX];
    const size_t ad_len = bc2_build_adv_data(p->flags, p->mfr_id, p->data, p->data_len, ad);
    if (ad_len == 0) {
        return BC2_ERR_PAYLOAD_TOO_LARGE;
    }

    bool reuse;
    portENTER_CRITICAL(&s_mux);
    reuse = p->reuse && same_config(&s_inst[id], p);
    s_done &= ~(1u << id);                           /* a completion of an earlier slot must not count for this one */
    s_inst[id].lost = false;                         /* this start creates the instance again */
    portEXIT_CRITICAL(&s_mux);

    int rc;
    if (reuse) {
        /* Identical configuration of an idle instance: only the data changes (about 2 HCI commands, not 6). */
        rc = set_data_retry(BC2_DIAG_OP_SET_DATA, id, ad, ad_len, SET_DATA_RETRIES);
    } else {
        bool had_config;
        portENTER_CRITICAL(&s_mux);
        had_config = s_inst[id].cfg_valid;
        s_inst[id].cfg_valid = false;
        portEXIT_CRITICAL(&s_mux);
        if (had_config) {
            note_rc(BC2_DIAG_OP_REMOVE, id, ble_gap_ext_adv_remove(id));   /* free the old configuration (best effort) */
        }
        rc = configure_instance(id, p, ad, ad_len, applied_tx);
        if (rc == BLE_HS_EBUSY) {
            /* The host believes the instance still advertises although the shaper has no slot on it (a ghost):
             * silence it, drop the old configuration and configure once more. */
            ble_gap_ext_adv_stop(id);
            note_rc(BC2_DIAG_OP_REMOVE, id, ble_gap_ext_adv_remove(id));
            rc = configure_instance(id, p, ad, ad_len, applied_tx);
            if (rc == 0) {
                portENTER_CRITICAL(&s_mux);
                s_diag.heals++;
                portEXIT_CRITICAL(&s_mux);
            }
        }
        if (rc == 0) {
            portENTER_CRITICAL(&s_mux);
            s_inst[id].cfg_valid = true;
            s_inst[id].cfg.flags = p->flags;
            s_inst[id].cfg.tx_power = p->tx_power;
            s_inst[id].cfg.chan_map = p->chan_map;
            s_inst[id].cfg.interval = p->interval;
            s_inst[id].cfg.spread = p->interval_spread;
            portEXIT_CRITICAL(&s_mux);
        }
    }
    if (rc == 0) {
        portENTER_CRITICAL(&s_mux);                  /* active before start: ADV_COMPLETE may come at once */
        s_inst[id].active = true;
        s_inst[id].needs_restart = false;
        s_inst[id].flags = p->flags;
        s_inst[id].max_events = p->max_events;
        s_inst[id].slot = p->max_events > 0;
        s_fail[id].pending = false;
        portEXIT_CRITICAL(&s_mux);
        rc = note_rc(BC2_DIAG_OP_START, id, ble_gap_ext_adv_start(id, 0, p->max_events));   /* duration 0; max_events 0 = until stopped */
    }
    if (rc != 0) {
        abort_start(id);
        *rc_out = rc16(rc);
        return rc == BLE_HS_ENOMEM ? BC2_ERR_NO_RESOURCES : BC2_ERR_BLE_ERROR;
    }
    return BC2_OK;
}

static bc2_status_t op_start(void *ctx, uint8_t id, const bc2_set_params_t *p, int8_t *applied_tx,
                             uint16_t *rc_out)
{
    (void)ctx;
    bc2_status_t st = start_once(id, p, applied_tx, rc_out);
    if (st != BC2_OK && is_transient_memory_error(*rc_out)) {
        if (!s_synced) {
            /* The failed call reset the controller (see recover_controller). The host is not synced yet, so a retry
             * now could only fail again: answer "resetting" at once instead of waiting here. The core task holds the
             * mutex that also guards USB requests, stop handling and the keep-alive, so it must not sleep. The caller
             * keeps the set and starts it again when the sync is back (the adapter wakes the core task). */
            return refuse_not_synced(id, rc_out);
        }
        /* start_once() removed the instance. Give the controller a moment to release memory, then configure
         * from scratch (never the reuse path: the instance is gone). Only a repeated failure is an error. */
        portENTER_CRITICAL(&s_mux);
        s_diag.transient++;
        portEXIT_CRITICAL(&s_mux);
        vTaskDelay(pdMS_TO_TICKS(TRANSIENT_RETRY_DELAY_MS));
        bc2_set_params_t again = *p;
        again.reuse = false;
        st = start_once(id, &again, applied_tx, rc_out);
    }
    return st;
}

static bc2_status_t op_update(void *ctx, uint8_t id, uint16_t mfr_id, const uint8_t *data, uint8_t len,
                              uint16_t *rc_out)
{
    (void)ctx;
    uint8_t flags;
    uint8_t max_events;
    portENTER_CRITICAL(&s_mux);
    flags = s_inst[id].flags;
    max_events = s_inst[id].max_events;
    portEXIT_CRITICAL(&s_mux);

    uint8_t ad[BC2_LEGACY_ADV_MAX];
    const size_t ad_len = bc2_build_adv_data(flags, mfr_id, data, len, ad);
    if (ad_len == 0) {
        return BC2_ERR_PAYLOAD_TOO_LARGE;
    }
    if (!s_synced) {
        return refuse_not_synced(id, rc_out);        /* the instance is gone (controller reset): the caller keeps the data */
    }
    /* Fast path: change the data of the running instance (legal for legacy PDUs). */
    /* A slot lane ignores a failed update (the shaper sends the new data with the next slot): no waiting there. */
    portENTER_CRITICAL(&s_mux);
    const uint32_t resets_before = s_diag.ctrl_resets;
    portEXIT_CRITICAL(&s_mux);
    int rc = set_data_retry(BC2_DIAG_OP_UPDATE_SET_DATA, id, ad, ad_len, max_events > 0 ? 0u : SET_DATA_RETRIES);
    portENTER_CRITICAL(&s_mux);
    const bool reset_now = s_diag.ctrl_resets != resets_before;
    portEXIT_CRITICAL(&s_mux);
    if (reset_now && rc != 0) {
        /* This very call reset the controller: the instance is gone and the lane is already reported as failed with
         * BC2_FAILURE_CTRL_RESET. No fallback (it would only fail and overwrite that report with a plain error): the
         * caller keeps the new data and restarts the set once the sync is back. */
        *rc_out = RC_RESETTING;
        return BC2_ERR_BLE_ERROR;
    }
    bool fallback_used = false;
    if (rc != 0 && max_events > 0) {
        /* A slot lane: never restart it here. The slot may be over already (its completion still queued), a restart
         * would start an unaccounted run. The shaper keeps the new data and the next slot sends it. */
        *rc_out = rc16(rc);
        return BC2_ERR_BLE_ERROR;
    }
    if (rc != 0) {
        fallback_used = true;
        /* Fallback: some controllers refuse changes while enabled -> stop, set data, start. Note: the "No fallback"
         * check above covers only the FIRST set_data_retry. If this fallback's own set_data_retry resets the
         * controller, report_failure() below overwrites the pending BC2_FAILURE_CTRL_RESET with a plain BLE_ERROR:
         * the direct set is then dropped with EVT_SET_STOPPED and the update is NACKed (the safe direction: the host
         * is told and nothing stays on air), instead of the set being restarted silently. */
        s_fallback_updates++;
        rc = note_rc(BC2_DIAG_OP_STOP, id, ble_gap_ext_adv_stop(id));
        if (rc == 0 || rc == BLE_HS_EALREADY) {
            rc = set_data_retry(BC2_DIAG_OP_UPDATE_FALLBACK, id, ad, ad_len, SET_DATA_RETRIES);
        }
        if (rc == 0) {
            rc = note_rc(BC2_DIAG_OP_UPDATE_FALLBACK, id, ble_gap_ext_adv_start(id, 0, 0));
        }
    }
    if (rc != 0) {
        *rc_out = rc16(rc);
        if (fallback_used) {
            /* The fallback may have stopped the instance already: the set is silent, so make the
             * core drop the slot (EVT_SET_STOPPED) to keep PONG/active_mask truthful. */
            report_failure(id, BC2_STOP_BLE_ERROR);
        }
        return BC2_ERR_BLE_ERROR;
    }
    return BC2_OK;
}

static bool op_stop(void *ctx, uint8_t id)
{
    (void)ctx;
    bool post_marker = false;
    portENTER_CRITICAL(&s_mux);
    const bool limited_run = s_inst[id].max_events > 0;   /* only limited runs end with an ADV_COMPLETE */
    s_inst[id].active = false;                       /* first: no restart from the host task any more */
    s_inst[id].needs_restart = false;
    s_inst[id].slot = false;                         /* an ADV_COMPLETE of the stop is not a finished slot */
    s_inst[id].cfg_valid = false;                    /* the instance is removed below */
    s_done &= ~(1u << id);
    if (limited_run) {
        s_inst[id].guard = true;                     /* from now on completions of this lane are stale ... */
        s_inst[id].stop_seq++;
        if (!s_inst[id].marker_queued) {
            s_inst[id].marker_queued = true;
            s_inst[id].marker_seq = s_inst[id].stop_seq;
            post_marker = true;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    bool lost;
    portENTER_CRITICAL(&s_mux);
    lost = s_inst[id].lost;                          /* a controller reset removed the instance */
    s_inst[id].lost = false;
    portEXIT_CRITICAL(&s_mux);
    bool ok = true;
    const bool in_window = reset_window_open();
    if (lost || in_window) {
        /* A controller reset ended all advertising (or is ending it right now): there is nothing to stop and every
         * NimBLE call would fail. Trust that only inside the reset window or after the sync; if the HCI reset never
         * finished nobody knows what the controller does, so report "may still advertise" (the shaper then resets the chip).
         * Known limit: a stop inside the window is ACKed as silent at once, without proof. If the HCI reset hangs, the
         * radio may stay on for up to CTRL_SYNC_LIMIT_US (1 s) although the host was told "stopped"; only after that
         * limit does this return false. Accepted: the instance is gone or about to be, and the hang is not seen in practice. */
        ok = s_synced || in_window;
    } else {
        int rc = note_rc(BC2_DIAG_OP_STOP, id, ble_gap_ext_adv_stop(id));
        ok = rc == 0 || rc == BLE_HS_EALREADY;
        if (ok) {
            rc = note_rc(BC2_DIAG_OP_REMOVE, id, ble_gap_ext_adv_remove(id));   /* free the instance for new parameters */
            ok = rc == 0 || rc == BLE_HS_EALREADY || rc == BLE_HS_ENOENT;
        }
    }
    if (post_marker) {
        /* ... until the marker: posted only AFTER stop / remove, so a termination that the controller generated
         * while those calls were in flight is queued before it and classified stale as well. */
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_guard_ev[id]);
    }
    return ok;                                       /* false: may still be advertising, core retries / resets */
}

static bool op_take_failure(void *ctx, uint8_t *id, uint8_t *reason)
{
    (void)ctx;
    bool found = false;
    portENTER_CRITICAL(&s_mux);
    for (uint8_t i = 0; i < MAX_SETS && !found; i++) {
        if (s_fail[i].pending) {
            s_fail[i].pending = false;
            *id = i;
            *reason = s_fail[i].reason;
            found = true;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    return found;
}

/** Fill the adapter part of GET_DIAG: the three most frequent failures, counters, pool low-water mark, links. */
static void op_get_diag(void *ctx, bc2_diag_t *out)
{
    (void)ctx;
    portENTER_CRITICAL(&s_mux);
    out->last_op = s_diag.last_op;
    out->last_lane = s_diag.last_lane;
    out->last_rc = s_diag.last_rc;
    bool used[DIAG_TABLE] = {false};
    for (unsigned k = 0; k < 3; k++) {                       /* selection of the top three by count */
        int best = -1;
        for (unsigned i = 0; i < DIAG_TABLE; i++) {
            if (!used[i] && s_diag.rc_hist[i].count > 0 &&
                (best < 0 || s_diag.rc_hist[i].count > s_diag.rc_hist[best].count)) {
                best = (int)i;
            }
        }
        if (best >= 0) {
            used[best] = true;
            out->top[k].op = s_diag.rc_hist[best].op;
            out->top[k].rc = s_diag.rc_hist[best].rc;
            out->top[k].count = s_diag.rc_hist[best].count > 0xFFFFu ? 0xFFFFu : (uint16_t)s_diag.rc_hist[best].count;
        }
    }
    out->stale_events = s_diag.stale_events > 0xFFFFu ? 0xFFFFu : (uint16_t)s_diag.stale_events;
    out->ctrl_resets = s_diag.ctrl_resets > 0xFFFFu ? 0xFFFFu : (uint16_t)s_diag.ctrl_resets;
    out->transient = s_diag.transient > 0xFFFFu ? 0xFFFFu : (uint16_t)s_diag.transient;
    out->heals = s_diag.heals > 0xFFFFu ? 0xFFFFu : (uint16_t)s_diag.heals;
    out->mbuf_free_min = s_diag.mbuf_free_min < 0 ? 255u : (s_diag.mbuf_free_min > 254 ? 254u : (uint8_t)s_diag.mbuf_free_min);
    out->mbuf_alloc_fail = s_diag.mbuf_alloc_fail > 0xFFFFu ? 0xFFFFu : (uint16_t)s_diag.mbuf_alloc_fail;
    out->connections = s_connections > 255 ? 255u : (uint8_t)s_connections;
    portEXIT_CRITICAL(&s_mux);
}

/** Bench hook (tuning key BENCH_CTRL_RESET): reset the controller now, whatever the rate guard says. */
static bool op_bench_ctrl_reset(void *ctx)
{
    (void)ctx;
    return recover_controller(true);
}

static bool op_take_done(void *ctx, uint8_t *lane)
{
    (void)ctx;
    bool found = false;
    portENTER_CRITICAL(&s_mux);
    for (uint8_t i = 0; i < MAX_SETS && !found; i++) {
        if ((s_done & (1u << i)) != 0) {
            s_done &= ~(1u << i);
            *lane = i;
            found = true;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    return found;
}

/* ------------------------------------------------------------------------- */
/* Initialisation                                                             */
/* ------------------------------------------------------------------------- */

/** Called by NimBLE when the host and controller are in sync. */
static void on_sync(void)
{
    bool was_resetting;
    portENTER_CRITICAL(&s_mux);
    was_resetting = s_resetting;
    s_resetting = false;
    s_synced = true;
    portEXIT_CRITICAL(&s_mux);
    if (was_resetting) {
        wake_core();                                 /* the shaper starts the sets that waited for the sync right now */
    }
}

/** FreeRTOS task running the NimBLE host event loop. */
static void host_task(void *param)
{
    (void)param;
    nimble_port_run();                               /* returns only when nimble_port_stop() is called */
    nimble_port_freertos_deinit();
}

esp_err_t bc2_ble_init(void)
{
    esp_read_mac(s_mac, ESP_MAC_BT);
    const esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        return err;
    }
    ble_hs_cfg.sync_cb = on_sync;
    for (uintptr_t id = 0; id < MAX_SETS; id++) {
        ble_npl_event_init(&s_guard_ev[id], guard_marker, (void *)id);
    }
    nimble_port_freertos_init(host_task);
    return ESP_OK;
}

void bc2_ble_set_wake(void (*cb)(void))
{
    s_wake = cb;
}

#ifdef BC2_HOST_TEST
/** Host tests only: forget all adapter state, as a chip reset would (the adapter is plain statics). */
void bc2_ble_host_test_reset(void)
{
    memset(s_inst, 0, sizeof(s_inst));
    memset(s_fail, 0, sizeof(s_fail));
    memset(s_guard_ev, 0, sizeof(s_guard_ev));
    s_done = 0;
    s_connections = 0;
    s_fallback_updates = 0;
    s_sd_hist = 0;
    memset(&s_diag, 0, sizeof(s_diag));
    s_diag.mbuf_free_min = -1;
    s_synced = false;
    s_resetting = false;
    s_reset_start_us = 0;
    s_last_reset_us = 0;
    s_reset_seen = false;
}
#endif

const bc2_ble_ops_t *bc2_ble_ops(void)
{
    static const bc2_ble_ops_t ops = {
        .ctx = NULL,
        .ready = op_ready,
        .max_sets = op_max_sets,
        .device_id = op_device_id,
        .start = op_start,
        .update = op_update,
        .stop = op_stop,
        .take_failure = op_take_failure,
        .take_done = op_take_done,
        .get_diag = op_get_diag,
        .bench_ctrl_reset = op_bench_ctrl_reset,
    };
    return &ops;
}
