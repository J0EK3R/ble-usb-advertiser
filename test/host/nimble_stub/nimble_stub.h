/**
 * @file nimble_stub.h
 * @brief Control and inspection interface of the simulated NimBLE host + controller (host tests only).
 *
 * The model reproduces the state rules of ESP-IDF 5.5.6 ble_gap.c that matter for the advertising adapter:
 *  - the HOST keeps one `op` per instance (S_ADV while it believes the instance advertises). It is cleared by
 *    stop(), by the processing of the controller's "advertising set terminated" event and by remove().
 *  - the CONTROLLER keeps its own enabled flag. A limited start (max_events > 0) disables itself and queues an
 *    ADV_COMPLETE event for the host task; that event is delivered after a configurable delay, which is what
 *    makes host and controller state disagree for a short time.
 *  - set_data / rsp_set_data free the mbuf on EVERY path (so they cannot leak it).
 *  - start() on an instance that is already enabled restarts it (no EALREADY); configure() / remove() of an
 *    instance the host believes active return EBUSY; configure() / remove() of an instance the CONTROLLER still
 *    runs (host op already cleared by a stale event) fail with HCI error 0x0C "command disallowed".
 */
#ifndef NIMBLE_STUB_H
#define NIMBLE_STUB_H

#include <stdbool.h>
#include <stdint.h>

/** NimBLE calls that can be told to fail (nstub_fail_next). */
typedef enum {
    NSTUB_FN_CONFIGURE, NSTUB_FN_SET_ADDR, NSTUB_FN_SET_DATA, NSTUB_FN_RSP_SET_DATA, NSTUB_FN_START,
    NSTUB_FN_STOP, NSTUB_FN_REMOVE, NSTUB_FN_COUNT
} nstub_fn_t;

/** Forget everything: new chip (all instances gone, queue empty, pool full, no faults), seeded jitter. */
void nstub_reset(uint32_t seed);

/** Call the host's sync callback (the stick is ready). */
void nstub_sync(void);

/** Advance the simulated time by @p ms (1 ms steps): controller timers run out, due events reach the adapter. */
void nstub_tick(uint32_t ms);

/** Every ADV_COMPLETE reaches the adapter a random number of milliseconds (min..max) after the controller sent it. */
void nstub_set_event_delay(uint32_t min_ms, uint32_t max_ms);

/** The next @p count calls of @p fn fail with @p rc (a controller error, nothing else changes). */
void nstub_fail_next(nstub_fn_t fn, int count, int rc);

/** start() on @p lane fails with @p rc until the next nstub_chip_reset() (-1 = no lane). */
void nstub_poison_lane(int lane, int rc);

/** While set, every stop() of a running instance also lets its run terminate (the event is queued) just before it disables it. */
void nstub_terminate_during_stop(bool on);

/**
 * ble_hs_sched_reset() finishes after @p ms simulated milliseconds (default 0 = the sync callback runs inside the call).
 * UINT32_MAX = never (the host does not come back). While the sync is pending every GAP call fails with
 * BLE_HS_ENOTSYNCED, like ble_gap.c does when ble_hs_is_enabled / sync is missing.
 */
void nstub_set_sync_delay(uint32_t ms);

/** True while a controller reset waits for its sync. */
bool nstub_sync_pending(void);

/** Simulated time in ms since nstub_reset() (what esp_timer_get_time() returns, in ms). */
uint32_t nstub_now_ms(void);

/** The chip resets: instances, queued events and faults are gone (what the circuit breaker is for). */
void nstub_chip_reset(void);

/** Number of controller resets the host performed (ble_hs_sched_reset) since nstub_reset(). */
int nstub_host_resets(void);

/** Number of chip resets since nstub_reset(). */
int nstub_chip_resets(void);

/** Host view: the instance is believed to advertise (op == S_ADV). */
bool nstub_host_active(uint8_t lane);
/** Controller truth: the instance transmits. */
bool nstub_ctrl_on(uint8_t lane);
/** ADV_COMPLETE events queued for the host task but not delivered yet. */
int nstub_pending_events(void);
/** Free mbufs of the shared pool (24 at start). */
int nstub_mbuf_free(void);
/** Lowest value nstub_mbuf_free() had. */
int nstub_mbuf_free_min(void);

#endif /* NIMBLE_STUB_H */
