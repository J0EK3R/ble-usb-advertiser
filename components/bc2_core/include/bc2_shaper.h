/**
 * @file bc2_shaper.h
 * @brief Advertising shaper ("virtual sets", protocol 1.3): time-shares up to 16 host set_ids over the few
 *        physical advertising instances ("lanes") of the BLE adapter.
 *
 * Terms: a LANE is one physical advertising instance of the adapter (0..lanes-1, 5 on the device).
 * A VIRTUAL SET is a host set_id (0..15). In DIRECT mode every running virtual set owns one lane and
 * advertises continuously (exactly the behaviour of protocol 1.0 - 1.2). In SHAPED mode lanes are leased to
 * virtual sets for short SLOTs of a few advertising events; the adapter reports every completed slot, so a
 * value is only counted as sent when the controller really transmitted it.
 *
 * Pure C11, not thread safe: called by bc2_core under the core mutex, never blocks.
 * Behaviour and constants are specified in docs/protocol.md sections 23-26.
 */
#ifndef BC2_SHAPER_H
#define BC2_SHAPER_H

#include <stdbool.h>
#include <stdint.h>

#include "bc2_ble_ops.h"
#include "bc2_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Number of virtual sets (host set_ids). PONG active_mask is 16 bit, so this is the protocol maximum. */
#define BC2_SHAPER_MAX_VSETS 16u
/** Compile-time bound of the lane arrays (the adapter reports the real count, at most this). */
#define BC2_SHAPER_MAX_LANES 8u
/** A pending stop that did not collect MIN_SENDS confirmed events within this time is dropped anyway. */
#define BC2_SHAPER_STOP_FLUSH_MAX_MS 1000u
/** Shaped mode is left only after the "few enough sets" condition held this long (hysteresis 5/6 sets). */
#define BC2_SHAPER_LEAVE_HOLD_MS 500u
/** Advertising interval of a slot in 0.625 ms units (20 ms), whatever the host asked for. */
#define BC2_SHAPER_SLOT_INTERVAL 32u
/** Worst case duration of one advertising event: interval 20 ms plus up to 10 ms random advDelay. */
#define BC2_SHAPER_EVENT_MAX_MS 30u
/** Extra time on top of the events before a slot without completion is stopped by the shaper itself. */
#define BC2_SHAPER_SLOT_MARGIN_MS 25u
/** Consecutive failed slot starts after which a virtual set is dropped (EVT_SET_STOPPED). */
#define BC2_SHAPER_FAIL_LIMIT 3u
/** After a failed start the scheduler leaves that lane alone for this long (bounds the error rate to 10/s per lane). */
#define BC2_SHAPER_LANE_RETRY_MS 100u
/** Consecutive failed scheduler starts on one lane after which the chip is reset (circuit breaker, whatever the cause). */
#define BC2_SHAPER_LANE_FAIL_LIMIT 8u
/**
 * Consecutive failed scheduler starts on ALL lanes together (no start worked in between) after which the chip is reset.
 * Covers a fault that hits every lane at once (a controller that stays degraded when the adapter's soft reset is refused
 * by its rate guard): the per-lane counter could not reach its limit there, because the sets are dropped after
 * BC2_SHAPER_FAIL_LIMIT failures first.
 * Scope: this needs enough failing starts in a row. With at most 5 sets in direct mode a host that never syncs again
 * produces at most 5 failures (every set is dropped after its first failed start and later SET_STARTs fail without being
 * counted), so neither this limit (12) nor the per-lane limit (8) is reached there. The stick then stays up, unsynced,
 * and answers every start with BLE_ERROR/0xFFFF; only the stop of a still bound lane requests a chip reset. Not covered.
 */
#define BC2_SHAPER_GLOBAL_FAIL_LIMIT 12u

/** State of one physical lane. */
typedef enum {
    BC2_LANE_IDLE,     /**< not advertising (the adapter instance may still exist: see @c configured) */
    BC2_LANE_DIRECT,   /**< advertises one virtual set until stopped */
    BC2_LANE_SLOT      /**< advertises one virtual set for a limited number of events */
} bc2_lane_state_t;

/** One physical advertising instance. */
typedef struct {
    bc2_lane_state_t state;
    int8_t set;                    /**< virtual set on this lane, -1 = none */
    bool configured;               /**< the adapter instance exists (stop() has to remove it) */
    uint8_t profile_key[4];        /**< flags, tx_power, chan_map, spread (low byte) of the last configuration */
    uint16_t cfg_interval;         /**< interval of the last configuration (part of the reuse test) */
    uint32_t slot_deadline_ms;     /**< SLOT: stop the lane if no completion arrived until then */
    uint8_t events;                /**< SLOT: advertising events of the slot (credit when it is confirmed) */
    bool slot_counts;              /**< false once the data changed during the slot (no credit for it) */
    uint8_t fail_streak;           /**< consecutive failed scheduler starts on this lane (circuit breaker) */
    uint32_t retry_at_ms;          /**< the scheduler does not start anything here before this time (after a failure) */
    bool retry_wait;               /**< @c retry_at_ms is valid */
} bc2_lane_t;

/** One virtual set: the shaper-owned copy of what the host started. */
typedef struct {
    bool active;                   /**< has data to send: running, or stopped by the host but still flushing */
    bool stopping;                 /**< the host stopped it, the last data is still being flushed (shaped mode) */
    uint8_t flags;
    uint16_t interval;             /**< host interval (direct mode only, slots always use 20 ms) */
    int8_t tx_power;
    uint16_t mfr_id;
    uint8_t data_len;
    uint8_t data[BC2_MAX_DATA_NO_FLAGS];
    int8_t lane;                   /**< lane the set is on right now, -1 = waiting */
    uint8_t credit;                /**< confirmed events with the current data (saturating at 255) */
    uint8_t fail_streak;           /**< consecutive failed slot starts / lane failures */
    uint32_t last_served_ms;       /**< end of the last slot (or the start time) */
    uint32_t stop_since_ms;        /**< when the host stopped it */
} bc2_vset_t;

/** Shaper state. Treat as opaque; bc2_shaper_init() prepares it. */
typedef struct {
    const bc2_ble_ops_t *ble;      /**< adapter operations (owned by the core, outlives the shaper) */
    bc2_stats_t *stats;            /**< counters of the core: the shaper adds its own and ble_errors */
    bc2_lane_t lane[BC2_SHAPER_MAX_LANES];
    bc2_vset_t vs[BC2_SHAPER_MAX_VSETS];
    bool shaped;                   /**< shaped mode active */
    bool leave_timer;              /**< the leave condition holds since @c leave_since_ms */
    uint32_t leave_since_ms;
    int8_t last_applied_tx;        /**< tx power the adapter applied at the last real start */
    bool tx_known;
    uint8_t rr_next;               /**< round-robin pointer: id after the set that was picked last */
    uint16_t dropped_mask;         /**< virtual sets dropped after repeated failures, not yet reported */
    uint8_t resets;                /**< chip resets requested (a stop failed twice), consumed by the core */
    uint8_t lane_fail[BC2_SHAPER_MAX_LANES];   /**< diagnostics: failed starts per lane (saturating at 255) */
    uint8_t breaker_resets;        /**< circuit breaker reset requests, consumed by the core (which may suspend them) */
    uint16_t lane_resets;          /**< diagnostics: chip resets requested by the lane circuit breaker */
    uint8_t fail_run;              /**< failed scheduler starts since the last start that worked, on any lane */
} bc2_shaper_t;

/** Prepare the shaper; @p ble and @p stats must outlive it. */
void bc2_shaper_init(bc2_shaper_t *s, const bc2_ble_ops_t *ble, bc2_stats_t *stats);

/** Forget every set and lane without touching the adapter (used by HELLO after bc2_shaper_stop_all()). */
void bc2_shaper_reset(bc2_shaper_t *s);

/**
 * Start virtual set @p id (the host view says it is not running). Direct mode calls the adapter at once and
 * returns its status; shaped mode only stores the set and returns BC2_OK (errors surface later as
 * EVT_SET_STOPPED). Returns BC2_ERR_NO_RESOURCES if no lane is free and shaping is switched off.
 * While the adapter resets the BLE controller (start answers rc BC2_RC_RESETTING) a direct start is accepted too: the set is
 * kept without a lane and started by bc2_shaper_service() when the sync is back.
 * @param p        parameters incl. current tuning (chan_map, interval_spread); max_events / reuse are ignored
 * @param applied_tx tx power for the ACK: applied by the adapter (direct), last learnt or requested (shaped)
 * @param rc       adapter return code on BC2_ERR_BLE_ERROR
 */
bc2_status_t bc2_shaper_start(bc2_shaper_t *s, uint8_t id, const bc2_set_params_t *p, const bc2_tuning_t *t,
                              int8_t *applied_tx, uint16_t *rc, uint32_t now_ms);

/** Replace the data of a running virtual set (direct: in place or restart per tuning, shaped: stored). */
bc2_status_t bc2_shaper_update(bc2_shaper_t *s, uint8_t id, uint16_t mfr_id, const uint8_t *data, uint8_t len,
                               const bc2_tuning_t *t, uint16_t *rc, uint32_t now_ms);

/** Stop a virtual set: direct = at once, shaped = deferred until its last data was confirmed (see docs). */
void bc2_shaper_stop(bc2_shaper_t *s, uint8_t id, const bc2_tuning_t *t, uint32_t now_ms);

/** Silence every lane at once, drop all sets including pending stops, return to direct mode. */
void bc2_shaper_stop_all(bc2_shaper_t *s);

/**
 * The adapter reported an asynchronous failure on @p lane. Reason BC2_FAILURE_CTRL_RESET (the adapter reset the BLE
 * controller) is no failure of the set: a direct set keeps its entry and is restarted by bc2_shaper_service(), a slot set
 * waits for its next slot, nothing is reported (-1).
 * @return the virtual set that is gone and has to be reported as EVT_SET_STOPPED, or -1
 */
int bc2_shaper_on_failure(bc2_shaper_t *s, uint8_t lane, uint8_t reason);

/** Fetch one virtual set that was dropped by the shaper itself (repeated slot start failures), or -1. */
int bc2_shaper_take_dropped(bc2_shaper_t *s);

/** Fetch one requested chip reset (a stop failed twice); true if one was pending. */
bool bc2_shaper_take_reset(bc2_shaper_t *s);

/** Fetch one chip reset requested by the lane circuit breaker; the core may refuse it (reset loop guard). */
bool bc2_shaper_take_breaker_reset(bc2_shaper_t *s);

/** Run the scheduler: completions, deadlines, finished stops, mode switch, lane assignment. Idempotent. */
void bc2_shaper_service(bc2_shaper_t *s, const bc2_tuning_t *t, uint32_t now_ms);

/** Add the shaper part (per-lane start failures, circuit breaker resets) to the diagnostics. */
void bc2_shaper_fill_diag(const bc2_shaper_t *s, bc2_diag_t *diag);

/** True in shaped mode. */
bool bc2_shaper_shaped(const bc2_shaper_t *s);

#ifdef __cplusplus
}
#endif

#endif /* BC2_SHAPER_H */
