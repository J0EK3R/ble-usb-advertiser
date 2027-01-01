/**
 * @file bc2_ble_ops.h
 * @brief Interface between the pure-C core / shaper and the BLE advertising adapter.
 *
 * Kept in its own header so that both bc2_core.h and bc2_shaper.h can use it without a cycle.
 * The adapter is bc2_ble on the device and a fake in the host tests.
 */
#ifndef BC2_BLE_OPS_H
#define BC2_BLE_OPS_H

#include <stdbool.h>
#include <stdint.h>

#include "bc2_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * rc value of a failed start / update that did NOT fail: the adapter is resetting the BLE controller (task 243b) and
 * the host is not synced yet. Nothing was changed, nothing is an error; the caller keeps the set and asks again later
 * (the adapter wakes the core task when the sync is back). After the adapter's sync limit (1 s) without a sync the adapter
 * stops using this value and answers 0xFFFF ("not synced") instead, which counts as an ordinary error.
 */
#define BC2_RC_RESETTING 0xFFFEu

/**
 * Failure reason (take_failure) of a lane that vanished because the adapter reset the BLE controller. Internal: it is
 * never sent to the host. The shaper restarts a direct set by itself and does not count the reset against a slot set.
 */
#define BC2_FAILURE_CTRL_RESET 0xFEu

/** Parameters of one advertising set as handed to the BLE adapter. */
typedef struct {
    uint8_t flags;            /**< SET_START flag byte (AD flags bit, PDU type) */
    uint16_t interval;        /**< 0.625 ms units (min = max) */
    int8_t tx_power;          /**< dBm or BC2_TX_POWER_MAX */
    uint16_t mfr_id;          /**< manufacturer id (company identifier) */
    uint8_t data_len;         /**< raw data bytes */
    const uint8_t *data;      /**< raw data bytes (manufacturer specific payload) */
    uint8_t chan_map;         /**< advertising channels (tuning, 1..7; 0 is treated as 7) */
    uint16_t interval_spread; /**< interval_max = interval + spread, 0.625 ms units (tuning) */
    uint8_t max_events;       /**< protocol 1.3 slots: stop after this many advertising events (0 = until stopped) */
    bool reuse;               /**< protocol 1.3 slots: the instance may keep an identical configuration, only data + start */
} bc2_set_params_t;

/**
 * BLE adapter operations (implemented by bc2_ble on the device, by a fake in the tests).
 * The @c set_id arguments of start / update / stop / take_failure are LANE numbers (physical advertising
 * instances 0..max_sets-1); the shaper maps the host's virtual set ids onto them (protocol 1.3).
 */
typedef struct {
    void *ctx;                                                        /**< passed to every call */
    bool (*ready)(void *ctx);                                         /**< host synced, sets can be started */
    uint8_t (*max_sets)(void *ctx);                                   /**< number of usable sets */
    void (*device_id)(void *ctx, uint8_t out[6]);                     /**< public MAC */
    /** Start a set. On BC2_ERR_BLE_ERROR @p rc carries the NimBLE return code. */
    bc2_status_t (*start)(void *ctx, uint8_t set_id, const bc2_set_params_t *p, int8_t *applied_tx,
                          uint16_t *rc);
    /** Replace the data of a running set. */
    bc2_status_t (*update)(void *ctx, uint8_t set_id, uint16_t mfr_id, const uint8_t *data,
                           uint8_t len, uint16_t *rc);
    /** Stop a set; returns false if the controller may still be advertising. */
    bool (*stop)(void *ctx, uint8_t set_id);
    /** Fetch one asynchronous set failure (restart after connection failed etc.). */
    bool (*take_failure)(void *ctx, uint8_t *set_id, uint8_t *reason);
    /**
     * Optional (NULL = no send feedback): fetch one lane whose max_events slot completed, i.e. the
     * controller really sent the requested number of advertising events. Each completion is returned once.
     */
    bool (*take_done)(void *ctx, uint8_t *lane);
    /**
     * Optional (NULL = no bench hook): reset the BLE controller on purpose (tuning key BENCH_CTRL_RESET). Returns false if
     * no reset was started (the host is not synced, a reset is already running). Not rate limited.
     */
    bool (*bench_ctrl_reset)(void *ctx);
    /** Optional (NULL = no diagnostics): fill the adapter part of the diagnostics (everything but lane_resets). */
    void (*get_diag)(void *ctx, bc2_diag_t *out);
} bc2_ble_ops_t;

#ifdef __cplusplus
}
#endif

#endif /* BC2_BLE_OPS_H */
