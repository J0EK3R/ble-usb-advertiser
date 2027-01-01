/**
 * @file bc2_core.h
 * @brief Session state machine of the advertiser: command handling, set table, keep-alive
 *        watchdog, button handling and LED state derivation.
 *
 * Pure C11. All hardware access goes through the small ops structs below, which the unit tests
 * replace with fakes. The core is NOT thread safe: the caller serialises all calls with one mutex.
 */
#ifndef BC2_CORE_H
#define BC2_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bc2_gatt.h"
#include "bc2_ble_ops.h"
#include "bc2_shaper.h"
#include "bc2_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Capacity of the host-visible set table: the number of virtual sets (protocol 1.3). PONG active_mask is a u16,
 * so 16 is exactly the protocol limit. The BLE adapter reports how many of them can advertise continuously.
 */
#define BC2_CORE_MAX_SETS 16u
/** How long the ERROR LED state lasts after a failure or a parse error burst. */
#define BC2_ERROR_DISPLAY_MS 2000u
/** How long the BUTTON_STOP LED state lasts. */
#define BC2_BUTTON_DISPLAY_MS 300u
/** How long the white activity flash after a SET_UPDATE lasts. */
#define BC2_ACTIVITY_FLASH_MS 60u

/** I/O operations (USB write, time, emergency reset). */
typedef struct {
    void *ctx;                                                        /**< passed to every call */
    void (*write)(void *ctx, const uint8_t *data, size_t len);        /**< responses / state events: best effort */
    /**
     * Scan reports and notifications: may be refused when the TX queue is under pressure (returns
     * false, the core counts the drop). NULL = same as write() and always accepted.
     */
    bool (*write_droppable)(void *ctx, const uint8_t *data, size_t len);
    uint32_t (*now_us)(void *ctx);                                    /**< free running microsecond clock */
    void (*hard_reset)(void *ctx);                                    /**< reset the chip (guaranteed silence) */
    /** Optional (NULL = unlimited resets): number of consecutive circuit breaker resets, kept across a software reset. */
    uint8_t (*breaker_resets)(void *ctx);
    /** Optional: record one more circuit breaker reset (called right before hard_reset()). */
    void (*breaker_note)(void *ctx);
    /** Optional: fill the platform part of GET_DIAG (reset reason, boot count, heap). */
    void (*platform_diag)(void *ctx, bc2_diag_t *out);
} bc2_io_ops_t;

/** After this many consecutive circuit breaker resets the breaker stops resetting the chip (reset loop guard). */
#define BC2_BREAKER_MAX_RESETS 3u

/** LED states, ordered by display priority (highest first) as documented in README. */
typedef enum {
    BC2_LED_ERROR,
    BC2_LED_BUTTON_STOP,
    BC2_LED_TIMEOUT,
    BC2_LED_ADVERTISING,
    BC2_LED_CONNECTED,
    BC2_LED_NO_HOST,
    BC2_LED_BOOT
} bc2_led_state_t;

/** Bookkeeping of one set slot. */
typedef struct {
    bool running;
    uint8_t flags;
    uint16_t interval;
    int8_t tx_power;                           /**< applied value reported by the BLE adapter */
    uint16_t mfr_id;
    uint8_t data_len;
    uint8_t data[BC2_MAX_DATA_NO_FLAGS];
} bc2_slot_t;

/** Core state. Treat as opaque; allocate it and call bc2_core_init(). */
typedef struct {
    bc2_ble_ops_t ble;
    bc2_io_ops_t io;
    bc2_framer_t framer;
    bc2_gatt_t gatt;               /**< scanner / GATT central logic (protocol 1.1) */
    bc2_slot_t slots[BC2_CORE_MAX_SETS];
    bool session;                  /**< a HELLO was accepted and no timeout happened since */
    bool timed_out;                /**< keep-alive timeout happened, cleared by HELLO */
    uint16_t keepalive_ms;         /**< effective keep-alive timeout */
    uint32_t last_rx_ms;           /**< time of the last valid frame */
    uint32_t error_until_ms;       /**< ERROR LED state active until this time (if error_active) */
    bool error_active;
    uint32_t button_until_ms;
    bool button_active;
    uint32_t activity_until_ms;
    bool activity_active;
    uint16_t seen_parse_errors;    /**< parse error counter value already reported to the LED */
    bc2_tuning_t tuning;           /**< protocol 1.2 tuning values, defaults after HELLO */
    bc2_stats_t stats;             /**< protocol 1.2 counters, zeroed by HELLO */
    uint8_t session_minor;         /**< protocol minor announced by the HELLO of the session (gates 1.3 behaviour) */
    bc2_shaper_t shaper;           /**< virtual set scheduler (protocol 1.3), owns the lanes of the BLE adapter */
    bool breaker_suspended;        /**< the circuit breaker wanted another reset but BC2_BREAKER_MAX_RESETS was reached */
} bc2_core_t;

/**
 * Initialise the core with its hardware operations. No session, no sets, no links.
 * @param gatt GATT adapter operations, or NULL for a build without GATT (requests answer NOT_SUPPORTED)
 */
void bc2_core_init(bc2_core_t *core, const bc2_ble_ops_t *ble, const bc2_gatt_ops_t *gatt, const bc2_io_ops_t *io);

/**
 * Feed received USB bytes; complete frames are handled and answered immediately.
 * @param now_ms millisecond clock since boot
 */
void bc2_core_on_bytes(bc2_core_t *core, const uint8_t *data, size_t len, uint32_t now_ms);

/**
 * Periodic housekeeping (call every bc2_core_tick_period_ms(), and whenever the GATT adapter signals an event):
 * adapter events, GATT deadlines, keep-alive timeout, asynchronous set failures.
 */
void bc2_core_tick(bc2_core_t *core, uint32_t now_ms);

/**
 * Recommended wait of the core task between two bc2_core_tick() calls: 5 ms while the shaper time-shares lanes
 * (slot hand-over latency), 20 ms otherwise. The task also wakes up earlier when the BLE adapter signals a completion.
 */
uint32_t bc2_core_tick_period_ms(const bc2_core_t *core);

/** Button short press: stop all sets, links and the scan immediately, keep the session, emit EVT_BUTTON. */
void bc2_core_on_button(bc2_core_t *core, uint32_t now_ms);

/** LED state to display now. */
bc2_led_state_t bc2_core_led_state(const bc2_core_t *core, uint32_t now_ms);

/** True while a scan runs or a GATT link / connect attempt exists (shown like advertising). */
bool bc2_core_gatt_active(const bc2_core_t *core);

/** True during the short white flash after a SET_UPDATE (visible activity while ADVERTISING). */
bool bc2_core_activity_flash(const bc2_core_t *core, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* BC2_CORE_H */
