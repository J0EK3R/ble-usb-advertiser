/**
 * @file bc2_protocol.h
 * @brief Wire protocol of the BC2 USB BLE advertiser: constants, framing, message codec.
 *
 * Pure C11, no ESP-IDF includes, so it can be unit tested on a Linux host.
 * The authoritative description of the protocol is docs/protocol.md; keep both in sync.
 */
#ifndef BC2_PROTOCOL_H
#define BC2_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------- */
/* Protocol and firmware version                                              */
/* ------------------------------------------------------------------------- */

#define BC2_PROTO_MAJOR 1      /**< Incompatible protocol changes bump this. */
#define BC2_PROTO_MINOR 3      /**< Additive protocol changes bump this (1.1 = GATT central, docs/protocol.md 13+; 1.2 = statistics and tuning, section 20; 1.3 = virtual sets / shaper, sections 23-26). */
#define BC2_FW_MAJOR 0         /**< Firmware version reported in HELLO_RSP. */
#define BC2_FW_MINOR 4
#define BC2_FW_PATCH 3

/* ------------------------------------------------------------------------- */
/* Framing constants                                                          */
/* ------------------------------------------------------------------------- */

#define BC2_SOF 0xB2u               /**< Start-of-frame marker byte. */
#define BC2_MIN_LEN 2u              /**< Smallest LEN value (TYPE + SEQ, empty payload). */
#define BC2_MAX_LEN 62u             /**< Largest LEN value (TYPE + SEQ + 60 payload bytes). */
#define BC2_MAX_PAYLOAD 60u         /**< Largest payload of one frame. */
#define BC2_MAX_FRAME 66u           /**< SOF + LEN + 62 + CRC(2). */
#define BC2_FRAME_TIMEOUT_MS 200u   /**< A frame must complete within this time after its first byte. */

/* ------------------------------------------------------------------------- */
/* Limits shared with the host                                                */
/* ------------------------------------------------------------------------- */

#define BC2_MAX_DATA_WITH_FLAGS 24u     /**< Max raw bytes per set when the AD flags field is added. */
#define BC2_MAX_DATA_NO_FLAGS 27u       /**< Max raw bytes per set without AD flags field. */
#define BC2_MIN_INTERVAL 32u            /**< Shortest advertising interval, 0.625 ms units (20 ms). */
#define BC2_MAX_INTERVAL 16384u         /**< Longest advertising interval, 0.625 ms units (10.24 s). */
#define BC2_TX_POWER_MAX 127            /**< tx_power value meaning "maximum of the controller". */
#define BC2_KEEPALIVE_MIN_MS 200u       /**< Lower clamp of the keep-alive timeout. */
#define BC2_KEEPALIVE_MAX_MS 10000u     /**< Upper clamp of the keep-alive timeout. */
#define BC2_KEEPALIVE_DEFAULT_MS 1000u  /**< Used when the host sends 0. */
#define BC2_SET_ID_SUMMARY 0xFFu        /**< GET_STATUS set_id value requesting the device summary. */
#define BC2_MAGIC "BC2ADV"              /**< 6 byte magic at the start of HELLO_RSP. */
#define BC2_MAGIC_LEN 6u
#define BC2_HELLO_RSP_LEN 32u           /**< Payload length of HELLO_RSP (27 bytes in protocol 1.0). */
#define BC2_HELLO_RSP_LEN_EXT 35u       /**< Payload length of HELLO_RSP for a host that announced protocol minor >= 3. */
#define BC2_STATS_RSP_LEN 40u           /**< Payload length of STATS_RSP up to protocol 1.2. */
#define BC2_STATS_RSP_LEN_EXT 60u       /**< Payload length of STATS_RSP for a host that announced protocol minor >= 3. */
#define BC2_PROTO_MINOR_SHAPER 3u       /**< First protocol minor that knows virtual sets and the extended responses. */
#define BC2_SHAPER_FLAG_VIRTUAL_SETS 0x01u   /**< HELLO_RSP shaper_flags bit0: set_ids up to max_virtual_sets-1 are accepted. */
#define BC2_SHAPER_FLAG_FEEDBACK 0x02u       /**< HELLO_RSP shaper_flags bit1: real send feedback (ADV_COMPLETE) is available. */

/** SET_START flag bits. */
#define BC2_FLAG_ADD_AD_FLAGS 0x01u     /**< bit0: add AD flags field 02 01 06. */
#define BC2_FLAG_PDU_SHIFT 1u           /**< bits1-2: PDU type. */
#define BC2_FLAG_PDU_MASK 0x06u
#define BC2_FLAG_RESERVED_MASK 0xF8u    /**< bits3-7 must be zero. */

/** Advertising PDU types (value of the PDU bits in the flags byte). */
typedef enum {
    BC2_PDU_ADV_IND = 0,         /**< connectable + scannable (default, like Android). */
    BC2_PDU_ADV_SCAN_IND = 1,    /**< scannable only. */
    BC2_PDU_ADV_NONCONN_IND = 2  /**< neither connectable nor scannable. */
} bc2_pdu_type_t;

/* ------------------------------------------------------------------------- */
/* Message types and status codes                                             */
/* ------------------------------------------------------------------------- */

/** Message TYPE byte. Ranges are documented in docs/protocol.md section 3. */
typedef enum {
    BC2_MSG_HELLO = 0x01,
    BC2_MSG_PING = 0x02,
    BC2_MSG_SET_START = 0x10,
    BC2_MSG_SET_UPDATE = 0x11,
    BC2_MSG_SET_STOP = 0x12,
    BC2_MSG_STOP_ALL = 0x13,
    BC2_MSG_GET_STATUS = 0x14,
    BC2_MSG_GET_STATS = 0x20,         /**< protocol 1.2: read (and optionally reset) the counters */
    BC2_MSG_GET_TUNING = 0x21,        /**< protocol 1.2: read one tuning value */
    BC2_MSG_SET_TUNING = 0x22,        /**< protocol 1.2: change one tuning value */
    BC2_MSG_GET_DIAG = 0x23,          /**< 1.3 additive (fw 0.4.1): read the BLE adapter diagnostics */
    BC2_MSG_ACK = 0x80,
    BC2_MSG_HELLO_RSP = 0x81,
    BC2_MSG_PONG = 0x82,
    BC2_MSG_SET_STATUS_RSP = 0x83,
    BC2_MSG_STATS_RSP = 0xA2,         /**< protocol 1.2: answer to GET_STATS */
    BC2_MSG_DIAG_RSP = 0xA3,          /**< 1.3 additive (fw 0.4.1): answer to GET_DIAG */
    BC2_MSG_EVT_SET_STOPPED = 0xE0,
    BC2_MSG_EVT_BUTTON = 0xE1,
    BC2_MSG_EVT_TIMEOUT = 0xE2
} bc2_msg_type_t;

/**
 * TYPE ranges of the GATT messages (protocol 1.1, see bc2_gatt_protocol.h) and the part of the
 * ranges that is still reserved. A device answers every type it does not implement, including the
 * reserved ones and all device-to-host types, with ACK(UNKNOWN_CMD).
 */
#define BC2_RESERVED_GATT_REQ_FIRST 0x3Bu   /**< host->device, still reserved (0x30-0x3A are used). */
#define BC2_RESERVED_GATT_REQ_LAST 0x4Fu
#define BC2_RESERVED_GATT_RSP_FIRST 0xA4u   /**< device->host responses, still reserved (0xA0-0xA3 used). */
#define BC2_RESERVED_GATT_RSP_LAST 0xBFu
#define BC2_RESERVED_GATT_EVT_FIRST 0xC9u   /**< device->host events, still reserved (0xC0-0xC8 used). */
#define BC2_RESERVED_GATT_EVT_LAST 0xDFu

/** Status code carried in ACK frames. */
typedef enum {
    BC2_OK = 0,
    BC2_ERR_UNKNOWN_CMD = 1,
    BC2_ERR_BAD_LENGTH = 2,
    BC2_ERR_BAD_PARAM = 3,
    BC2_ERR_NO_SESSION = 4,
    BC2_ERR_VERSION_UNSUPPORTED = 5,
    BC2_ERR_ALREADY_RUNNING = 6,
    BC2_ERR_SET_NOT_FOUND = 7,
    BC2_ERR_PAYLOAD_TOO_LARGE = 8,
    BC2_ERR_BLE_ERROR = 9,
    BC2_ERR_NO_RESOURCES = 10,
    /* ---- protocol 1.1 (GATT) ---- */
    BC2_ERR_BUSY = 11,            /**< a procedure is already running on the connection / controller queue full */
    BC2_ERR_NOT_CONNECTED = 12,   /**< conn_id has no connected link */
    BC2_ERR_TIMEOUT = 13,         /**< GATT procedure did not finish within 5 s (link is terminated) */
    BC2_ERR_ATT_ERROR = 14,       /**< peer answered with an ATT error, ACK extra = att_error u8 */
    BC2_ERR_DISCONNECTED = 15,    /**< link was lost while the request was pending */
    BC2_ERR_NOT_SUPPORTED = 16    /**< feature not built into this firmware */
} bc2_status_t;

/** Reason byte of EVT_SET_STOPPED. */
typedef enum {
    BC2_STOP_BLE_ERROR = 1,           /**< the controller reported an error for the set */
    BC2_STOP_DISCONNECT_FAILED = 2    /**< connection teardown / restart of the set failed */
} bc2_stop_reason_t;

/* ------------------------------------------------------------------------- */
/* CRC-16/CCITT-FALSE                                                         */
/* ------------------------------------------------------------------------- */

/** Initial value of the CRC. */
#define BC2_CRC_INIT 0xFFFFu

/**
 * Continue a CRC-16/CCITT-FALSE computation (poly 0x1021, no reflection, xorout 0).
 * @param crc  running CRC (BC2_CRC_INIT for the first call)
 * @param data bytes to add
 * @param len  number of bytes
 * @return updated CRC
 */
uint16_t bc2_crc16_update(uint16_t crc, const uint8_t *data, size_t len);

/** CRC of a complete buffer (init 0xFFFF). Check value of "123456789" is 0x29B1. */
uint16_t bc2_crc16(const uint8_t *data, size_t len);

/* ------------------------------------------------------------------------- */
/* Frames and the streaming framer                                            */
/* ------------------------------------------------------------------------- */

/** A decoded frame (without SOF/LEN/CRC). */
typedef struct {
    uint8_t type;                         /**< message TYPE */
    uint8_t seq;                          /**< sequence number chosen by the host */
    uint8_t len;                          /**< payload length 0..BC2_MAX_PAYLOAD */
    uint8_t payload[BC2_MAX_PAYLOAD];     /**< payload bytes */
} bc2_frame_t;

/**
 * Serialize a frame to wire format (SOF, LEN, TYPE, SEQ, PAYLOAD, CRC little-endian).
 * @param frame frame to send
 * @param out   output buffer
 * @param cap   capacity of @p out
 * @return number of bytes written, 0 if the frame is invalid or the buffer too small
 */
size_t bc2_frame_encode(const bc2_frame_t *frame, uint8_t *out, size_t cap);

/**
 * Streaming parser state. Bytes are appended with bc2_framer_push() and complete frames are
 * fetched with bc2_framer_next(); see docs/protocol.md section 2 for the resync rules.
 */
typedef struct {
    uint8_t buf[BC2_MAX_FRAME];   /**< bytes received but not yet consumed, buf[0] is the candidate SOF */
    size_t len;                   /**< number of valid bytes in buf */
    uint32_t start_ms;            /**< time the candidate frame started (for the 200 ms timeout) */
    uint16_t parse_errors;        /**< frames dropped because of bad LEN, bad CRC or timeout (wraps) */
} bc2_framer_t;

/** Reset a framer, including its error counter. */
void bc2_framer_init(bc2_framer_t *f);

/**
 * Append one received byte. If a partial frame has been waiting for more than
 * BC2_FRAME_TIMEOUT_MS it is dropped first (counted as parse error).
 * Call bc2_framer_next() until it returns false after every push.
 * @param now_ms monotonic millisecond clock (wrap-safe)
 */
void bc2_framer_push(bc2_framer_t *f, uint8_t byte, uint32_t now_ms);

/**
 * Try to extract the next complete, CRC-valid frame from the buffered bytes.
 * Garbage before a SOF is skipped silently; bad LEN or bad CRC drops only the SOF byte
 * and rescans, so a valid frame that started inside a corrupted one is still found.
 * @return true and fills @p out if a frame was found
 */
bool bc2_framer_next(bc2_framer_t *f, bc2_frame_t *out);

/* ------------------------------------------------------------------------- */
/* Decoded requests                                                           */
/* ------------------------------------------------------------------------- */

/** HELLO request. */
typedef struct {
    uint8_t proto_major;
    uint8_t proto_minor;
    uint16_t keepalive_ms;   /**< requested value, not yet clamped */
} bc2_req_hello_t;

/** SET_START request. @c data points into the frame payload. */
typedef struct {
    uint8_t set_id;
    uint8_t flags;
    uint16_t interval;       /**< 0.625 ms units */
    int8_t tx_power;         /**< dBm or BC2_TX_POWER_MAX */
    uint16_t mfr_id;
    uint8_t data_len;
    const uint8_t *data;
} bc2_req_set_start_t;

/** SET_UPDATE request. @c data points into the frame payload. */
typedef struct {
    uint8_t set_id;
    uint16_t mfr_id;
    uint8_t data_len;
    const uint8_t *data;
} bc2_req_set_update_t;

/**
 * Decode functions validate length first (BAD_LENGTH), then values (BAD_PARAM),
 * then size limits (PAYLOAD_TOO_LARGE). They return BC2_OK on success.
 */
bc2_status_t bc2_decode_hello(const bc2_frame_t *f, bc2_req_hello_t *out);
bc2_status_t bc2_decode_set_start(const bc2_frame_t *f, bc2_req_set_start_t *out);
bc2_status_t bc2_decode_set_update(const bc2_frame_t *f, bc2_req_set_update_t *out);
/** Requests with a single set_id byte: SET_STOP and GET_STATUS. */
bc2_status_t bc2_decode_set_id(const bc2_frame_t *f, uint8_t *set_id);
/** Requests without payload: PING and STOP_ALL. */
bc2_status_t bc2_decode_empty(const bc2_frame_t *f);

/** Maximum raw data length allowed for a set started with @p flags. */
uint8_t bc2_max_data_len(uint8_t flags);

/** Size of a legacy advertising payload in bytes. */
#define BC2_LEGACY_ADV_MAX 31u

/**
 * Build the advertising data of a set: optional flags field `02 01 06` followed by one
 * manufacturer specific data structure `len FF mfr_lo mfr_hi data...`.
 * @param flags  SET_START flag byte (only the AD flags bit is evaluated)
 * @param mfr_id manufacturer id (little endian on air)
 * @param data   raw manufacturer data
 * @param len    number of raw bytes, must fit bc2_max_data_len(flags)
 * @param out    buffer of at least BC2_LEGACY_ADV_MAX bytes
 * @return bytes written, 0 if @p len is too large
 */
size_t bc2_build_adv_data(uint8_t flags, uint16_t mfr_id, const uint8_t *data, uint8_t len, uint8_t *out);

/* ------------------------------------------------------------------------- */
/* Responses and events                                                       */
/* ------------------------------------------------------------------------- */

/** Content of HELLO_RSP. */
typedef struct {
    uint8_t status;                 /**< always BC2_OK, errors use ACK */
    uint8_t proto_major;
    uint8_t proto_minor;
    uint8_t fw_major;
    uint8_t fw_minor;
    uint8_t fw_patch;
    uint8_t max_sets;
    uint8_t max_data_with_flags;
    uint8_t max_data_no_flags;
    uint16_t min_interval;
    uint16_t max_interval;
    uint16_t keepalive_ms;          /**< effective (clamped) value */
    uint8_t device_id[6];           /**< Bluetooth public MAC */
    uint8_t gatt_flags;             /**< bit0 scan, bit1 GATT central, bit2 failsafe write (0 = no GATT) */
    uint8_t max_conns;              /**< simultaneous GATT links (0 if GATT is not built in) */
    uint8_t max_value_len;          /**< largest GATT value in one frame (56) */
    uint8_t max_scan_data;          /**< largest advertising data in a scan report (31) */
    uint8_t failsafe_slots;         /**< failsafe writes per connection (4, 0 if unsupported) */
    /* ---- protocol 1.3, only encoded when @c extended is set (host announced minor >= 3) ---- */
    bool extended;                  /**< encode the 3 shaper bytes (payload 35 instead of 32 bytes) */
    uint8_t shaper_flags;           /**< BC2_SHAPER_FLAG_* */
    uint8_t max_virtual_sets;       /**< number of accepted set_ids (16) */
    uint8_t physical_sets;          /**< advertising instances on the chip, equal to max_sets */
} bc2_hello_rsp_t;

/** Content of PONG. */
typedef struct {
    uint8_t state;                  /**< 0 idle, 1 advertising */
    uint16_t active_mask;           /**< bit n set = set n running */
    uint16_t parse_errors;
    uint32_t uptime_ms;
} bc2_pong_t;

/** Content of SET_STATUS_RSP. @c data is copied by the encoder. */
typedef struct {
    uint8_t set_id;
    uint8_t running;
    uint8_t flags;
    uint16_t interval;
    int8_t tx_power;
    uint16_t mfr_id;
    uint8_t data_len;
    const uint8_t *data;
} bc2_set_status_t;

/** Tuning keys of protocol 1.2 (SET_TUNING / GET_TUNING). All values are volatile: HELLO restores the defaults. */
typedef enum {
    BC2_TUNE_CHAN_MAP = 1,          /**< advertising channels of sets started afterwards: bit0 = 37, bit1 = 38, bit2 = 39; 1..7, default 7 */
    BC2_TUNE_INTERVAL_SPREAD = 2,   /**< sets started afterwards use interval_max = interval + spread (0.625 ms units); 0..1024, default 0 */
    BC2_TUNE_UPDATE_MODE = 3,       /**< 0 = change the data of the running set in place (default), 1 = stop and start the set again on every SET_UPDATE */
    /* ---- protocol 1.3 (shaper) ---- */
    BC2_TUNE_SHAPER_MODE = 4,       /**< 0 = off (no free lane = NO_RESOURCES), 1 = automatic (default), 2 = always shaped */
    BC2_TUNE_SLOT_EVENTS = 5,       /**< advertising events per slot; 1..8, default 2 */
    BC2_TUNE_MIN_SENDS = 6,         /**< events every new value must be confirmed on air; 1..16, default 3 */
    BC2_TUNE_MAX_AGE_MS = 7,        /**< an unchanged set not served for this long gets "hot" priority; 50..5000, default 400 */
    BC2_TUNE_SHAPER_STATE = 8,      /**< read only: 0 = direct, 1 = shaped */
    /* ---- firmware 0.4.3, additive to 1.3 ---- */
    BC2_TUNE_BENCH_CTRL_RESET = 9   /**< bench hook, write 1 = reset the BLE controller now (value 0 = nothing); reads 0. Handled by the core, not stored in bc2_tuning_t */
} bc2_tune_key_t;

#define BC2_TUNE_CHAN_MAP_DEFAULT 7u
#define BC2_TUNE_SPREAD_MAX 1024u

#define BC2_TUNE_SHAPER_MODE_DEFAULT 1u
#define BC2_TUNE_SLOT_EVENTS_DEFAULT 2u
#define BC2_TUNE_MIN_SENDS_DEFAULT 3u
#define BC2_TUNE_MAX_AGE_DEFAULT 400u

/** Values of the tuning keys; bc2_tuning_defaults() gives the all-defaults state. */
typedef struct {
    uint8_t chan_map;
    uint16_t interval_spread;
    uint8_t update_mode;
    uint8_t shaper_mode;            /**< protocol 1.3 key 4 */
    uint8_t slot_events;            /**< key 5 */
    uint8_t min_sends;              /**< key 6 */
    uint16_t max_age_ms;            /**< key 7 */
    uint8_t shaper_state;           /**< key 8, read only: maintained by the core (0 direct, 1 shaped) */
} bc2_tuning_t;

/** The default value of every tuning key (what HELLO restores). */
bc2_tuning_t bc2_tuning_defaults(void);

/** Content of STATS_RSP: counters since HELLO (or the last reset), 40 bytes on the wire (60 with the 1.3 extension). */
typedef struct {
    uint32_t uptime_ms;
    uint32_t frames_rx;             /**< valid frames received */
    uint32_t parse_errors;          /**< corrupt frames (does not wrap at 16 bit like PONG) */
    uint32_t set_starts;            /**< accepted SET_START */
    uint32_t set_updates;           /**< accepted SET_UPDATE */
    uint32_t ble_errors;            /**< SET_START / SET_UPDATE that failed in the BLE adapter */
    uint32_t update_us_last;        /**< processing time of the last accepted SET_UPDATE */
    uint32_t update_us_max;         /**< longest processing time since the counters started */
    uint32_t update_us_total;       /**< sum of all processing times (average = total / set_updates) */
    uint32_t gatt_drops;            /**< scan reports and notifications dropped (sum of both 16 bit totals) */
    /* ---- protocol 1.3, only encoded when @c extended is set (host announced minor >= 3) ---- */
    bool extended;                  /**< encode the 5 shaper counters (payload 60 instead of 40 bytes); not a counter */
    uint32_t shaper_slots;          /**< slots started */
    uint32_t shaper_completes;      /**< ADV_COMPLETE confirmations of slots */
    uint32_t shaper_slot_timeouts;  /**< slots stopped by the shaper because no completion arrived in time */
    uint32_t shaper_gap_ms_max;     /**< longest wait of a running set between two slots (shaped mode only) */
    uint32_t shaper_stop_late;      /**< pending stops dropped after BC2_SHAPER_STOP_FLUSH_MAX_MS without full credit */
} bc2_stats_t;

/** Number of lanes the diagnostics keep a failure counter for (the protocol maximum of virtual sets). */
#define BC2_DIAG_LANES 16u
/** Payload length of DIAG_RSP. */
#define BC2_DIAG_RSP_LEN 60u

/** Adapter operation that failed, as reported in the diagnostics (0 = none). */
typedef enum {
    BC2_DIAG_OP_NONE = 0,
    BC2_DIAG_OP_CONFIGURE = 1,        /**< ble_gap_ext_adv_configure */
    BC2_DIAG_OP_SET_ADDR = 2,         /**< ble_gap_ext_adv_set_addr */
    BC2_DIAG_OP_SET_DATA = 3,         /**< ble_gap_ext_adv_set_data while starting */
    BC2_DIAG_OP_RSP_SET_DATA = 4,     /**< ble_gap_ext_adv_rsp_set_data */
    BC2_DIAG_OP_START = 5,            /**< ble_gap_ext_adv_start */
    BC2_DIAG_OP_STOP = 6,             /**< ble_gap_ext_adv_stop */
    BC2_DIAG_OP_REMOVE = 7,           /**< ble_gap_ext_adv_remove */
    BC2_DIAG_OP_UPDATE_SET_DATA = 8,  /**< ble_gap_ext_adv_set_data of an in-place update */
    BC2_DIAG_OP_UPDATE_FALLBACK = 9,  /**< stop / set_data / start of the update fallback */
    BC2_DIAG_OP_RESTART = 10          /**< restart after an ended connectable advertisement */
} bc2_diag_op_t;

/** One entry of the "most frequent failures" list: operation, NimBLE return code and how often. */
typedef struct {
    uint8_t op;                     /**< bc2_diag_op_t */
    uint16_t rc;                    /**< NimBLE return code (low 16 bit) */
    uint16_t count;                 /**< occurrences (saturating) */
} bc2_diag_rc_t;

/** Content of DIAG_RSP: what the BLE adapter (and the shaper) observed failing. Counters since power-up. */
typedef struct {
    uint8_t last_op;                /**< operation of the last failed adapter call */
    uint8_t last_lane;              /**< lane of that call */
    uint16_t last_rc;               /**< return code of that call */
    bc2_diag_rc_t top[3];           /**< the three most frequent (operation, rc) pairs, count 0 = unused */
    uint16_t stale_events;          /**< ADV_COMPLETE events that did not belong to the current slot (ignored) */
    uint16_t heals;                 /**< starts that succeeded only after the adapter stopped / removed a stale instance */
    uint8_t mbuf_free_min;          /**< lowest number of free NimBLE mbufs seen while building advertising data (saturating) */
    uint16_t mbuf_alloc_fail;       /**< advertising data that could not be built because no mbuf was free */
    uint8_t connections;            /**< open links of the connectable sets right now */
    uint16_t lane_resets;           /**< chip resets requested by the lane circuit breaker of the shaper */
    uint8_t breaker_resets;         /**< consecutive breaker resets kept across resets (RTC memory, cleared on power-on / after 10 min) */
    uint8_t breaker_suspended;      /**< 1 = the breaker would reset the chip again but stays suspended (reset loop guard) */
    uint8_t lane_fail[BC2_DIAG_LANES]; /**< failed slot / direct starts per lane (saturating at 255) */
    uint8_t reset_reason;           /**< esp_reset_reason_t of the last boot (1 power-on, 3 software, 4 panic, 6 task watchdog ...) */
    uint16_t boot_count;            /**< boots since power-on (RTC memory, survives software resets, saturating) */
    uint16_t transient;             /**< adapter calls (a whole start, or a set_data that hit the shortage on its first try) retried after a transient memory error (HCI 0x07, ENOMEM) */
    uint16_t ctrl_resets;           /**< BLE controller resets the adapter performed because HCI 0x07 became persistent */
    uint16_t heap_free_kb;          /**< free heap in KiB right now (saturating) */
    uint32_t heap_min;              /**< lowest free heap since boot */
} bc2_diag_t;

/** Build DIAG_RSP (60 bytes, see docs/protocol.md section 27). */
void bc2_encode_diag(bc2_frame_t *out, uint8_t seq, const bc2_diag_t *diag);

/** Build STATS_RSP. */
void bc2_encode_stats(bc2_frame_t *out, uint8_t seq, const bc2_stats_t *stats);
/** GET_STATS payload: `reset u8` (0 or 1). */
bc2_status_t bc2_decode_get_stats(const bc2_frame_t *f, bool *reset);
/** GET_TUNING payload: `key u8`. */
bc2_status_t bc2_decode_get_tuning(const bc2_frame_t *f, uint8_t *key);
/** SET_TUNING payload: `key u8, value i32 little endian`. */
bc2_status_t bc2_decode_set_tuning(const bc2_frame_t *f, uint8_t *key, int32_t *value);
/** Range check of one tuning value; BC2_ERR_BAD_PARAM for an unknown key or an out of range value. */
bc2_status_t bc2_tuning_apply(bc2_tuning_t *tuning, uint8_t key, int32_t value);
/** Read one tuning value; BC2_ERR_BAD_PARAM for an unknown key. */
bc2_status_t bc2_tuning_get(const bc2_tuning_t *tuning, uint8_t key, int32_t *value);

/** Build ACK(orig_type, status, extra). @return false if @p extra_len is too large. */
bool bc2_encode_ack(bc2_frame_t *out, uint8_t seq, uint8_t orig_type, uint8_t status,
                    const uint8_t *extra, uint8_t extra_len);
void bc2_encode_hello_rsp(bc2_frame_t *out, uint8_t seq, const bc2_hello_rsp_t *rsp);
void bc2_encode_pong(bc2_frame_t *out, uint8_t seq, const bc2_pong_t *pong);
bool bc2_encode_set_status(bc2_frame_t *out, uint8_t seq, const bc2_set_status_t *st);
void bc2_encode_evt_set_stopped(bc2_frame_t *out, uint8_t set_id, uint8_t reason);
void bc2_encode_evt_button(bc2_frame_t *out);
void bc2_encode_evt_timeout(bc2_frame_t *out, uint16_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* BC2_PROTOCOL_H */
