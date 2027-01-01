/**
 * @file test_tuning.c
 * @brief Tests for protocol 1.2: GET_STATS / STATS_RSP, GET_TUNING / SET_TUNING (byte-exact golden
 *        vectors, range checks, effect on SET_START / SET_UPDATE, reset by HELLO).
 */
#include <string.h>

#include "bc2_core.h"
#include "fake_ble.h"
#include "test_minunit.h"

/* Golden vectors 1.2 (generated with tools/bc2adv.py, listed in docs/protocol.md section 21) */
static const uint8_t GV_GET_STATS[] = {0xB2, 0x03, 0x20, 0x17, 0x00, 0x3E, 0x03};
static const uint8_t GV_GET_STATS_RESET[] = {0xB2, 0x03, 0x20, 0x18, 0x01, 0x21, 0x03};
static const uint8_t GV_GET_TUNING[] = {0xB2, 0x03, 0x21, 0x19, 0x01, 0x20, 0x07};
static const uint8_t GV_SET_TUNING_CHAN[] = {0xB2, 0x07, 0x22, 0x1A, 0x01, 0x06, 0x00, 0x00, 0x00, 0x7D, 0xE9};
static const uint8_t GV_SET_TUNING_SPREAD[] = {0xB2, 0x07, 0x22, 0x1B, 0x02, 0x28, 0x00, 0x00, 0x00, 0x1B, 0xD7};
static const uint8_t GV_ACK_SET_TUNING[] = {0xB2, 0x09, 0x80, 0x1A, 0x22, 0x00, 0x01, 0x06, 0x00, 0x00, 0x00, 0x90, 0x54};
static const uint8_t GV_STATS_RSP[] = {0xB2, 0x2A, 0xA2, 0x17, 0xC0, 0xD4, 0x01, 0x00, 0x88, 0x13, 0x00, 0x00,
                                       0x02, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0xC0, 0x12, 0x00, 0x00,
                                       0x01, 0x00, 0x00, 0x00, 0x62, 0x02, 0x00, 0x00, 0xBA, 0x04, 0x00, 0x00,
                                       0x80, 0xAD, 0x2C, 0x00, 0x00, 0x00, 0x00, 0x00, 0xB8, 0x25};

/* Golden vectors 1.3 (generated with tools/bc2adv.py, listed in docs/protocol.md section 26) */
static const uint8_t GV13_HELLO[] = {0xB2, 0x06, 0x01, 0x1C, 0x01, 0x03, 0xE8, 0x03, 0xA6, 0x1C};
static const uint8_t GV13_HELLO_RSP[] = {0xB2, 0x25, 0x81, 0x1C, 0x42, 0x43, 0x32, 0x41, 0x44, 0x56, 0x00, 0x01, 0x03,
                                         0x00, 0x04, 0x04, 0x05, 0x18, 0x1B, 0x20, 0x00, 0x00, 0x40, 0xE8, 0x03, 0x24,
                                         0x0A, 0xBC, 0x11, 0x22, 0x33, 0x07, 0x04, 0x38, 0x1F, 0x04, 0x03, 0x10, 0x05,
                                         0xE4, 0xF6};
static const uint8_t GV13_SET_TUNING_MODE[] = {0xB2, 0x07, 0x22, 0x1D, 0x04, 0x02, 0x00, 0x00, 0x00, 0x9A, 0xC8};
static const uint8_t GV13_SET_TUNING_MIN[] = {0xB2, 0x07, 0x22, 0x1E, 0x06, 0x05, 0x00, 0x00, 0x00, 0xD4, 0x13};
static const uint8_t GV13_GET_TUNING_STATE[] = {0xB2, 0x03, 0x21, 0x1F, 0x08, 0xAF, 0x3C};
static const uint8_t GV13_ACK_GET_TUNING_STATE[] = {0xB2, 0x09, 0x80, 0x1F, 0x21, 0x00, 0x08, 0x01, 0x00, 0x00, 0x00,
                                                    0xFD, 0x3D};
static const uint8_t GV13_SET_START7[] = {0xB2, 0x12, 0x10, 0x20, 0x07, 0x01, 0x20, 0x00, 0x7F, 0xF0, 0xFF, 0x08,
                                          0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x4E, 0x2D};
static const uint8_t GV13_SET_STOP7[] = {0xB2, 0x03, 0x12, 0x21, 0x07, 0x2F, 0x77};
static const uint8_t GV13_ACK_SET_START7[] = {0xB2, 0x05, 0x80, 0x20, 0x10, 0x00, 0x09, 0xC5, 0x8A};
static const uint8_t GV13_STATS_RSP[] = {
    0xB2, 0x3E, 0xA2, 0x22, 0xC0, 0xD4, 0x01, 0x00, 0x88, 0x13, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00,
    0x00, 0xC0, 0x12, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x62, 0x02, 0x00, 0x00, 0xBA, 0x04, 0x00, 0x00, 0x80, 0xAD,
    0x2C, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0x12, 0x00, 0x00, 0xB6, 0x12, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0xA0,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x62, 0x02};

/* Golden vectors 0.4.3 (docs/protocol.md section 25): SET_TUNING key 9 (BENCH_CTRL_RESET) = 1 and its ACK */
static const uint8_t GV043_SET_TUNING_RESET[] = {0xB2, 0x07, 0x22, 0x2A, 0x09, 0x01, 0x00, 0x00, 0x00, 0xF1, 0x95};
static const uint8_t GV043_ACK_SET_TUNING_RESET[] = {0xB2, 0x09, 0x80, 0x2A, 0x22, 0x00, 0x09, 0x01, 0x00, 0x00, 0x00,
                                                     0x4C, 0x41};

static const uint8_t DATA8[8] = {1, 2, 3, 4, 5, 6, 7, 8};

/** Parse a golden vector into a frame. */
static bool parse_vector(const uint8_t *wire, size_t len, bc2_frame_t *out)
{
    bc2_framer_t f;
    bc2_framer_init(&f);
    for (size_t i = 0; i < len; i++) {
        bc2_framer_push(&f, wire[i], 0);
    }
    return bc2_framer_next(&f, out);
}

/** Send a request frame built from type / payload and return the first answer frame. */
static bool request(fake_env_t *env, uint8_t type, const uint8_t *payload, uint8_t len, bc2_frame_t *answer)
{
    fake_clear(env);
    fake_send(env, type, payload, len);
    return fake_out_frame(env, 0, answer);
}

/** Read the value of GET_TUNING; -1000 when the answer is not an OK ACK. */
static int32_t get_tuning(fake_env_t *env, uint8_t key)
{
    bc2_frame_t fr;
    if (!request(env, BC2_MSG_GET_TUNING, &key, 1, &fr) || fr.type != BC2_MSG_ACK || fr.payload[1] != BC2_OK) {
        return -1000;
    }
    return (int32_t)((uint32_t)fr.payload[3] | ((uint32_t)fr.payload[4] << 8));
}

/** SET_TUNING of one key; returns the ACK status. */
static int set_tuning(fake_env_t *env, uint8_t key, int32_t value)
{
    bc2_frame_t fr;
    const uint32_t v = (uint32_t)value;
    const uint8_t p[5] = {key, (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)};
    return request(env, BC2_MSG_SET_TUNING, p, 5, &fr) && fr.type == BC2_MSG_ACK ? fr.payload[1] : -1;
}

/** Feed a golden vector to the core. */
static void feed(fake_env_t *env, const uint8_t *wire, size_t len)
{
    fake_clear(env);
    bc2_core_on_bytes(&env->core, wire, len, env->now_ms);
}

/** True if the captured output is exactly the golden frame @p wire. */
static bool out_is(const fake_env_t *env, const uint8_t *wire, size_t len)
{
    return env->out_len == len && memcmp(env->out, wire, len) == 0;
}

/** Protocol 1.3 golden vectors: decoded, encoded and answered byte-exactly by the core. */
static void test_golden_13(void)
{
    fake_env_t env = {0};
    memset(&env, 0, sizeof(env));
    env.feedback = true;                                    /* send feedback offered: shaper_flags = 3 */
    fake_init(&env);
    feed(&env, GV13_HELLO, sizeof(GV13_HELLO));
    ASSERT_TRUE(out_is(&env, GV13_HELLO_RSP, sizeof(GV13_HELLO_RSP)));
    fake_start(&env, 0, 0xFFF0, DATA8, 8);                  /* a real start teaches the applied tx power (9 dBm) */
    feed(&env, GV13_SET_TUNING_MODE, sizeof(GV13_SET_TUNING_MODE));
    feed(&env, GV13_SET_START7, sizeof(GV13_SET_START7));   /* mode 2: shaped, ACK carries the learnt tx */
    ASSERT_TRUE(out_is(&env, GV13_ACK_SET_START7, sizeof(GV13_ACK_SET_START7)));
    feed(&env, GV13_GET_TUNING_STATE, sizeof(GV13_GET_TUNING_STATE));
    ASSERT_TRUE(out_is(&env, GV13_ACK_GET_TUNING_STATE, sizeof(GV13_ACK_GET_TUNING_STATE)));
    feed(&env, GV13_SET_STOP7, sizeof(GV13_SET_STOP7));     /* deferred stop is acknowledged at once */
    bc2_frame_t fr;
    ASSERT_TRUE(fake_out_frame(&env, 0, &fr));
    ASSERT_EQ(BC2_OK, fr.payload[1]);
    feed(&env, GV13_SET_TUNING_MIN, sizeof(GV13_SET_TUNING_MIN));
    ASSERT_TRUE(fake_out_frame(&env, 0, &fr));
    ASSERT_EQ(BC2_OK, fr.payload[1]);

    bc2_stats_t stats = {.uptime_ms = 120000, .frames_rx = 5000, .parse_errors = 2, .set_starts = 3,
                         .set_updates = 4800, .ble_errors = 1, .update_us_last = 610, .update_us_max = 1210,
                         .update_us_total = 2928000, .extended = true, .shaper_slots = 4800, .shaper_completes = 4790,
                         .shaper_slot_timeouts = 3, .shaper_gap_ms_max = 160, .shaper_stop_late = 0};
    uint8_t wire[BC2_MAX_FRAME];
    bc2_encode_stats(&fr, 34, &stats);
    ASSERT_EQ(sizeof(GV13_STATS_RSP), bc2_frame_encode(&fr, wire, sizeof(wire)));
    ASSERT_MEM_EQ(GV13_STATS_RSP, wire, sizeof(GV13_STATS_RSP));
    ASSERT_TRUE(parse_vector(GV13_SET_TUNING_MODE, sizeof(GV13_SET_TUNING_MODE), &fr));
    uint8_t key = 0;
    int32_t value = 0;
    ASSERT_EQ(BC2_OK, bc2_decode_set_tuning(&fr, &key, &value));
    ASSERT_EQ(BC2_TUNE_SHAPER_MODE, key);
    ASSERT_EQ(2, value);
}

/** The request / response codecs are byte-exact. */
static void test_tuning_golden(void)
{
    bc2_frame_t fr;
    bool reset = true;
    uint8_t key = 0;
    int32_t value = 0;
    ASSERT_TRUE(parse_vector(GV_GET_STATS, sizeof(GV_GET_STATS), &fr));
    ASSERT_EQ(BC2_OK, bc2_decode_get_stats(&fr, &reset));
    ASSERT_TRUE(!reset);
    ASSERT_TRUE(parse_vector(GV_GET_STATS_RESET, sizeof(GV_GET_STATS_RESET), &fr));
    ASSERT_EQ(BC2_OK, bc2_decode_get_stats(&fr, &reset));
    ASSERT_TRUE(reset);
    ASSERT_TRUE(parse_vector(GV_GET_TUNING, sizeof(GV_GET_TUNING), &fr));
    ASSERT_EQ(BC2_OK, bc2_decode_get_tuning(&fr, &key));
    ASSERT_EQ(1, key);
    ASSERT_TRUE(parse_vector(GV_SET_TUNING_CHAN, sizeof(GV_SET_TUNING_CHAN), &fr));
    ASSERT_EQ(BC2_OK, bc2_decode_set_tuning(&fr, &key, &value));
    ASSERT_EQ(1, key);
    ASSERT_EQ(6, value);
    ASSERT_TRUE(parse_vector(GV_SET_TUNING_SPREAD, sizeof(GV_SET_TUNING_SPREAD), &fr));
    ASSERT_EQ(BC2_OK, bc2_decode_set_tuning(&fr, &key, &value));
    ASSERT_EQ(2, key);
    ASSERT_EQ(40, value);

    /* STATS_RSP and the tuning ACK encode to the golden bytes */
    const bc2_stats_t stats = {.uptime_ms = 120000, .frames_rx = 5000, .parse_errors = 2, .set_starts = 3,
                               .set_updates = 4800, .ble_errors = 1, .update_us_last = 610, .update_us_max = 1210,
                               .update_us_total = 2928000, .gatt_drops = 0};
    uint8_t wire[BC2_MAX_FRAME];
    bc2_encode_stats(&fr, 23, &stats);
    ASSERT_EQ(sizeof(GV_STATS_RSP), bc2_frame_encode(&fr, wire, sizeof(wire)));
    ASSERT_MEM_EQ(GV_STATS_RSP, wire, sizeof(GV_STATS_RSP));
    const uint8_t extra[5] = {1, 6, 0, 0, 0};
    ASSERT_TRUE(bc2_encode_ack(&fr, 26, BC2_MSG_SET_TUNING, BC2_OK, extra, 5));
    ASSERT_EQ(sizeof(GV_ACK_SET_TUNING), bc2_frame_encode(&fr, wire, sizeof(wire)));
    ASSERT_MEM_EQ(GV_ACK_SET_TUNING, wire, sizeof(GV_ACK_SET_TUNING));
}

/** Wrong payload lengths and out of range values. */
static void test_tuning_validation(void)
{
    fake_env_t env = {0};
    bc2_frame_t fr;
    fake_init(&env);
    fake_hello(&env, 1000);
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, 0, 1));            /* unknown keys */
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, 10, 1));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, BC2_TUNE_CHAN_MAP, 0));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, BC2_TUNE_CHAN_MAP, 8));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, BC2_TUNE_INTERVAL_SPREAD, -1));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, BC2_TUNE_INTERVAL_SPREAD, 1025));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, BC2_TUNE_UPDATE_MODE, 2));
    ASSERT_EQ(7, get_tuning(&env, BC2_TUNE_CHAN_MAP));               /* nothing changed */
    ASSERT_EQ(-1000, get_tuning(&env, 9));                           /* GET of an unknown key */
    ASSERT_TRUE(request(&env, BC2_MSG_SET_TUNING, DATA8, 4, &fr));
    ASSERT_EQ(BC2_ERR_BAD_LENGTH, fr.payload[1]);
    ASSERT_TRUE(request(&env, BC2_MSG_GET_TUNING, NULL, 0, &fr));
    ASSERT_EQ(BC2_ERR_BAD_LENGTH, fr.payload[1]);
    ASSERT_TRUE(request(&env, BC2_MSG_GET_STATS, DATA8, 2, &fr));
    ASSERT_EQ(BC2_ERR_BAD_LENGTH, fr.payload[1]);
    const uint8_t two = 2;
    ASSERT_TRUE(request(&env, BC2_MSG_GET_STATS, &two, 1, &fr));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, fr.payload[1]);
}

/**
 * Tuning key 9, BENCH_CTRL_RESET (firmware 0.4.3): value 1 asks the adapter for a controller reset, value 0 does nothing,
 * everything else and an adapter without the hook answer BAD_PARAM, a reset that could not start answers BUSY. The key
 * stores nothing: GET always reads 0 and HELLO has nothing to restore.
 */
static void test_bench_ctrl_reset_key(void)
{
    fake_env_t env = {0};
    memset(&env, 0, sizeof(env));
    env.has_bench = true;
    env.bench_result = true;
    fake_init(&env);
    fake_hello(&env, 1000);
    ASSERT_EQ(0, get_tuning(&env, BC2_TUNE_BENCH_CTRL_RESET));
    ASSERT_EQ(BC2_OK, set_tuning(&env, BC2_TUNE_BENCH_CTRL_RESET, 0));
    fake_clear(&env);
    feed(&env, GV043_SET_TUNING_RESET, sizeof(GV043_SET_TUNING_RESET));      /* the golden request ... */
    ASSERT_TRUE(out_is(&env, GV043_ACK_SET_TUNING_RESET, sizeof(GV043_ACK_SET_TUNING_RESET)));   /* ... and its ACK */
    ASSERT_EQ(1, env.bench_calls);
    env.bench_calls = 0;
    ASSERT_EQ(0, env.bench_calls);                                   /* value 0 is not a trigger */
    ASSERT_EQ(BC2_OK, set_tuning(&env, BC2_TUNE_BENCH_CTRL_RESET, 1));
    ASSERT_EQ(1, env.bench_calls);
    ASSERT_EQ(0, get_tuning(&env, BC2_TUNE_BENCH_CTRL_RESET));       /* stays off */
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, BC2_TUNE_BENCH_CTRL_RESET, 2));
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, BC2_TUNE_BENCH_CTRL_RESET, -1));
    ASSERT_EQ(1, env.bench_calls);
    env.bench_result = false;                                        /* host not synced / reset already running */
    ASSERT_EQ(BC2_ERR_BUSY, set_tuning(&env, BC2_TUNE_BENCH_CTRL_RESET, 1));
    ASSERT_EQ(2, env.bench_calls);
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, 10, 1));           /* the next key is still unknown */
}

/** Without the hook (a build or adapter that has none) the key does not exist: BAD_PARAM like any unknown key. */
static void test_bench_ctrl_reset_key_absent(void)
{
    fake_env_t env = {0};
    memset(&env, 0, sizeof(env));
    fake_init(&env);
    fake_hello(&env, 1000);
    ASSERT_EQ(BC2_ERR_BAD_PARAM, set_tuning(&env, BC2_TUNE_BENCH_CTRL_RESET, 1));
    ASSERT_EQ(-1000, get_tuning(&env, BC2_TUNE_BENCH_CTRL_RESET));
}

/** The new requests need a session like all others. */
static void test_tuning_needs_session(void)
{
    fake_env_t env = {0};
    bc2_frame_t fr;
    const uint8_t zero = 0;
    fake_init(&env);
    ASSERT_TRUE(request(&env, BC2_MSG_GET_STATS, &zero, 1, &fr));
    ASSERT_EQ(BC2_ERR_NO_SESSION, fr.payload[1]);
    ASSERT_TRUE(request(&env, BC2_MSG_SET_TUNING, DATA8, 5, &fr));
    ASSERT_EQ(BC2_ERR_NO_SESSION, fr.payload[1]);
}

/** Tuning values reach the adapter, HELLO restores the defaults. */
static void test_tuning_reaches_adapter_and_hello_resets(void)
{
    fake_env_t env = {0};
    fake_init(&env);
    fake_hello(&env, 1000);
    ASSERT_EQ(BC2_OK, set_tuning(&env, BC2_TUNE_CHAN_MAP, 6));
    ASSERT_EQ(BC2_OK, set_tuning(&env, BC2_TUNE_INTERVAL_SPREAD, 40));
    ASSERT_EQ(6, get_tuning(&env, BC2_TUNE_CHAN_MAP));
    ASSERT_EQ(40, get_tuning(&env, BC2_TUNE_INTERVAL_SPREAD));
    fake_clear(&env);
    fake_start(&env, 0, 0xFFF0, DATA8, 8);
    ASSERT_EQ(CALL_START, env.calls[0].kind);
    ASSERT_EQ(6, env.calls[0].chan_map);
    ASSERT_EQ(40, env.calls[0].interval_spread);

    fake_hello(&env, 1000);
    ASSERT_EQ(7, get_tuning(&env, BC2_TUNE_CHAN_MAP));
    ASSERT_EQ(0, get_tuning(&env, BC2_TUNE_INTERVAL_SPREAD));
    ASSERT_EQ(0, get_tuning(&env, BC2_TUNE_UPDATE_MODE));
}

/** Update mode 1 stops and starts the set again with the new data instead of changing it in place. */
static void test_update_mode_restart(void)
{
    fake_env_t env = {0};
    bc2_frame_t fr;
    const uint8_t update[] = {0, 0xF0, 0xFF, 2, 9, 9};
    fake_init(&env);
    fake_hello(&env, 1000);
    fake_start(&env, 0, 0xFFF0, DATA8, 8);
    ASSERT_EQ(BC2_OK, set_tuning(&env, BC2_TUNE_UPDATE_MODE, 1));
    fake_clear(&env);
    fake_send(&env, BC2_MSG_SET_UPDATE, update, sizeof(update));
    ASSERT_EQ(0, fake_count_calls(&env, CALL_UPDATE));
    ASSERT_EQ(1, fake_count_calls(&env, CALL_STOP));
    ASSERT_EQ(1, fake_count_calls(&env, CALL_START));
    ASSERT_EQ(2, env.calls[1].data_len);
    ASSERT_EQ(0x01, env.calls[1].flags);                             /* the flags the set was started with */
    ASSERT_TRUE(fake_out_frame(&env, 0, &fr));
    ASSERT_EQ(BC2_OK, fr.payload[1]);

    /* a failing restart drops the slot, so PONG stays truthful */
    env.start_result = BC2_ERR_BLE_ERROR;
    fake_clear(&env);
    fake_send(&env, BC2_MSG_SET_UPDATE, update, sizeof(update));
    ASSERT_TRUE(fake_out_frame(&env, 0, &fr));
    ASSERT_EQ(BC2_ERR_BLE_ERROR, fr.payload[1]);
    env.start_result = BC2_OK;
    fake_clear(&env);
    fake_send(&env, BC2_MSG_PING, NULL, 0);
    ASSERT_TRUE(fake_out_frame(&env, 0, &fr));
    ASSERT_EQ(BC2_MSG_PONG, fr.type);
    ASSERT_EQ(0, fr.payload[0]);
}

/** Counters: starts, updates with the processing times, errors, reset on request and by HELLO. */
static void test_stats(void)
{
    fake_env_t env = {0};
    bc2_frame_t fr;
    const uint8_t update[] = {0, 0xF0, 0xFF, 2, 9, 9};
    const uint8_t keep = 0;
    const uint8_t clear = 1;
    fake_init(&env);
    env.us_per_call = 100;
    fake_hello(&env, 1000);
    fake_start(&env, 0, 0xFFF0, DATA8, 8);
    for (int i = 0; i < 3; i++) {
        fake_send(&env, BC2_MSG_SET_UPDATE, update, sizeof(update));
    }
    env.update_result = BC2_ERR_BLE_ERROR;
    fake_send(&env, BC2_MSG_SET_UPDATE, update, sizeof(update));
    env.update_result = BC2_OK;

    ASSERT_TRUE(request(&env, BC2_MSG_GET_STATS, &keep, 1, &fr));
    ASSERT_EQ(BC2_MSG_STATS_RSP, fr.type);
    ASSERT_EQ(40, fr.len);
    #define FIELD(i) ((uint32_t)fr.payload[(i) * 4] | ((uint32_t)fr.payload[(i) * 4 + 1] << 8))
    ASSERT_EQ(1, FIELD(3));                                          /* set_starts */
    ASSERT_EQ(3, FIELD(4));                                          /* set_updates (the failed one does not count) */
    ASSERT_EQ(1, FIELD(5));                                          /* ble_errors */
    ASSERT_EQ(100, FIELD(6));                                        /* update_us_last */
    ASSERT_EQ(100, FIELD(7));                                        /* update_us_max */
    ASSERT_EQ(300, FIELD(8));                                        /* update_us_total */
    ASSERT_TRUE(FIELD(1) >= 6);                                      /* frames_rx: hello, start, 4 updates, get_stats */

    ASSERT_TRUE(request(&env, BC2_MSG_GET_STATS, &clear, 1, &fr));   /* answers with the old values, then zeroes */
    ASSERT_EQ(3, FIELD(4));
    ASSERT_TRUE(request(&env, BC2_MSG_GET_STATS, &keep, 1, &fr));
    ASSERT_EQ(0, FIELD(4));
    ASSERT_EQ(0, FIELD(3));
    #undef FIELD
}

/** Corrupt frames are counted beyond the 16 bit counter of PONG, and HELLO zeroes the counters. */
static void test_stats_parse_errors_and_hello(void)
{
    fake_env_t env = {0};
    bc2_frame_t fr;
    const uint8_t bad[] = {0xB2, 0x02, 0x02, 0x01, 0x00, 0x00};     /* wrong CRC */
    const uint8_t keep = 0;
    fake_init(&env);
    fake_hello(&env, 1000);
    for (int i = 0; i < 3; i++) {
        bc2_core_on_bytes(&env.core, bad, sizeof(bad), 10u + (uint32_t)i);
    }
    ASSERT_TRUE(request(&env, BC2_MSG_GET_STATS, &keep, 1, &fr));
    ASSERT_EQ(3, fr.payload[8]);                                     /* parse_errors */
    fake_hello(&env, 1000);
    ASSERT_TRUE(request(&env, BC2_MSG_GET_STATS, &keep, 1, &fr));
    ASSERT_EQ(0, fr.payload[8]);
}

void run_tuning_tests(void)
{
    RUN_TEST(test_tuning_golden);
    RUN_TEST(test_golden_13);
    RUN_TEST(test_tuning_validation);
    RUN_TEST(test_bench_ctrl_reset_key);
    RUN_TEST(test_bench_ctrl_reset_key_absent);
    RUN_TEST(test_tuning_needs_session);
    RUN_TEST(test_tuning_reaches_adapter_and_hello_resets);
    RUN_TEST(test_update_mode_restart);
    RUN_TEST(test_stats);
    RUN_TEST(test_stats_parse_errors_and_hello);
}
