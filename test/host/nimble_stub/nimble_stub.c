/**
 * @file nimble_stub.c
 * @brief Simulated NimBLE host + controller for the host tests of components/bc2_ble/bc2_ble.c.
 *
 * See nimble_stub.h for the modelled rules. Every deviation from the real stack would make the tests lie, so
 * each function names the ble_gap.c function it mirrors.
 */
#include <stdlib.h>
#include <string.h>

#include "esp_mac.h"
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nimble_stub.h"

#define INSTANCES 5            /* 1 + CONFIG_BT_NIMBLE_MAX_EXT_ADV_INSTANCES */
#define POOL_SIZE 24           /* CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT of the stick */
#define QUEUE_MAX 256
#define HCI_CMD_DISALLOWED 0x0C
#define EVENT_MS 22            /* mean duration of one advertising event of a 20 ms lane incl. advDelay */

struct os_mbuf {
    uint8_t data[64];
    uint16_t len;
};

/** One NimBLE advertising instance as the host (ble_gap_slave[]) and the controller see it. */
typedef struct {
    bool configured;           /* host: ble_gap_slave[i].configured */
    bool op_adv;               /* host: ble_gap_slave[i].op == BLE_GAP_OP_S_ADV */
    bool scannable;
    ble_gap_event_fn *cb;
    void *cb_arg;
    bool ctrl_on;              /* controller: set is enabled */
    int32_t ms_left;           /* controller: time until the event limit is reached, -1 = unlimited */
} inst_t;

/** A termination event travelling from the controller to the host task. */
typedef struct {
    uint8_t lane;
    struct ble_npl_event *marker;   /* != NULL: not a termination but an npl event the adapter queued */
    uint32_t due_ms;
} event_t;

static struct {
    inst_t inst[INSTANCES];
    event_t queue[QUEUE_MAX];
    int queue_len;
    uint32_t now_ms;
    uint32_t rng;
    uint32_t delay_min, delay_max;
    int pool_free, pool_min;
    int fail_count[NSTUB_FN_COUNT];
    int fail_rc[NSTUB_FN_COUNT];
    int poison_lane, poison_rc;
    int chip_resets;
    int host_resets;
    bool terminate_during_stop;
    uint32_t sync_delay;       /* ms until the sync after ble_hs_sched_reset(), 0 = synchronous */
    bool sync_pending;         /* a controller reset waits for its sync */
    uint32_t sync_due_ms;
} g;

struct ble_hs_cfg_s ble_hs_cfg;

/** xorshift32, deterministic for a given seed. */
static uint32_t rnd(void)
{
    g.rng ^= g.rng << 13;
    g.rng ^= g.rng >> 17;
    g.rng ^= g.rng << 5;
    return g.rng;
}

static void clear_chip(void)
{
    memset(g.inst, 0, sizeof(g.inst));
    g.queue_len = 0;
    memset(g.fail_count, 0, sizeof(g.fail_count));
    g.poison_lane = -1;
}

void nstub_reset(uint32_t seed)
{
    clear_chip();
    g.now_ms = 0;
    g.rng = seed == 0 ? 1u : seed;
    g.delay_min = g.delay_max = 0;
    g.pool_free = g.pool_min = POOL_SIZE;
    g.chip_resets = 0;
    g.host_resets = 0;
    g.sync_delay = 0;
    g.sync_pending = false;
}

void nstub_sync(void)
{
    g.sync_pending = false;
    if (ble_hs_cfg.sync_cb != NULL) {
        ble_hs_cfg.sync_cb();
    }
}

void nstub_set_event_delay(uint32_t min_ms, uint32_t max_ms)
{
    g.delay_min = min_ms;
    g.delay_max = max_ms < min_ms ? min_ms : max_ms;
}

void nstub_fail_next(nstub_fn_t fn, int count, int rc)
{
    g.fail_count[fn] = count;
    g.fail_rc[fn] = rc;
}

void nstub_poison_lane(int lane, int rc)
{
    g.poison_lane = lane;
    g.poison_rc = rc;
}

void nstub_terminate_during_stop(bool on) { g.terminate_during_stop = on; }

void nstub_chip_reset(void)
{
    clear_chip();
    g.chip_resets++;
    g.pool_free = POOL_SIZE;
}

/** The host resets the controller (HCI Reset): instances, queued events and injected faults are gone, then it syncs again. */
void ble_hs_sched_reset(int reason)
{
    (void)reason;
    clear_chip();
    g.host_resets++;
    if (g.sync_delay == 0) {
        nstub_sync();
        return;
    }
    g.sync_pending = true;                              /* the host task is still busy with HCI Reset + sync */
    g.sync_due_ms = g.sync_delay == UINT32_MAX ? 0 : g.now_ms + g.sync_delay;
}

void nstub_set_sync_delay(uint32_t ms) { g.sync_delay = ms; }
bool nstub_sync_pending(void) { return g.sync_pending; }
uint32_t nstub_now_ms(void) { return g.now_ms; }

int nstub_host_resets(void) { return g.host_resets; }
int nstub_chip_resets(void) { return g.chip_resets; }
bool nstub_host_active(uint8_t lane) { return g.inst[lane].op_adv; }
bool nstub_ctrl_on(uint8_t lane) { return g.inst[lane].ctrl_on; }
int nstub_pending_events(void) { return g.queue_len; }
int nstub_mbuf_free(void) { return g.pool_free; }
int nstub_mbuf_free_min(void) { return g.pool_min; }

/** True (and consumes one charge) if the next call of @p fn is told to fail; the code is stored in @p rc. */
static bool injected(nstub_fn_t fn, int *rc)
{
    if (g.fail_count[fn] > 0) {
        g.fail_count[fn]--;
        *rc = g.fail_rc[fn];
        return true;
    }
    return false;
}

/** The controller ended a limited run: queue the event for the host task. */
static void controller_terminated(uint8_t lane)
{
    g.inst[lane].ctrl_on = false;
    g.inst[lane].ms_left = -1;
    if (g.queue_len < QUEUE_MAX) {
        const uint32_t span = g.delay_max - g.delay_min + 1u;
        g.queue[g.queue_len].lane = lane;
        uint32_t due = g.now_ms + g.delay_min + (span > 1u ? rnd() % span : 0u);
        if (g.queue_len > 0 && (int32_t)(due - g.queue[g.queue_len - 1].due_ms) < 0) {
            due = g.queue[g.queue_len - 1].due_ms;      /* the host task processes events in arrival order */
        }
        g.queue[g.queue_len].due_ms = due;
        g.queue[g.queue_len].marker = NULL;
        g.queue_len++;
    }
}

/**
 * The host task processes one queued event: ble_gap_rx_adv_set_terminated() -> ble_gap_adv_finished() ->
 * ble_gap_slave_extract_cb(), which clears `op` UNCONDITIONALLY (even if the instance runs again meanwhile),
 * then calls the instance callback if there still is one (remove() wipes it).
 */
static void deliver(uint8_t lane)
{
    inst_t *in = &g.inst[lane];
    ble_gap_event_fn *cb = in->cb;
    void *arg = in->cb_arg;
    in->op_adv = false;
    if (cb != NULL) {
        struct ble_gap_event ev;
        memset(&ev, 0, sizeof(ev));
        ev.type = BLE_GAP_EVENT_ADV_COMPLETE;
        ev.adv_complete.reason = BLE_HS_ETIMEOUT;
        ev.adv_complete.instance = lane;
        cb(&ev, arg);
    }
}

void nstub_tick(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t++) {
        g.now_ms++;
        if (g.sync_pending && g.sync_delay != UINT32_MAX && (int32_t)(g.now_ms - g.sync_due_ms) >= 0) {
            nstub_sync();                              /* the host task finished the reset */
        }
        for (uint8_t i = 0; i < INSTANCES; i++) {
            if (g.inst[i].ctrl_on && g.inst[i].ms_left > 0 && --g.inst[i].ms_left == 0) {
                controller_terminated(i);
            }
        }
        while (g.queue_len > 0 && (int32_t)(g.now_ms - g.queue[0].due_ms) >= 0) {   /* FIFO: head first */
            const event_t head = g.queue[0];
            memmove(&g.queue[0], &g.queue[1], (size_t)(g.queue_len - 1) * sizeof(event_t));
            g.queue_len--;
            if (head.marker != NULL) {
                head.marker->fn(head.marker);
            } else {
                deliver(head.lane);
            }
        }
    }
}

/* ---- os_mbuf ---- */

struct os_mbuf *os_msys_get_pkthdr(uint16_t dsize, uint16_t user_hdr_len)
{
    (void)dsize;
    (void)user_hdr_len;
    if (g.pool_free == 0) {
        return NULL;
    }
    g.pool_free--;
    if (g.pool_free < g.pool_min) {
        g.pool_min = g.pool_free;
    }
    return calloc(1, sizeof(struct os_mbuf));
}

int os_mbuf_append(struct os_mbuf *m, const void *data, uint16_t len)
{
    if (m->len + len > sizeof(m->data)) {
        return -1;
    }
    memcpy(&m->data[m->len], data, len);
    m->len = (uint16_t)(m->len + len);
    return 0;
}

int os_mbuf_free_chain(struct os_mbuf *m)
{
    if (m != NULL) {
        free(m);
        g.pool_free++;
    }
    return 0;
}

int os_msys_num_free(void) { return g.pool_free; }

/* ---- GAP ---- */

int ble_gap_ext_adv_configure(uint8_t instance, const struct ble_gap_ext_adv_params *params,
                              int8_t *selected_tx_power, ble_gap_event_fn *cb, void *cb_arg)
{
    int rc;
    if (g.sync_pending) {
        return BLE_HS_ENOTSYNCED;
    }
    if (instance >= INSTANCES) {
        return BLE_HS_EINVAL;
    }
    if (g.inst[instance].op_adv) {
        return BLE_HS_EBUSY;                             /* ble_gap_adv_active_instance() */
    }
    if (injected(NSTUB_FN_CONFIGURE, &rc)) {
        return rc;
    }
    if (g.inst[instance].ctrl_on) {
        return BLE_HS_HCI_ERR(HCI_CMD_DISALLOWED);      /* LE Set Extended Advertising Parameters while enabled */
    }
    g.inst[instance].configured = true;
    g.inst[instance].scannable = params->scannable;
    g.inst[instance].cb = cb;
    g.inst[instance].cb_arg = cb_arg;
    *selected_tx_power = 9;
    return 0;
}

int ble_gap_ext_adv_set_addr(uint8_t instance, const ble_addr_t *addr)
{
    int rc;
    (void)addr;
    if (g.sync_pending) {
        return BLE_HS_ENOTSYNCED;
    }
    if (instance >= INSTANCES) {
        return BLE_HS_EINVAL;
    }
    if (injected(NSTUB_FN_SET_ADDR, &rc)) {
        return rc;
    }
    return 0;
}

/** Common part of set_data / rsp_set_data: the mbuf is freed on every path (os_mbuf_free_chain at `done:`). */
static int set_data_common(uint8_t instance, struct os_mbuf *data, nstub_fn_t fn, bool need_scannable)
{
    int rc = 0;
    if (g.sync_pending) {
        rc = BLE_HS_ENOTSYNCED;
    } else if (instance >= INSTANCES) {
        rc = BLE_HS_EINVAL;
    } else if (injected(fn, &rc)) {
        /* controller error */
    } else if ((fn == NSTUB_FN_SET_DATA && data == NULL) || !g.inst[instance].configured ||
               (need_scannable && !g.inst[instance].scannable)) {
        rc = BLE_HS_EINVAL;
    }
    os_mbuf_free_chain(data);
    return rc;
}

int ble_gap_ext_adv_set_data(uint8_t instance, struct os_mbuf *data)
{
    return set_data_common(instance, data, NSTUB_FN_SET_DATA, false);
}

int ble_gap_ext_adv_rsp_set_data(uint8_t instance, struct os_mbuf *data)
{
    return set_data_common(instance, data, NSTUB_FN_RSP_SET_DATA, true);
}

int ble_gap_ext_adv_start(uint8_t instance, int duration, int max_events)
{
    int rc;
    (void)duration;
    if (g.sync_pending) {
        return BLE_HS_ENOTSYNCED;
    }
    if (instance >= INSTANCES || max_events < 0 || max_events > 0xFF) {
        return BLE_HS_EINVAL;
    }
    if (!g.inst[instance].configured) {
        return BLE_HS_EINVAL;
    }
    if (injected(NSTUB_FN_START, &rc)) {
        return rc;
    }
    if (g.poison_lane == instance) {
        return g.poison_rc;
    }
    /* an already enabled instance is simply enabled again: the controller restarts its event counter */
    g.inst[instance].ctrl_on = true;
    g.inst[instance].op_adv = true;
    g.inst[instance].ms_left = max_events > 0 ? (int32_t)(max_events * EVENT_MS + (int)(rnd() % 8u)) : -1;
    return 0;
}

int ble_gap_ext_adv_stop(uint8_t instance)
{
    int rc;
    if (g.sync_pending) {
        return BLE_HS_ENOTSYNCED;
    }
    if (instance >= INSTANCES || !g.inst[instance].configured) {
        return BLE_HS_EINVAL;
    }
    if (!g.inst[instance].op_adv) {
        return BLE_HS_EALREADY;                          /* the host believes it is not advertising: no HCI command */
    }
    if (injected(NSTUB_FN_STOP, &rc)) {
        return rc;
    }
    if (g.terminate_during_stop && g.inst[instance].ctrl_on && g.inst[instance].ms_left > 0) {
        controller_terminated(instance);                 /* the run ends while the stop request is in flight */
    }
    g.inst[instance].ctrl_on = false;
    g.inst[instance].ms_left = -1;
    g.inst[instance].op_adv = false;
    return 0;
}

int ble_gap_ext_adv_remove(uint8_t instance)
{
    int rc;
    if (g.sync_pending) {
        return BLE_HS_ENOTSYNCED;
    }
    if (instance >= INSTANCES) {
        return BLE_HS_EINVAL;
    }
    if (!g.inst[instance].configured) {
        return BLE_HS_EALREADY;
    }
    if (g.inst[instance].op_adv) {
        return BLE_HS_EBUSY;
    }
    if (injected(NSTUB_FN_REMOVE, &rc)) {
        return rc;
    }
    if (g.inst[instance].ctrl_on) {
        return BLE_HS_HCI_ERR(HCI_CMD_DISALLOWED);      /* LE Remove Advertising Set while enabled */
    }
    memset(&g.inst[instance], 0, sizeof(g.inst[instance]));   /* also wipes the callback */
    g.inst[instance].ms_left = -1;
    return 0;
}

int ble_gap_ext_adv_active(uint8_t instance)
{
    return instance < INSTANCES && g.inst[instance].op_adv;
}

int ble_gap_terminate(uint16_t conn_handle, uint8_t hci_reason)
{
    (void)conn_handle;
    (void)hci_reason;
    return 0;
}

/* ---- host task event queue (nimble_npl) ---- */

void ble_npl_event_init(struct ble_npl_event *ev, ble_npl_event_fn *fn, void *arg)
{
    ev->fn = fn;
    ev->arg = arg;
}

void *ble_npl_event_get_arg(struct ble_npl_event *ev) { return ev->arg; }

/** Append an event behind everything that is queued; it is processed as soon as the host task reaches it. */
void ble_npl_eventq_put(struct ble_npl_eventq *evq, struct ble_npl_event *ev)
{
    (void)evq;
    if (g.queue_len >= QUEUE_MAX) {
        return;
    }
    uint32_t due = g.now_ms;
    if (g.queue_len > 0 && (int32_t)(due - g.queue[g.queue_len - 1].due_ms) < 0) {
        due = g.queue[g.queue_len - 1].due_ms;          /* FIFO: never overtakes an event that is still in flight */
    }
    g.queue[g.queue_len].lane = 0;
    g.queue[g.queue_len].marker = ev;
    g.queue[g.queue_len].due_ms = due;
    g.queue_len++;
}

struct ble_npl_eventq *nimble_port_get_dflt_eventq(void) { return NULL; }

/* ---- port / platform glue ---- */

esp_err_t esp_read_mac(uint8_t *mac, int type)
{
    static const uint8_t addr[6] = {0x9C, 0xCC, 0x00, 0x00, 0x00, 0x01};
    (void)type;
    memcpy(mac, addr, 6);
    return ESP_OK;
}

int64_t esp_timer_get_time(void) { return (int64_t)g.now_ms * 1000; }

esp_err_t nimble_port_init(void) { return ESP_OK; }
void nimble_port_run(void) {}
void nimble_port_freertos_init(void (*host_task)(void *)) { (void)host_task; }
void nimble_port_freertos_deinit(void) {}
