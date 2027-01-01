/**
 * @file host/ble_hs.h
 * @brief Host-test stand-in for the NimBLE host API used by components/bc2_ble/bc2_ble.c.
 *
 * Only the declarations the adapter needs. The behaviour behind them is the model in nimble_stub.c, written
 * from the sources of ESP-IDF 5.5.6 (components/bt/host/nimble/nimble/nimble/host/src/ble_gap.c).
 */
#ifndef STUB_BLE_HS_H
#define STUB_BLE_HS_H

#include <stdbool.h>
#include <stdint.h>

/* ---- return codes (values of ble_hs.h) ---- */
#define BLE_HS_EALREADY 2
#define BLE_HS_EINVAL 3
#define BLE_HS_ENOENT 5
#define BLE_HS_ENOMEM 6
#define BLE_HS_ECONTROLLER 12
#define BLE_HS_ENOMEM_EVT 20
#define BLE_HS_ENOTSYNCED 22
#define BLE_ERR_MEM_CAPACITY 0x07
#define BLE_HS_ETIMEOUT 13
#define BLE_HS_EBUSY 15
#define BLE_HS_EDISABLED 30
#define BLE_HS_ERR_HCI_BASE 0x200
#define BLE_HS_HCI_ERR(x) ((x) ? BLE_HS_ERR_HCI_BASE + (x) : 0)

/* ---- constants ---- */
#define BLE_ADDR_RANDOM 0x01
#define BLE_OWN_ADDR_RANDOM 0x01
#define BLE_HCI_LE_PHY_1M 1
#define BLE_ERR_REM_USER_CONN_TERM 0x13
#define BLE_GAP_EVENT_CONNECT 0
#define BLE_GAP_EVENT_DISCONNECT 1
#define BLE_GAP_EVENT_ADV_COMPLETE 9

typedef struct {
    uint8_t type;
    uint8_t val[6];
} ble_addr_t;

struct ble_gap_ext_adv_params {
    unsigned connectable : 1;
    unsigned scannable : 1;
    unsigned legacy_pdu : 1;
    uint8_t own_addr_type;
    uint8_t channel_map;
    uint8_t primary_phy;
    uint8_t secondary_phy;
    int8_t tx_power;
    uint32_t itvl_min;
    uint32_t itvl_max;
};

/** The part of struct ble_gap_event the adapter reads. */
struct ble_gap_event {
    uint8_t type;
    struct {
        int status;
        uint16_t conn_handle;
    } connect;
    struct {
        int reason;
        uint8_t instance;
    } adv_complete;
};

typedef int ble_gap_event_fn(struct ble_gap_event *event, void *arg);

struct ble_hs_cfg_s {
    void (*sync_cb)(void);
};
extern struct ble_hs_cfg_s ble_hs_cfg;

/* ---- mbuf pool (os_mbuf.h) ---- */
struct os_mbuf;
struct os_mbuf *os_msys_get_pkthdr(uint16_t dsize, uint16_t user_hdr_len);
int os_mbuf_append(struct os_mbuf *m, const void *data, uint16_t len);
int os_mbuf_free_chain(struct os_mbuf *m);
int os_msys_num_free(void);

/* ---- GAP (ble_gap.h) ---- */
int ble_gap_ext_adv_configure(uint8_t instance, const struct ble_gap_ext_adv_params *params,
                              int8_t *selected_tx_power, ble_gap_event_fn *cb, void *cb_arg);
int ble_gap_ext_adv_set_addr(uint8_t instance, const ble_addr_t *addr);
int ble_gap_ext_adv_set_data(uint8_t instance, struct os_mbuf *data);
int ble_gap_ext_adv_rsp_set_data(uint8_t instance, struct os_mbuf *data);
int ble_gap_ext_adv_start(uint8_t instance, int duration, int max_events);
int ble_gap_ext_adv_stop(uint8_t instance);
int ble_gap_ext_adv_remove(uint8_t instance);
void ble_hs_sched_reset(int reason);
int ble_gap_ext_adv_active(uint8_t instance);
int ble_gap_terminate(uint16_t conn_handle, uint8_t hci_reason);

#endif /* STUB_BLE_HS_H */
