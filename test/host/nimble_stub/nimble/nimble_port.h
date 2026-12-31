/**
 * @file nimble_port.h
 * @brief Host-test stand-in for nimble_port.h.
 */
#ifndef STUB_NIMBLE_PORT_H
#define STUB_NIMBLE_PORT_H

#include "esp_err.h"

/** Host task event queue stand-in: a FIFO of events, processed in order by the simulated host task. */
struct ble_npl_eventq;
struct ble_npl_event {
    void (*fn)(struct ble_npl_event *ev);
    void *arg;
};
typedef void ble_npl_event_fn(struct ble_npl_event *ev);

void ble_npl_event_init(struct ble_npl_event *ev, ble_npl_event_fn *fn, void *arg);
void *ble_npl_event_get_arg(struct ble_npl_event *ev);
void ble_npl_eventq_put(struct ble_npl_eventq *evq, struct ble_npl_event *ev);
struct ble_npl_eventq *nimble_port_get_dflt_eventq(void);

esp_err_t nimble_port_init(void);
void nimble_port_run(void);

#endif /* STUB_NIMBLE_PORT_H */
