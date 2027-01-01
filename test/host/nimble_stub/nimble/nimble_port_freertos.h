/**
 * @file nimble_port_freertos.h
 * @brief Host-test stand-in for nimble_port_freertos.h (the host task is never started, tests call the
 *        simulated host through nimble_stub.h).
 */
#ifndef STUB_NIMBLE_PORT_FREERTOS_H
#define STUB_NIMBLE_PORT_FREERTOS_H

void nimble_port_freertos_init(void (*host_task)(void *));
void nimble_port_freertos_deinit(void);

#endif /* STUB_NIMBLE_PORT_FREERTOS_H */
