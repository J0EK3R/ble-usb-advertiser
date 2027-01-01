/**
 * @file esp_timer.h
 * @brief Host-test stand-in: esp_timer_get_time() of bc2_ble.c. The value is the simulated time of nimble_stub.c
 *        (advanced by nstub_tick()), in microseconds.
 */
#ifndef STUB_ESP_TIMER_H
#define STUB_ESP_TIMER_H

#include <stdint.h>

int64_t esp_timer_get_time(void);

#endif /* STUB_ESP_TIMER_H */
