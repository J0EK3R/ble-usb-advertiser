/**
 * @file FreeRTOS.h
 * @brief Host-test stand-in: the critical-section macros of bc2_ble.c. The host tests are single threaded and
 *        call the adapter and the simulated NimBLE host task strictly one after the other, so they do nothing.
 */
#ifndef STUB_FREERTOS_H
#define STUB_FREERTOS_H

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))

#endif /* STUB_FREERTOS_H */
