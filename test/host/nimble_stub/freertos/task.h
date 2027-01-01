/**
 * @file task.h
 * @brief Host-test stand-in: vTaskDelay of bc2_ble.c. The host tests are single threaded and simulate time with
 *        nstub_tick(), so a delay does nothing.
 */
#ifndef STUB_FREERTOS_TASK_H
#define STUB_FREERTOS_TASK_H

#define pdMS_TO_TICKS(ms) (ms)
#define vTaskDelay(ticks) ((void)(ticks))

#endif /* STUB_FREERTOS_TASK_H */
