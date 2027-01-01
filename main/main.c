/**
 * @file main.c
 * @brief Firmware entry point: creates the core, wires the hardware ops and starts the tasks.
 *
 * Tasks:
 *   usb  (prio 6) reads USB bytes and feeds bc2_core
 *   core (prio 5) housekeeping every 20 ms (5 ms while the shaper time-shares lanes) or when the GATT or
 *                 BLE adapter queued an event: keep-alive timeout, shaper slots, GATT events and
 *                 deadlines, async set failures, button
 *   tx   (prio 4) in bc2_usb: writes the queued frames to the USB port (may block on the host)
 *   led  (prio 3) 50 ms LED pattern update
 *   NimBLE host task (created by bc2_ble) runs the BLE callbacks and only queues events
 * All bc2_core calls are serialised by s_core_mutex because the core itself is not thread safe.
 * Nothing that blocks on the host (USB writes) runs under that mutex any more: bc2_core only
 * enqueues its frames (bc2_usb_enqueue).
 */
#include <stdbool.h>
#include <stdint.h>

#include "bc2_ble.h"
#include "bc2_core.h"
#include "sdkconfig.h"
#if CONFIG_BC2ADV_ENABLE_GATT
#include "bc2_gatt_nimble.h"
#endif
#include "bc2_led.h"
#include "bc2_usb.h"
#include "board.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

/** Initial wait of the core housekeeping task; afterwards bc2_core_tick_period_ms() decides (20 ms, 5 ms while shaping). */
#define CORE_PERIOD_MS 20
/** Period of the LED task in milliseconds. */
#define LED_PERIOD_MS 50
/** USB read chunk size and wait time. */
#define USB_READ_CHUNK 64
#define USB_READ_WAIT_MS 20

static bc2_core_t s_core;
static SemaphoreHandle_t s_core_mutex;
static TaskHandle_t s_core_task;          /**< woken by the GATT adapter when it queued an event */

/** Milliseconds since boot (wraps after 49 days, all core arithmetic is wrap safe). */
static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ---- bc2_io_ops_t ---- */

/*
 * The core calls these while s_core_mutex is held. They only queue the frame for the TX task and
 * never block, so a host that stops reading cannot delay the keep-alive tick, the button or the
 * safety stop. A full queue drops frames (counted by the queue).
 */
static void io_write(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    bc2_usb_enqueue(data, len, false);
}

/** Scan reports and notifications: refused when the queue is under pressure. */
static bool io_write_droppable(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    return bc2_usb_enqueue(data, len, true);
}

static uint32_t io_now_us(void *ctx)
{
    (void)ctx;
    return (uint32_t)esp_timer_get_time();
}

/** Emergency reset: the only way to be sure that the radio is silent after a failed stop. */
static void io_hard_reset(void *ctx)
{
    (void)ctx;
    esp_restart();
}

/* ---- circuit breaker reset-loop guard ---- */

/** Marks the RTC variables below as valid (RTC_NOINIT memory is random after a power-on). */
#define BREAKER_MAGIC 0xB2C0DE01u
/** The consecutive-reset counter is cleared after this much uptime without another breaker reset. */
#define BREAKER_WINDOW_US (10LL * 60LL * 1000000LL)

static RTC_NOINIT_ATTR uint32_t s_breaker_magic;             /* survives software resets, undefined after power-on */
static RTC_NOINIT_ATTR uint32_t s_breaker_count;             /* consecutive resets requested by the lane circuit breaker */
static RTC_NOINIT_ATTR uint32_t s_boot_count;                /* boots since power-on (valid with the magic above) */
static esp_reset_reason_t s_reset_reason;                    /* why the chip booted, read once at start-up */

/** bc2_io_ops_t.platform_diag: reset reason, boot count and heap for GET_DIAG. */
static void io_platform_diag(void *ctx, bc2_diag_t *out)
{
    (void)ctx;
    out->reset_reason = (uint8_t)s_reset_reason;
    out->boot_count = s_boot_count > 0xFFFFu ? 0xFFFFu : (uint16_t)s_boot_count;
    const uint32_t free_kb = (uint32_t)esp_get_free_heap_size() / 1024u;
    out->heap_free_kb = free_kb > 0xFFFFu ? 0xFFFFu : (uint16_t)free_kb;
    out->heap_min = (uint32_t)esp_get_minimum_free_heap_size();
}

/** bc2_io_ops_t.breaker_resets. */
static uint8_t io_breaker_resets(void *ctx)
{
    (void)ctx;
    return (uint8_t)s_breaker_count;
}

/** bc2_io_ops_t.breaker_note: one more breaker reset is about to happen. */
static void io_breaker_note(void *ctx)
{
    (void)ctx;
    s_breaker_count++;
}

/** Timer callback: the stick ran stable for the whole window, so earlier breaker resets are forgiven. */
static void breaker_window_expired(void *arg)
{
    (void)arg;
    s_breaker_count = 0;
}

/** Validate the RTC counter (cleared on power-on or garbage) and start the forgiving timer. */
static void breaker_guard_init(void)
{
    s_reset_reason = esp_reset_reason();
    if (s_reset_reason == ESP_RST_POWERON || s_breaker_magic != BREAKER_MAGIC) {
        s_breaker_magic = BREAKER_MAGIC;
        s_breaker_count = 0;
        s_boot_count = 0;
    }
    if (s_reset_reason == ESP_RST_BROWNOUT) {
        s_breaker_count = 0;                                 /* a supply dip is not a firmware loop: forgive the breaker */
    }
    s_boot_count++;
    static const esp_timer_create_args_t args = {.callback = breaker_window_expired, .name = "bc2_breaker"};
    esp_timer_handle_t timer;
    if (esp_timer_create(&args, &timer) == ESP_OK) {
        esp_timer_start_once(timer, BREAKER_WINDOW_US);
    }
}

/* ---- tasks ---- */

/** Read USB bytes and let the core parse and execute them. */
static void usb_task(void *param)
{
    (void)param;
    uint8_t buf[USB_READ_CHUNK];
    esp_task_wdt_add(NULL);                                  /* a hang here must reset the chip */
    for (;;) {
        const size_t n = bc2_usb_read(buf, sizeof(buf), USB_READ_WAIT_MS);
        if (n > 0) {
            xSemaphoreTake(s_core_mutex, portMAX_DELAY);
            bc2_core_on_bytes(&s_core, buf, n, now_ms());
            xSemaphoreGive(s_core_mutex);
        }
        esp_task_wdt_reset();
    }
}

/**
 * Debounced button edge detector; returns true once per press. Time based (not per call), because the
 * core task now also runs between its 20 ms ticks when the GATT adapter wakes it.
 */
static bool button_pressed_event(uint32_t t_ms)
{
    static uint32_t low_since_ms;
    static bool low;
    static bool fired;
    if (gpio_get_level(BC2_BOARD_BUTTON_GPIO) == 0) {        /* active low */
        if (!low) {
            low = true;
            low_since_ms = t_ms;
        }
    } else {
        low = false;
        fired = false;
    }
    if (low && !fired && (uint32_t)(t_ms - low_since_ms) >= BC2_BOARD_BUTTON_DEBOUNCE_MS) {
        fired = true;
        return true;
    }
    return false;
}

/** Called by the GATT / BLE adapter (NimBLE host task) after it queued an event or a slot completed: process it right away. */
static void wake_core_task(void)
{
    if (s_core_task != NULL) {
        xTaskNotifyGive(s_core_task);
    }
}

/** Keep-alive supervision, GATT events and deadlines, asynchronous failures and the emergency button. */
static void core_task(void *param)
{
    (void)param;
    esp_task_wdt_add(NULL);
    uint32_t period_ms = CORE_PERIOD_MS;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(period_ms));        /* event wake-up or periodic tick */
        xSemaphoreTake(s_core_mutex, portMAX_DELAY);
        const uint32_t t = now_ms();
        bc2_core_tick(&s_core, t);
        if (button_pressed_event(t)) {
            bc2_core_on_button(&s_core, t);
        }
        period_ms = bc2_core_tick_period_ms(&s_core);               /* 5 ms while the shaper hands lanes over */
        xSemaphoreGive(s_core_mutex);
        esp_task_wdt_reset();
    }
}

/** Show the state of the core on the RGB LED. */
static void led_task(void *param)
{
    (void)param;
    for (;;) {
        xSemaphoreTake(s_core_mutex, portMAX_DELAY);
        const uint32_t t = now_ms();
        const bc2_led_state_t state = bc2_core_led_state(&s_core, t);
        const bool flash = bc2_core_activity_flash(&s_core, t);
        xSemaphoreGive(s_core_mutex);
        bc2_led_show(bc2_led_pattern(state, flash, t));
        vTaskDelay(pdMS_TO_TICKS(LED_PERIOD_MS));
    }
}

/** Configure the button GPIO as input with pull-up. */
static void button_init(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << BC2_BOARD_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&cfg);
}

void app_main(void)
{
    s_core_mutex = xSemaphoreCreateMutex();
    breaker_guard_init();
    bc2_led_init();
    bc2_led_show(bc2_led_pattern(BC2_LED_BOOT, false, 0));   /* white flash while booting */
    button_init();

    bc2_ble_init();
    bc2_ble_set_wake(wake_core_task);                        /* slot completions wake the core task */
    bc2_usb_init();
    const bc2_gatt_ops_t *gatt_ops = NULL;                   /* NULL: build without GATT */
#if CONFIG_BC2ADV_ENABLE_GATT
    if (bc2_gatt_nimble_init(wake_core_task) == ESP_OK) {
        gatt_ops = bc2_gatt_nimble_ops();
    }
#endif
    const bc2_io_ops_t io = {.ctx = NULL, .write = io_write, .write_droppable = io_write_droppable,
                             .now_us = io_now_us, .hard_reset = io_hard_reset,
                             .breaker_resets = io_breaker_resets, .breaker_note = io_breaker_note,
                             .platform_diag = io_platform_diag};
    bc2_core_init(&s_core, bc2_ble_ops(), gatt_ops, &io);
    vTaskDelay(pdMS_TO_TICKS(200));                          /* make the boot flash visible */

    xTaskCreate(usb_task, "bc2_usb", 5120, NULL, 6, NULL);
    xTaskCreate(core_task, "bc2_core", 6144, NULL, 5, &s_core_task);
    xTaskCreate(led_task, "bc2_led", 3072, NULL, 3, NULL);
}
