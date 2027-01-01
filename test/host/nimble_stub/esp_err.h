/**
 * @file esp_err.h
 * @brief Host-test stand-in for ESP-IDF's esp_err.h (only what bc2_ble.h / bc2_ble.c need).
 */
#ifndef STUB_ESP_ERR_H
#define STUB_ESP_ERR_H

typedef int esp_err_t;
#define ESP_OK 0

#endif /* STUB_ESP_ERR_H */
