/**
 * @file esp_mac.h
 * @brief Host-test stand-in for esp_mac.h: a fixed Bluetooth MAC.
 */
#ifndef STUB_ESP_MAC_H
#define STUB_ESP_MAC_H

#include <stdint.h>

#include "esp_err.h"

#define ESP_MAC_BT 2

/** Fill @p mac with the fixed test address 9C:CC:00:00:00:01. */
esp_err_t esp_read_mac(uint8_t *mac, int type);

#endif /* STUB_ESP_MAC_H */
