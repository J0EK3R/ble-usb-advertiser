/**
 * @file esp_rom_sys.h
 * @brief Host-test stand-in: esp_rom_delay_us() of bc2_ble.c. Time is simulated by nstub_tick(), so a busy wait does nothing.
 */
#ifndef STUB_ESP_ROM_SYS_H
#define STUB_ESP_ROM_SYS_H

#define esp_rom_delay_us(us) ((void)(us))

#endif /* STUB_ESP_ROM_SYS_H */
