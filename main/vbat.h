/*
 * vbat.h - motor battery voltage (AT8236 VM) via ADC1 on GPIO32
 *
 * ADC oneshot, 6 dB attenuation (about 0.15..1.75 V at the pin), line-fitting
 * calibration from the ESP32 eFuse. Battery voltage = pin voltage x VBAT_DIVIDER_RATIO.
 * Call from one task only (the oneshot driver is not thread-safe).
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

esp_err_t vbat_init(void);

/* One raw ADC reading (0..4095) */
esp_err_t vbat_read_raw(int *raw);

/* raw (may be an average) -> ADC pin voltage [V] */
float vbat_raw_to_pin_v(float raw);

/* raw -> battery voltage [V] */
float vbat_raw_to_bat_v(float raw);

/* true if the eFuse calibration is used, false if VBAT_DEFAULT_VREF_MV is used */
bool vbat_cali_from_efuse(void);
