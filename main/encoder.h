/*
 * encoder.h - left (E1) and right (E2) encoders via PCNT, quadrature x4
 *
 * Raw counts without sign factors. The driver accumulates PCNT overflows,
 * so the count does not jump at the +-30000 limit.
 * E1 (GPIO34/35) = left, E2 (GPIO36/39) = right, both verified 2026-11-28.
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "motor.h"      /* motor_side_t */

esp_err_t encoder_init(void);
esp_err_t encoder_get(motor_side_t side, int32_t *count);
esp_err_t encoder_clear(motor_side_t side);
