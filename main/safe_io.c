/*
 * safe_io.c - see safe_io.h
 */
#include "safe_io.h"

#include <stdint.h>

#include "twsbr_config.h"
#include "driver/gpio.h"
#include "esp_err.h"

void safe_outputs_init(void)
{
    const gpio_num_t motor_pins[] = {
        PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2,
    };
    uint64_t motor_mask = 0;
    for (size_t i = 0; i < sizeof(motor_pins) / sizeof(motor_pins[0]); i++) {
        /* Set the level before enabling the output so there is no HIGH glitch */
        gpio_set_level(motor_pins[i], 0);
        motor_mask |= 1ULL << motor_pins[i];
    }
    const gpio_config_t motor_cfg = {
        .pin_bit_mask = motor_mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&motor_cfg));
    for (size_t i = 0; i < sizeof(motor_pins) / sizeof(motor_pins[0]); i++) {
        ESP_ERROR_CHECK(gpio_set_level(motor_pins[i], 0));
    }

    gpio_set_level(PIN_SD_CS, 1);
    const gpio_config_t cs_cfg = {
        .pin_bit_mask = 1ULL << PIN_SD_CS,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cs_cfg));
    ESP_ERROR_CHECK(gpio_set_level(PIN_SD_CS, 1));
}
