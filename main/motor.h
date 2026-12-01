/*
 * motor.h - left and right motors via AT8236, slow-decay PWM (LEDC)
 *
 * u_drv in [-1, 1], DRIVER direction (not robot direction):
 *   u_drv > 0 : IN1 = 1, IN2 = PWM with duty (1 - u_drv)   -> AT8236 "Forward"
 *   u_drv < 0 : IN2 = 1, IN1 = PWM with duty (1 - |u_drv|) -> AT8236 "Reverse"
 *   u_drv = 0 : IN1 = IN2 = 0                              -> glide (motor off)
 * While the PWM is at level 1, both inputs are 1 = brake (slow decay).
 * Robot direction: u_drv = SIGN_MOTOR_x * u_robot (twsbr_config.h).
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

typedef enum {
    MOTOR_L = 0,
    MOTOR_R = 1,
    MOTOR_COUNT
} motor_side_t;

typedef struct {
    uint32_t in1;   /* duty LEDC IN1, 0..MOTOR_PWM_MAX_DUTY */
    uint32_t in2;   /* duty LEDC IN2, 0..MOTOR_PWM_MAX_DUTY */
} motor_duty_t;

/* LEDC timer + 4 channels (left and right IN1/IN2), initial duty 0 (glide).
 * Call after safe_outputs_init(). */
esp_err_t motor_init(void);

/* u_drv is clamped to [-1, 1]. NaN is treated as 0. out may be NULL. */
esp_err_t motor_set(motor_side_t side, float u_drv, motor_duty_t *out);

/* Both motors IN1 = IN2 = 0 (glide) */
esp_err_t motor_stop_all(void);
