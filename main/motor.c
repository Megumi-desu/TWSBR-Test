/*
 * motor.c - see motor.h
 */
#include "motor.h"

#include <math.h>

#include "twsbr_config.h"
#include "driver/ledc.h"

#define MOTOR_LEDC_MODE     LEDC_LOW_SPEED_MODE
#define MOTOR_LEDC_TIMER    LEDC_TIMER_0

typedef struct {
    int gpio_in1;
    int gpio_in2;
    ledc_channel_t ch_in1;
    ledc_channel_t ch_in2;
} motor_hw_t;

static const motor_hw_t s_hw[MOTOR_COUNT] = {
    [MOTOR_L] = { PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, LEDC_CHANNEL_0, LEDC_CHANNEL_1 },
    [MOTOR_R] = { PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, LEDC_CHANNEL_2, LEDC_CHANNEL_3 },
};

static esp_err_t set_duty(ledc_channel_t ch, uint32_t duty)
{
    esp_err_t err = ledc_set_duty(MOTOR_LEDC_MODE, ch, duty);
    if (err == ESP_OK) {
        err = ledc_update_duty(MOTOR_LEDC_MODE, ch);
    }
    return err;
}

/* (1 - u) * MAX, rounded, u in [0, 1] */
static uint32_t off_duty(float u)
{
    const float d = (1.0f - u) * (float)MOTOR_PWM_MAX_DUTY + 0.5f;
    if (d <= 0.0f) {
        return 0U;
    }
    if (d >= (float)MOTOR_PWM_MAX_DUTY) {
        return MOTOR_PWM_MAX_DUTY;
    }
    return (uint32_t)d;
}

static esp_err_t channel_init(int gpio, ledc_channel_t ch)
{
    const ledc_channel_config_t cfg = {
        .gpio_num = gpio,
        .speed_mode = MOTOR_LEDC_MODE,
        .channel = ch,
        .timer_sel = MOTOR_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    return ledc_channel_config(&cfg);
}

esp_err_t motor_init(void)
{
    const ledc_timer_config_t tcfg = {
        .speed_mode = MOTOR_LEDC_MODE,
        .duty_resolution = (ledc_timer_bit_t)MOTOR_PWM_RES_BITS,
        .timer_num = MOTOR_LEDC_TIMER,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&tcfg);
    for (int m = 0; m < MOTOR_COUNT && err == ESP_OK; m++) {
        err = channel_init(s_hw[m].gpio_in1, s_hw[m].ch_in1);
        if (err == ESP_OK) {
            err = channel_init(s_hw[m].gpio_in2, s_hw[m].ch_in2);
        }
    }
    return err;
}

esp_err_t motor_set(motor_side_t side, float u_drv, motor_duty_t *out)
{
    if ((int)side < 0 || side >= MOTOR_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    if (isnan(u_drv)) {
        u_drv = 0.0f;
    }
    if (u_drv > 1.0f) {
        u_drv = 1.0f;
    } else if (u_drv < -1.0f) {
        u_drv = -1.0f;
    }

    motor_duty_t d;
    if (u_drv > 0.0f) {
        d.in1 = MOTOR_PWM_MAX_DUTY;
        d.in2 = off_duty(u_drv);
    } else if (u_drv < 0.0f) {
        d.in1 = off_duty(-u_drv);
        d.in2 = MOTOR_PWM_MAX_DUTY;
    } else {
        d.in1 = 0U;
        d.in2 = 0U;
    }

    const motor_hw_t *hw = &s_hw[side];
    esp_err_t err = set_duty(hw->ch_in1, d.in1);
    if (err == ESP_OK) {
        err = set_duty(hw->ch_in2, d.in2);
    }
    if (err != ESP_OK) {
        /* Last attempt to turn this motor off */
        (void)set_duty(hw->ch_in1, 0U);
        (void)set_duty(hw->ch_in2, 0U);
        d.in1 = 0U;
        d.in2 = 0U;
    }
    if (out != NULL) {
        *out = d;
    }
    return err;
}

esp_err_t motor_stop_all(void)
{
    esp_err_t first = ESP_OK;
    for (int m = 0; m < MOTOR_COUNT; m++) {
        const esp_err_t e1 = set_duty(s_hw[m].ch_in1, 0U);
        const esp_err_t e2 = set_duty(s_hw[m].ch_in2, 0U);
        if (first == ESP_OK) {
            first = (e1 != ESP_OK) ? e1 : e2;
        }
    }
    return first;
}
