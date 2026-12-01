/*
 * encoder.c - see encoder.h
 *
 * Two PCNT channels per encoder as in the ESP-IDF rotary_encoder example: every
 * A and B edge is counted (x4), direction comes from the level of the other channel.
 * GPIO34-39 have no internal pull-up; the encoder outputs are 3.3 V push-pull.
 */
#include "encoder.h"

#include <stddef.h>

#include "twsbr_config.h"
#include "driver/pulse_cnt.h"

#define ENC_PCNT_LIMIT      30000

static const int s_pin_a[MOTOR_COUNT] = { [MOTOR_L] = PIN_ENC1_A, [MOTOR_R] = PIN_ENC2_A };
static const int s_pin_b[MOTOR_COUNT] = { [MOTOR_L] = PIN_ENC1_B, [MOTOR_R] = PIN_ENC2_B };

static pcnt_unit_handle_t s_unit[MOTOR_COUNT];

static esp_err_t unit_init(motor_side_t side)
{
    const pcnt_unit_config_t ucfg = {
        .low_limit = -ENC_PCNT_LIMIT,
        .high_limit = ENC_PCNT_LIMIT,
        .flags.accum_count = 1,
    };
    pcnt_unit_handle_t unit = NULL;
    esp_err_t err = pcnt_new_unit(&ucfg, &unit);
    if (err != ESP_OK) {
        return err;
    }
    s_unit[side] = unit;

    const pcnt_glitch_filter_config_t fcfg = { .max_glitch_ns = ENC_GLITCH_NS };
    err = pcnt_unit_set_glitch_filter(unit, &fcfg);

    const pcnt_chan_config_t a_cfg = {
        .edge_gpio_num = s_pin_a[side],
        .level_gpio_num = s_pin_b[side],
    };
    const pcnt_chan_config_t b_cfg = {
        .edge_gpio_num = s_pin_b[side],
        .level_gpio_num = s_pin_a[side],
    };
    pcnt_channel_handle_t ch_a = NULL;
    pcnt_channel_handle_t ch_b = NULL;
    if (err == ESP_OK) {
        err = pcnt_new_channel(unit, &a_cfg, &ch_a);
    }
    if (err == ESP_OK) {
        err = pcnt_new_channel(unit, &b_cfg, &ch_b);
    }
    if (err == ESP_OK) {
        err = pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                           PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    }
    if (err == ESP_OK) {
        err = pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                            PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    }
    if (err == ESP_OK) {
        err = pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                           PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    }
    if (err == ESP_OK) {
        err = pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                            PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    }
    /* accum_count needs watch points at both limits */
    if (err == ESP_OK) {
        err = pcnt_unit_add_watch_point(unit, -ENC_PCNT_LIMIT);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_add_watch_point(unit, ENC_PCNT_LIMIT);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_enable(unit);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_clear_count(unit);
    }
    if (err == ESP_OK) {
        err = pcnt_unit_start(unit);
    }
    return err;
}

esp_err_t encoder_init(void)
{
    esp_err_t err = unit_init(MOTOR_L);
    if (err == ESP_OK) {
        err = unit_init(MOTOR_R);
    }
    return err;
}

esp_err_t encoder_get(motor_side_t side, int32_t *count)
{
    if ((int)side < 0 || side >= MOTOR_COUNT || s_unit[side] == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    int v = 0;
    const esp_err_t err = pcnt_unit_get_count(s_unit[side], &v);
    if (err == ESP_OK) {
        *count = (int32_t)v;
    }
    return err;
}

esp_err_t encoder_clear(motor_side_t side)
{
    if ((int)side < 0 || side >= MOTOR_COUNT || s_unit[side] == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return pcnt_unit_clear_count(s_unit[side]);
}
