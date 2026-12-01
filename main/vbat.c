/*
 * vbat.c - see vbat.h
 */
#include "vbat.h"

#include "twsbr_config.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define VBAT_ATTEN      ADC_ATTEN_DB_6
#define VBAT_BITWIDTH   ADC_BITWIDTH_12

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static adc_channel_t s_chan;
static bool s_efuse;

esp_err_t vbat_init(void)
{
    adc_unit_t unit;
    esp_err_t err = adc_oneshot_io_to_channel(PIN_VBAT_ADC, &unit, &s_chan);
    if (err != ESP_OK) {
        return err;
    }
    if (unit != ADC_UNIT_1) {
        return ESP_ERR_INVALID_ARG;     /* ADC2 is not used */
    }

    const adc_oneshot_unit_init_cfg_t ucfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    err = adc_oneshot_new_unit(&ucfg, &s_adc);
    if (err != ESP_OK) {
        return err;
    }

    const adc_oneshot_chan_cfg_t ccfg = {
        .atten = VBAT_ATTEN,
        .bitwidth = VBAT_BITWIDTH,
    };
    err = adc_oneshot_config_channel(s_adc, s_chan, &ccfg);
    if (err != ESP_OK) {
        return err;
    }

    adc_cali_line_fitting_efuse_val_t efuse_val;
    s_efuse = (adc_cali_scheme_line_fitting_check_efuse(&efuse_val) == ESP_OK) &&
              (efuse_val != ADC_CALI_LINE_FITTING_EFUSE_VAL_DEFAULT_VREF);

    const adc_cali_line_fitting_config_t kcfg = {
        .unit_id = ADC_UNIT_1,
        .atten = VBAT_ATTEN,
        .bitwidth = VBAT_BITWIDTH,
        .default_vref = VBAT_DEFAULT_VREF_MV,
    };
    return adc_cali_create_scheme_line_fitting(&kcfg, &s_cali);
}

esp_err_t vbat_read_raw(int *raw)
{
    return adc_oneshot_read(s_adc, s_chan, raw);
}

float vbat_raw_to_pin_v(float raw)
{
    /* The line-fitting curve is linear, so an averaged raw value is converted
     * through the two nearest integer points and interpolated. */
    int r0 = (int)raw;
    if (r0 < 0) {
        r0 = 0;
    } else if (r0 > 4094) {
        r0 = 4094;
    }
    int mv0 = 0;
    int mv1 = 0;
    if (adc_cali_raw_to_voltage(s_cali, r0, &mv0) != ESP_OK ||
        adc_cali_raw_to_voltage(s_cali, r0 + 1, &mv1) != ESP_OK) {
        return 0.0f;
    }
    const float frac = raw - (float)r0;
    return ((float)mv0 + frac * (float)(mv1 - mv0)) * 0.001f;
}

float vbat_raw_to_bat_v(float raw)
{
    return vbat_raw_to_pin_v(raw) * VBAT_DIVIDER_RATIO;
}

bool vbat_cali_from_efuse(void)
{
    return s_efuse;
}
