/*
 * imu_setup.c - see imu_setup.h
 */
#include "imu_setup.h"

#include <stdbool.h>
#include <stddef.h>

#include "twsbr_config.h"
#include "imu_diag.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "imu_setup";

/* Stop here and keep reporting the problem. Motors stay LOW. */
void imu_halt_forever(const char *msg, esp_err_t err, int value)
{
    for (;;) {
        ESP_LOGE(TAG, "HALTED: %s (err=%s, value=0x%02X)", msg, esp_err_to_name(err), value);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ------------------------------------------------------------------ */

/* Extra evidence of the chip identity: TEMP_OUT converted with both formulas.
 * The right formula gives a sensible temperature (room temperature + a few degrees). */
static void check_temperature(mpu_chip_t chip)
{
    mpu6050_raw_t raw;
    const esp_err_t err = mpu6050_read_raw(&raw);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Temperature check: read failed (%s)", esp_err_to_name(err));
        return;
    }
    const float t_6050 = mpu6050_temp_degc(MPU_CHIP_MPU6050, raw.temp);
    const float t_6500 = mpu6050_temp_degc(MPU_CHIP_MPU6500, raw.temp);
    ESP_LOGI(TAG, "Temperature check: TEMP_OUT raw = %d", (int)raw.temp);
    ESP_LOGI(TAG, "  MPU6050 formula  (raw/340 + 36.53)  = %.2f C%s",
             (double)t_6050, (chip == MPU_CHIP_MPU6050) ? "  <- used" : "");
    ESP_LOGI(TAG, "  MPU-6500 formula (raw/333.87 + 21)  = %.2f C%s",
             (double)t_6500, (chip == MPU_CHIP_MPU6500) ? "  <- used" : "");
}

/* ------------------------------------------------------------------ */

typedef struct {
    int16_t min, max;
} range16_t;

static inline void range_add(range16_t *r, int16_t v)
{
    if (v < r->min) {
        r->min = v;
    }
    if (v > r->max) {
        r->max = v;
    }
}

static inline float range_span(const range16_t *r)
{
    return (float)((int32_t)r->max - (int32_t)r->min);
}

/* One calibration attempt. true if the robot was still and there was no I2C error. */
static bool calibrate_gyro_once(imu_setup_t *out)
{
    int32_t sum_gx = 0, sum_gy = 0, sum_gz = 0;
    range16_t r[6];
    for (size_t i = 0; i < 6; i++) {
        r[i].min = INT16_MAX;
        r[i].max = INT16_MIN;
    }

    TickType_t last_wake = xTaskGetTickCount();
    for (int n = 0; n < CAL_N_SAMPLES; n++) {
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CAL_PERIOD_MS));
        mpu6050_raw_t raw;
        const esp_err_t err = mpu6050_read_raw(&raw);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Calibration: I2C error at sample %d (%s)", n, esp_err_to_name(err));
            return false;
        }
        sum_gx += raw.gx;
        sum_gy += raw.gy;
        sum_gz += raw.gz;
        range_add(&r[0], raw.ax);
        range_add(&r[1], raw.ay);
        range_add(&r[2], raw.az);
        range_add(&r[3], raw.gx);
        range_add(&r[4], raw.gy);
        range_add(&r[5], raw.gz);
    }

    const float span_ax = range_span(&r[0]) / MPU6050_ACC_LSB_PER_G;
    const float span_ay = range_span(&r[1]) / MPU6050_ACC_LSB_PER_G;
    const float span_az = range_span(&r[2]) / MPU6050_ACC_LSB_PER_G;
    const float span_gx = range_span(&r[3]) / MPU6050_GYRO_LSB_PER_DPS;
    const float span_gy = range_span(&r[4]) / MPU6050_GYRO_LSB_PER_DPS;
    const float span_gz = range_span(&r[5]) / MPU6050_GYRO_LSB_PER_DPS;

    ESP_LOGI(TAG, "Accel range [g]: x=%.4f y=%.4f z=%.4f (limit %.3f)",
             (double)span_ax, (double)span_ay, (double)span_az, (double)CAL_ACC_RANGE_MAX_G);
    ESP_LOGI(TAG, "Gyro range [dps]: x=%.3f y=%.3f z=%.3f (limit %.3f)",
             (double)span_gx, (double)span_gy, (double)span_gz, (double)CAL_GYRO_RANGE_MAX_DPS);

    const bool moving =
        (span_ax > CAL_ACC_RANGE_MAX_G) || (span_ay > CAL_ACC_RANGE_MAX_G) ||
        (span_az > CAL_ACC_RANGE_MAX_G) ||
        (span_gx > CAL_GYRO_RANGE_MAX_DPS) || (span_gy > CAL_GYRO_RANGE_MAX_DPS) ||
        (span_gz > CAL_GYRO_RANGE_MAX_DPS);
    if (moving) {
        ESP_LOGW(TAG, "Calibration rejected: robot moved. Retrying.");
        return false;
    }

    const float n_samples = (float)CAL_N_SAMPLES;
    out->bias_gx_dps = ((float)sum_gx / n_samples) / MPU6050_GYRO_LSB_PER_DPS;
    out->bias_gy_dps = ((float)sum_gy / n_samples) / MPU6050_GYRO_LSB_PER_DPS;
    out->bias_gz_dps = ((float)sum_gz / n_samples) / MPU6050_GYRO_LSB_PER_DPS;
    ESP_LOGI(TAG, "Gyro bias [dps]: gx=%.4f gy=%.4f gz=%.4f (gx for information only)",
             (double)out->bias_gx_dps, (double)out->bias_gy_dps, (double)out->bias_gz_dps);
    return true;
}

static void calibrate_gyro(imu_setup_t *out)
{
    ESP_LOGI(TAG, "Gyro bias calibration: %d samples. Keep the robot STILL.", CAL_N_SAMPLES);
    int attempt = 1;
    while (!calibrate_gyro_once(out)) {
        attempt++;
        vTaskDelay(pdMS_TO_TICKS(CAL_RETRY_DELAY_MS));
        ESP_LOGI(TAG, "Calibration attempt %d", attempt);
    }
    ESP_LOGI(TAG, "Calibration done (attempt %d)", attempt);
}

/* ------------------------------------------------------------------ */

void imu_setup_run(imu_setup_t *out)
{
    esp_err_t err = mpu6050_bus_init();
    if (err != ESP_OK) {
        imu_halt_forever("I2C bus init failed", err, 0);
    }

    uint8_t who = 0;
    err = mpu6050_read_who_am_i(&who);
    if (err != ESP_OK) {
        imu_halt_forever("WHO_AM_I read failed (check SDA/SCL wiring, address 0x68)", err, 0);
    }
    const mpu_chip_t chip = mpu6050_chip_from_who_am_i(who);
    out->who_am_i = who;
    out->chip = chip;
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X -> %s (accepted: 0x%02X MPU6050, 0x%02X MPU-6500)",
             who, mpu6050_chip_name(chip), MPU_WHO_AM_I_MPU6050, MPU_WHO_AM_I_MPU6500);
    if (chip == MPU_CHIP_UNKNOWN) {
        imu_halt_forever("WHO_AM_I not recognised", ESP_ERR_INVALID_RESPONSE, who);
    }

    err = mpu6050_configure(chip);
    if (err != ESP_OK) {
        imu_halt_forever("sensor configuration failed", err, 0);
    }
    check_temperature(chip);
#if IMU_RUN_GYRO_DIAG
    imu_gyro_diag(chip);   /* ends by restoring the normal configuration */
#endif
    err = mpu6050_int_init();
    if (err != ESP_OK) {
        imu_halt_forever("INT GPIO13 init failed", err, 0);
    }
    ESP_LOGI(TAG, "%s: SMPLRT_DIV=0, DLPF_CFG=2%s, +/-500 dps, +/-2 g, INT data-ready",
             mpu6050_chip_name(chip), (chip == MPU_CHIP_MPU6500) ? ", ACCEL_CONFIG2=0x02" : "");

    /* Gyro bias */
    calibrate_gyro(out);
}
