/*
 * imu_setup.h - MPU6050 initialisation and gyro bias calibration
 *
 * Shared by the IMU, SD and balance tests. Steps:
 *   I2C init, WHO_AM_I check, configuration, temperature check, (gyro diagnostic),
 *   INT ISR, gyro bias calibration (the robot must be still).
 * If any step fails, the function does not return (imu_halt_forever).
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "mpu6050.h"

typedef struct {
    uint8_t    who_am_i;
    mpu_chip_t chip;
    float      bias_gx_dps;     /* information only */
    float      bias_gy_dps;
    float      bias_gz_dps;
} imu_setup_t;

/* Stop here and keep reporting the problem. Motors stay LOW. */
void imu_halt_forever(const char *msg, esp_err_t err, int value);

void imu_setup_run(imu_setup_t *out);
