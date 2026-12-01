/*
 * imu_diag.h - one-shot gyro diagnostic at start-up
 *
 * Added because the gyro read exactly 0 in the first test (WHO_AM_I 0x70).
 * When it finishes, the sensor is set back to the normal configuration.
 */
#pragma once

#include "mpu6050.h"

void imu_gyro_diag(mpu_chip_t chip);
