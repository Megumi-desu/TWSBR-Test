/*
 * mpu6050.h - minimal MPU6050 / MPU-6500 driver using driver/i2c_master.h
 */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum {
    MPU_CHIP_UNKNOWN = 0,
    MPU_CHIP_MPU6050,   /* WHO_AM_I 0x68 */
    MPU_CHIP_MPU6500,   /* WHO_AM_I 0x70 */
} mpu_chip_t;

/* Scale for gyro +/-500 dps and accel +/-2 g (same for both chips) */
#define MPU6050_ACC_LSB_PER_G       (16384.0f)
#define MPU6050_GYRO_LSB_PER_DPS    (65.5f)

typedef struct {
    int16_t ax, ay, az;
    int16_t temp;
    int16_t gx, gy, gz;
} mpu6050_raw_t;

/* Create the I2C bus and add the MPU6050 device. */
esp_err_t mpu6050_bus_init(void);

/* Raw register access (used by the diagnostic). */
esp_err_t mpu6050_write_reg(uint8_t reg, uint8_t val);
esp_err_t mpu6050_read_regs(uint8_t reg, uint8_t *data, size_t len);

/* Read the WHO_AM_I register (0x75). */
esp_err_t mpu6050_read_who_am_i(uint8_t *who_am_i);

/* Map WHO_AM_I to the chip type. MPU_CHIP_UNKNOWN if not recognised. */
mpu_chip_t mpu6050_chip_from_who_am_i(uint8_t who_am_i);

/* Chip name for the log. */
const char *mpu6050_chip_name(mpu_chip_t chip);

/* PWR_MGMT_1=0x01, SMPLRT_DIV=0, DLPF_CFG=2, gyro +/-500 dps,
 * accel +/-2 g, INT data-ready (50 us pulse, active high, push-pull).
 * MPU-6500 only: ACCEL_CONFIG2=0x02 (accel DLPF 92 Hz). */
esp_err_t mpu6050_configure(mpu_chip_t chip);

/* Convert TEMP_OUT to degrees C with the chip formula.
 *   MPU6050 : raw/340 + 36.53
 *   MPU-6500: raw/333.87 + 21 */
float mpu6050_temp_degc(mpu_chip_t chip, int16_t raw);

/* Burst read of 14 bytes from 0x3B in one transaction. */
esp_err_t mpu6050_read_raw(mpu6050_raw_t *out);

/* Configure the INT GPIO and install the ISR (rising edge). */
esp_err_t mpu6050_int_init(void);

/* Snapshot of the ISR data. Either pointer may be NULL. */
void mpu6050_int_get(int64_t *last_us, uint32_t *count);
