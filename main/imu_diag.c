/*
 * imu_diag.c - gyro diagnostic (see imu_diag.h)
 *
 * Steps:
 *   1. Read back the configuration registers
 *   2. Read the gyro (0x43, 6 bytes) separately from the burst read
 *   3. Internal clock (CLKSEL=0), then read the gyro
 *   4. Self-test of the accel (reference) and the gyro
 *   5. Full reset (H_RESET + SIGNAL_PATH_RESET), reconfigure, read the gyro
 */
#include "imu_diag.h"

#include <stdbool.h>
#include <stdint.h>

#include "twsbr_config.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define REG_SMPLRT_DIV          0x19
#define REG_CONFIG              0x1A
#define REG_GYRO_CONFIG         0x1B
#define REG_ACCEL_CONFIG        0x1C
#define REG_ACCEL_CONFIG2       0x1D
#define REG_INT_PIN_CFG         0x37
#define REG_INT_ENABLE          0x38
#define REG_ACCEL_XOUT_H        0x3B
#define REG_GYRO_XOUT_H         0x43
#define REG_SIGNAL_PATH_RESET   0x68
#define REG_USER_CTRL           0x6A
#define REG_PWR_MGMT_1          0x6B
#define REG_PWR_MGMT_2          0x6C

#define ST_SAMPLES              50

static const char *TAG = "gyro_diag";

/* true if any gyro reading was non-zero */
static bool s_gyro_nonzero;

static inline int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static void delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

/* reg, name, expected value (-1 = display only) */
typedef struct {
    uint8_t reg;
    const char *name;
    int expected;
} reg_check_t;

static void readback(const char *label, mpu_chip_t chip)
{
    const reg_check_t regs[] = {
        { REG_SMPLRT_DIV,    "SMPLRT_DIV",    0x00 },
        { REG_CONFIG,        "CONFIG",        0x02 },
        { REG_GYRO_CONFIG,   "GYRO_CONFIG",   0x08 },
        { REG_ACCEL_CONFIG,  "ACCEL_CONFIG",  0x00 },
        { REG_ACCEL_CONFIG2, "ACCEL_CONFIG2", (chip == MPU_CHIP_MPU6500) ? 0x02 : -1 },
        { REG_INT_PIN_CFG,   "INT_PIN_CFG",   0x00 },
        { REG_INT_ENABLE,    "INT_ENABLE",    0x01 },
        { REG_USER_CTRL,     "USER_CTRL",     0x00 },
        { REG_PWR_MGMT_1,    "PWR_MGMT_1",    0x01 },
        { REG_PWR_MGMT_2,    "PWR_MGMT_2",    0x00 },
    };
    ESP_LOGI(TAG, "[%s] readback register:", label);
    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        uint8_t v = 0;
        const esp_err_t err = mpu6050_read_regs(regs[i].reg, &v, 1);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "  0x%02X %-13s read failed (%s)", regs[i].reg, regs[i].name, esp_err_to_name(err));
        } else if (regs[i].expected < 0) {
            ESP_LOGI(TAG, "  0x%02X %-13s = 0x%02X", regs[i].reg, regs[i].name, v);
        } else {
            ESP_LOGI(TAG, "  0x%02X %-13s = 0x%02X (expected 0x%02X)%s", regs[i].reg, regs[i].name, v,
                     regs[i].expected, (v == (uint8_t)regs[i].expected) ? "" : "  <-- DIFFERENT");
        }
    }
}

static void read_gyro_n(const char *label, int n)
{
    ESP_LOGI(TAG, "[%s] gyro raw (LSB), read 0x43 x6 bytes:", label);
    for (int i = 0; i < n; i++) {
        uint8_t b[6];
        const esp_err_t err = mpu6050_read_regs(REG_GYRO_XOUT_H, b, sizeof(b));
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "  #%d read failed (%s)", i, esp_err_to_name(err));
        } else {
            const int16_t gx = be16(&b[0]);
            const int16_t gy = be16(&b[2]);
            const int16_t gz = be16(&b[4]);
            if (gx != 0 || gy != 0 || gz != 0) {
                s_gyro_nonzero = true;
            }
            ESP_LOGI(TAG, "  #%d gx=%6d gy=%6d gz=%6d  (byte %02X %02X %02X %02X %02X %02X)",
                     i, gx, gy, gz, b[0], b[1], b[2], b[3], b[4], b[5]);
        }
        delay_ms(10);
    }
}

/* Mean of the 3 axes starting at reg (accel 0x3B or gyro 0x43). */
static bool avg3(uint8_t reg, float out[3])
{
    int32_t sum[3] = { 0, 0, 0 };
    for (int i = 0; i < ST_SAMPLES; i++) {
        uint8_t b[6];
        if (mpu6050_read_regs(reg, b, sizeof(b)) != ESP_OK) {
            return false;
        }
        for (int a = 0; a < 3; a++) {
            const int16_t v = be16(&b[2 * a]);
            if (reg == REG_GYRO_XOUT_H && v != 0) {
                s_gyro_nonzero = true;
            }
            sum[a] += v;
        }
        delay_ms(2);
    }
    for (int a = 0; a < 3; a++) {
        out[a] = (float)sum[a] / (float)ST_SAMPLES;
    }
    return true;
}

/* Self-test: difference of the mean output with the ST bits on and off.
 * Done at the smallest range (gyro 250 dps / accel 2 g) as in the InvenSense procedure. */
static void self_test(const char *name, uint8_t cfg_reg, uint8_t data_reg)
{
    float off[3], on[3];
    bool ok = (mpu6050_write_reg(cfg_reg, 0x00) == ESP_OK);
    delay_ms(50);
    ok = ok && avg3(data_reg, off);
    ok = ok && (mpu6050_write_reg(cfg_reg, 0xE0) == ESP_OK);  /* X/Y/Z self-test on */
    delay_ms(50);
    ok = ok && avg3(data_reg, on);
    if (!ok) {
        ESP_LOGW(TAG, "[self-test %s] I2C failed", name);
        return;
    }
    ESP_LOGI(TAG, "[self-test %s] mean ST off: x=%.1f y=%.1f z=%.1f LSB",
             name, (double)off[0], (double)off[1], (double)off[2]);
    ESP_LOGI(TAG, "[self-test %s] mean ST on : x=%.1f y=%.1f z=%.1f LSB",
             name, (double)on[0], (double)on[1], (double)on[2]);
    ESP_LOGI(TAG, "[self-test %s] response (on-off): x=%.1f y=%.1f z=%.1f LSB",
             name, (double)(on[0] - off[0]), (double)(on[1] - off[1]), (double)(on[2] - off[2]));
}

void imu_gyro_diag(mpu_chip_t chip)
{
    ESP_LOGW(TAG, "===== GYRO DIAGNOSTIC START (robot still) =====");
    s_gyro_nonzero = false;

    /* 1 & 2: normal configuration */
    readback("1. after normal configuration", chip);
    read_gyro_n("2. normal configuration", 5);
    {
        uint8_t b[6];
        if (mpu6050_read_regs(REG_ACCEL_XOUT_H, b, sizeof(b)) == ESP_OK) {
            ESP_LOGI(TAG, "[2. reference] accel raw: ax=%d ay=%d az=%d",
                     be16(&b[0]), be16(&b[2]), be16(&b[4]));
        }
    }

    /* 3: internal 20 MHz clock instead of the gyro PLL */
    if (mpu6050_write_reg(REG_PWR_MGMT_1, 0x00) == ESP_OK) {
        delay_ms(50);
        read_gyro_n("3. CLKSEL=0 (internal oscillator)", 3);
    } else {
        ESP_LOGW(TAG, "[3] write PWR_MGMT_1 failed");
    }
    (void)mpu6050_write_reg(REG_PWR_MGMT_1, 0x01);
    delay_ms(50);

    /* 4: self-test; the accel shows that the self-test mechanism works */
    self_test("accel", REG_ACCEL_CONFIG, REG_ACCEL_XOUT_H);
    self_test("gyro", REG_GYRO_CONFIG, REG_GYRO_XOUT_H);
    (void)mpu6050_write_reg(REG_ACCEL_CONFIG, 0x00);
    (void)mpu6050_write_reg(REG_GYRO_CONFIG, 0x08);

    /* 5: full reset as in RM-MPU-6500A, then reconfigure */
    ESP_LOGI(TAG, "[5] H_RESET + SIGNAL_PATH_RESET, then reconfigure");
    (void)mpu6050_write_reg(REG_PWR_MGMT_1, 0x80);
    delay_ms(100);
    (void)mpu6050_write_reg(REG_SIGNAL_PATH_RESET, 0x07);
    delay_ms(100);
    (void)mpu6050_write_reg(REG_PWR_MGMT_2, 0x00);
    const esp_err_t err = mpu6050_configure(chip);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[5] reconfigure failed (%s)", esp_err_to_name(err));
    }
    readback("5. after reset", chip);
    read_gyro_n("5. after reset", 5);

    if (s_gyro_nonzero) {
        ESP_LOGW(TAG, "RESULT: gyro gave non-zero values. Compare which steps worked.");
    } else {
        ESP_LOGE(TAG, "RESULT: all gyro readings were exactly 0 in every step.");
    }
    ESP_LOGW(TAG, "===== GYRO DIAGNOSTIC END =====");
}
