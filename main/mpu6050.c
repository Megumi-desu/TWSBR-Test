/*
 * mpu6050.c
 */
#include "mpu6050.h"

#include "twsbr_config.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Register (MPU-6000/MPU-6050 Register Map rev 4.2, RM-MPU-6500A rev 2.1) */
#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_CONFIG2   0x1D    /* MPU-6500 only */
#define REG_INT_PIN_CFG     0x37
#define REG_INT_ENABLE      0x38
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

#define VAL_PWR_MGMT_1      0x01    /* wake up, clock = gyro X PLL */
#define VAL_SMPLRT_DIV      0x00    /* 1 kHz / (1 + 0) = 1 kHz */
#define VAL_CONFIG          0x02    /* DLPF_CFG=2. MPU6050: accel 94 Hz, gyro 98 Hz.
                                       MPU-6500: gyro 92 Hz (delay 3.9 ms) */
#define VAL_GYRO_CONFIG     0x08    /* FS_SEL=1: +/-500 dps; MPU-6500 FCHOICE_B=00 */
#define VAL_ACCEL_CONFIG    0x00    /* AFS_SEL=0: +/-2 g */
#define VAL_ACCEL_CONFIG2   0x02    /* MPU-6500: ACCEL_FCHOICE_B=0, A_DLPF_CFG=2:
                                       accel 92 Hz (delay 7.8 ms). Reset 0x00 = 460 Hz */
#define VAL_INT_PIN_CFG     0x00    /* active high, push-pull, 50 us pulse */
#define VAL_INT_ENABLE      0x01    /* DATA_RDY_EN */

#define BURST_LEN           14

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;

static portMUX_TYPE s_int_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t s_int_last_us;
static volatile uint32_t s_int_count;

static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), TWSBR_I2C_TIMEOUT_MS);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, data, len, TWSBR_I2C_TIMEOUT_MS);
}

esp_err_t mpu6050_write_reg(uint8_t reg, uint8_t val)
{
    return write_reg(reg, val);
}

esp_err_t mpu6050_read_regs(uint8_t reg, uint8_t *data, size_t len)
{
    return read_regs(reg, data, len);
}

esp_err_t mpu6050_bus_init(void)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = TWSBR_I2C_PORT,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        return err;
    }

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_I2C_ADDR,
        .scl_speed_hz = TWSBR_I2C_SCL_HZ,
    };
    return i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
}

esp_err_t mpu6050_read_who_am_i(uint8_t *who_am_i)
{
    return read_regs(REG_WHO_AM_I, who_am_i, 1);
}

mpu_chip_t mpu6050_chip_from_who_am_i(uint8_t who_am_i)
{
    switch (who_am_i) {
    case MPU_WHO_AM_I_MPU6050:
        return MPU_CHIP_MPU6050;
    case MPU_WHO_AM_I_MPU6500:
        return MPU_CHIP_MPU6500;
    default:
        return MPU_CHIP_UNKNOWN;
    }
}

const char *mpu6050_chip_name(mpu_chip_t chip)
{
    switch (chip) {
    case MPU_CHIP_MPU6050:
        return "MPU6050";
    case MPU_CHIP_MPU6500:
        return "MPU-6500";
    default:
        return "unknown";
    }
}

float mpu6050_temp_degc(mpu_chip_t chip, int16_t raw)
{
    if (chip == MPU_CHIP_MPU6500) {
        return (float)raw / 333.87f + 21.0f;
    }
    return (float)raw / 340.0f + 36.53f;
}

esp_err_t mpu6050_configure(mpu_chip_t chip)
{
    if (chip == MPU_CHIP_UNKNOWN) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t err = write_reg(REG_PWR_MGMT_1, VAL_PWR_MGMT_1);
    if (err != ESP_OK) {
        return err;
    }
    /* Gyro start-up time (datasheet: typical 30 ms) */
    vTaskDelay(pdMS_TO_TICKS(100));

    const uint8_t seq[][2] = {
        { REG_SMPLRT_DIV,   VAL_SMPLRT_DIV },
        { REG_CONFIG,       VAL_CONFIG },
        { REG_GYRO_CONFIG,  VAL_GYRO_CONFIG },
        { REG_ACCEL_CONFIG, VAL_ACCEL_CONFIG },
        { REG_INT_PIN_CFG,  VAL_INT_PIN_CFG },
        { REG_INT_ENABLE,   VAL_INT_ENABLE },
    };
    for (size_t i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
        err = write_reg(seq[i][0], seq[i][1]);
        if (err != ESP_OK) {
            return err;
        }
    }
    if (chip == MPU_CHIP_MPU6500) {
        /* The MPU-6500 accel filter is separate from DLPF_CFG */
        err = write_reg(REG_ACCEL_CONFIG2, VAL_ACCEL_CONFIG2);
        if (err != ESP_OK) {
            return err;
        }
    }
    /* Let the DLPF settle before the data is used */
    vTaskDelay(pdMS_TO_TICKS(50));
    return ESP_OK;
}

static inline int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

esp_err_t mpu6050_read_raw(mpu6050_raw_t *out)
{
    uint8_t b[BURST_LEN];
    esp_err_t err = read_regs(REG_ACCEL_XOUT_H, b, sizeof(b));
    if (err != ESP_OK) {
        return err;
    }
    out->ax   = be16(&b[0]);
    out->ay   = be16(&b[2]);
    out->az   = be16(&b[4]);
    out->temp = be16(&b[6]);
    out->gx   = be16(&b[8]);
    out->gy   = be16(&b[10]);
    out->gz   = be16(&b[12]);
    return ESP_OK;
}

/* ISR: only stores the timestamp and the count. */
static void IRAM_ATTR mpu_int_isr(void *arg)
{
    (void)arg;
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_int_mux);
    s_int_last_us = now;
    s_int_count = s_int_count + 1U;
    portEXIT_CRITICAL_ISR(&s_int_mux);
}

esp_err_t mpu6050_int_init(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << PIN_MPU_INT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,  /* avoid false counts if the INT wire is loose */
        .intr_type = GPIO_INTR_POSEDGE,
    };
    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) {
        return err;
    }
    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {  /* INVALID_STATE: already installed */
        return err;
    }
    return gpio_isr_handler_add(PIN_MPU_INT, mpu_int_isr, NULL);
}

void mpu6050_int_get(int64_t *last_us, uint32_t *count)
{
    portENTER_CRITICAL(&s_int_mux);
    const int64_t t = s_int_last_us;
    const uint32_t c = s_int_count;
    portEXIT_CRITICAL(&s_int_mux);
    if (last_us != NULL) {
        *last_us = t;
    }
    if (count != NULL) {
        *count = c;
    }
}
