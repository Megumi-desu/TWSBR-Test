/*
 * imu_test.c - MPU6050 + complementary filter test
 *
 * Purpose: check the sensor orientation and signs. No motor, encoder or SD
 * code. The motor pins and SD CS are only forced to safe levels.
 *
 * Flow:
 *   1. Motor pins LOW, SD CS HIGH (first step).
 *   2. I2C init, WHO_AM_I check, MPU6050 configuration, INT ISR.
 *   3. Gyro bias calibration (2000 still samples, rejected if the robot moves).
 *   4. Control task (core 1, 5 ms) + print task (core 0, 20 Hz, CSV).
 */
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "imu_test.h"
#include "twsbr_config.h"

#include "mpu6050.h"
#include "comp_filter.h"
#include "imu_setup.h"
#include "safe_io.h"

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define DEG2RAD     (0.017453292f)
#define RAD2DEG     (57.29578f)

static const char *TAG = "imu_test";

/* One CSV row */
typedef struct {
    uint32_t k;
    int64_t  t_us;
    float    ax, ay, az;        /* [g], sensor frame, no sign factors */
    float    gx, gy, gz;        /* [dps], sensor frame, no bias or sign factors */
    float    phi_acc_deg;
    float    omega_dps;
    float    yaw_dps;
    float    phi_hat_deg;
    int32_t  dt_us;
    uint32_t int_count;
    uint32_t i2c_err;
} csv_row_t;

/* Calibration result, written before the control task is created */
static imu_setup_t s_imu;

/* Static allocation */
static StaticQueue_t s_queue_buf;
static uint8_t s_queue_storage[PRINT_QUEUE_LEN * sizeof(csv_row_t)];
static QueueHandle_t s_queue;

static StaticTask_t s_ctrl_tcb;
static StackType_t s_ctrl_stack[CTRL_TASK_STACK];
static StaticTask_t s_print_tcb;
static StackType_t s_print_stack[PRINT_TASK_STACK];

/* ------------------------------------------------------------------ */

/* Control task: no printf, no dynamic allocation, float only. */
static void ctrl_task(void *arg)
{
    (void)arg;
    comp_filter_t cf;
    comp_filter_init(&cf, CF_TAU, CF_TS);

    csv_row_t row = { 0 };
    uint32_t k = 0;
    uint32_t i2c_err = 0;
    int64_t t_prev = 0;
    bool have_prev = false;

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
        const int64_t t_us = esp_timer_get_time();

        mpu6050_raw_t raw;
        if (mpu6050_read_raw(&raw) == ESP_OK) {
            const float ax = (float)raw.ax / MPU6050_ACC_LSB_PER_G;
            const float ay = (float)raw.ay / MPU6050_ACC_LSB_PER_G;
            const float az = (float)raw.az / MPU6050_ACC_LSB_PER_G;
            const float gx = (float)raw.gx / MPU6050_GYRO_LSB_PER_DPS;
            const float gy = (float)raw.gy / MPU6050_GYRO_LSB_PER_DPS;
            const float gz = (float)raw.gz / MPU6050_GYRO_LSB_PER_DPS;

            const float phi_acc = atan2f(SIGN_SX * ax, SIGN_SZ * az);   /* rad */
            const float omega_dps = SIGN_SY * (gy - s_imu.bias_gy_dps);
            const float yaw_dps = SIGN_SYAW * (gz - s_imu.bias_gz_dps);
            const float phi_hat = comp_filter_update(&cf, phi_acc, omega_dps * DEG2RAD);

            row.ax = ax;
            row.ay = ay;
            row.az = az;
            row.gx = gx;
            row.gy = gy;
            row.gz = gz;
            row.phi_acc_deg = phi_acc * RAD2DEG;
            row.omega_dps = omega_dps;
            row.yaw_dps = yaw_dps;
            row.phi_hat_deg = phi_hat * RAD2DEG;
        } else {
            /* Sensor and filter values are kept from the last sample */
            i2c_err++;
        }

        row.k = k;
        row.t_us = t_us;
        row.dt_us = have_prev ? (int32_t)(t_us - t_prev) : 0;
        row.i2c_err = i2c_err;
        mpu6050_int_get(NULL, &row.int_count);

        if ((k % PRINT_DECIM) == 0U) {
            (void)xQueueSend(s_queue, &row, 0);  /* no wait; the row is dropped if the queue is full */
        }

        t_prev = t_us;
        have_prev = true;
        k++;
    }
}

static void print_task(void *arg)
{
    (void)arg;
    printf("k,t_us,ax,ay,az,gx,gy,gz,phi_acc_deg,omega_dps,yaw_dps,phi_hat_deg,dt_us,int_count,i2c_err\n");
    csv_row_t r;
    for (;;) {
        if (xQueueReceive(s_queue, &r, portMAX_DELAY) == pdTRUE) {
            printf("%" PRIu32 ",%" PRId64 ",%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%" PRId32 ",%" PRIu32 ",%" PRIu32 "\n",
                   r.k, r.t_us,
                   (double)r.ax, (double)r.ay, (double)r.az,
                   (double)r.gx, (double)r.gy, (double)r.gz,
                   (double)r.phi_acc_deg, (double)r.omega_dps, (double)r.yaw_dps, (double)r.phi_hat_deg,
                   r.dt_us, r.int_count, r.i2c_err);
        }
    }
}

/* ------------------------------------------------------------------ */

void imu_test_run(void)
{
    /* 1. Safety: motors off, SD not selected */
    safe_outputs_init();
    ESP_LOGI(TAG, "Motor pins 25/26/27/14 = LOW, SD CS 4 = HIGH");

    /* 2. MPU6050 and 3. gyro bias (does not return on failure) */
    imu_setup_run(&s_imu);

    /* 4. Task */
    s_queue = xQueueCreateStatic(PRINT_QUEUE_LEN, sizeof(csv_row_t), s_queue_storage, &s_queue_buf);
    xTaskCreateStaticPinnedToCore(print_task, "print", PRINT_TASK_STACK, NULL,
                                  PRINT_TASK_PRIO, s_print_stack, &s_print_tcb, PRINT_TASK_CORE);
    xTaskCreateStaticPinnedToCore(ctrl_task, "ctrl", CTRL_TASK_STACK, NULL,
                                  CTRL_TASK_PRIO, s_ctrl_stack, &s_ctrl_tcb, CTRL_TASK_CORE);
    ESP_LOGI(TAG, "Control task (core %d, %d ms) and print task (core %d, %u Hz) running",
             CTRL_TASK_CORE, CTRL_PERIOD_MS, PRINT_TASK_CORE, 1000U / (CTRL_PERIOD_MS * PRINT_DECIM));
}
