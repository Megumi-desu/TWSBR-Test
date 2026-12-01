/*
 * sd_test.c - microSD test: 200 Hz MPU6050 data recorded to the card
 *
 * No motor code. Motor pins are LOW from the first step.
 *
 * Tasks:
 *   ctrl (core 1, 5 ms, xTaskDelayUntil): read the MPU6050, complementary filter.
 *        While recording, EVERY sample is sent to the queue (no wait).
 *        If the queue is full the sample is dropped and counted as a drop.
 *        No printf, no SD access.
 *   log  (core 0): take samples from the queue, format them as TAB text,
 *        write() to SD every SD_WRITE_ROWS rows, fsync every SD_FSYNC_MS,
 *        status to the monitor every SD_STATUS_MS.
 *   key  (core 0): 's' starts recording (new file), 'x' stops and closes the file.
 */
#include <inttypes.h>
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>

#include "sd_test.h"
#include "twsbr_config.h"

#include "mpu6050.h"
#include "comp_filter.h"
#include "imu_setup.h"
#include "safe_io.h"
#include "sdlog.h"

#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define DEG2RAD     (0.017453292f)
#define RAD2DEG     (57.29578f)
#define KEY_UART    UART_NUM_0
#define SD_LINE_MAX    192     /* limit of one text row, well above the real length (~110) */

static const char *TAG = "sd_test";

/* One sample (one file row) */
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
} sample_t;

static imu_setup_t s_imu;

static atomic_bool s_rec;       /* true = ctrl task sends samples; written by the log task only */
static atomic_uint s_drop;      /* samples dropped because the queue was full; written by ctrl */
static atomic_int  s_cmd;       /* command from the key task, 0 = none */

/* Static allocation */
static StaticQueue_t s_queue_buf;
static uint8_t s_queue_storage[SD_QUEUE_LEN * sizeof(sample_t)];
static QueueHandle_t s_queue;

static char s_buf[SD_BUF_BYTES];   /* rows not yet written to SD */

static StaticTask_t s_ctrl_tcb;
static StackType_t s_ctrl_stack[CTRL_TASK_STACK];
static StaticTask_t s_log_tcb;
static StackType_t s_log_stack[SD_TASK_STACK];
static StaticTask_t s_key_tcb;
static StackType_t s_key_stack[KEY_TASK_STACK];

/* ------------------------------------------------------------------ */
/* Task ctrl (core 1)                                                  */
/* ------------------------------------------------------------------ */

static void ctrl_task(void *arg)
{
    (void)arg;
    comp_filter_t cf;
    comp_filter_init(&cf, CF_TAU, CF_TS);

    sample_t row = { 0 };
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

        if (atomic_load(&s_rec)) {
            if (xQueueSend(s_queue, &row, 0) != pdTRUE) {
                (void)atomic_fetch_add(&s_drop, 1U);
            }
        }

        t_prev = t_us;
        have_prev = true;
        k++;
    }
}

/* ------------------------------------------------------------------ */
/* Task log (core 0)                                                   */
/* ------------------------------------------------------------------ */

typedef struct {
    char     name[32];
    int64_t  t_start_us;
    uint32_t rows;              /* rows written to the buffer */
    uint32_t writes;
    uint64_t bytes;
    int64_t  write_max_us;
    int64_t  sync_max_us;
    uint32_t queue_max;         /* largest queue fill seen */
    uint32_t i2c_err;           /* from the last sample */
} rec_stat_t;

static size_t s_buf_len;
static uint32_t s_buf_rows;

static const char COLUMNS[] =
    "k\tt_us\tax\tay\taz\tgx\tgy\tgz\tphi_acc_deg\tomega_dps\tyaw_dps\tphi_hat_deg\t"
    "dt_us\tint_count\ti2c_err\n";

static void buf_append_text(const char *text)
{
    const int n = snprintf(s_buf + s_buf_len, sizeof(s_buf) - s_buf_len, "%s", text);
    if (n > 0 && (size_t)n < sizeof(s_buf) - s_buf_len) {
        s_buf_len += (size_t)n;
    }
}

static void buf_append_sample(const sample_t *r)
{
    const int n = snprintf(s_buf + s_buf_len, sizeof(s_buf) - s_buf_len,
        "%" PRIu32 "\t%" PRId64 "\t%.4f\t%.4f\t%.4f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t"
        "%" PRId32 "\t%" PRIu32 "\t%" PRIu32 "\n",
        r->k, r->t_us,
        (double)r->ax, (double)r->ay, (double)r->az,
        (double)r->gx, (double)r->gy, (double)r->gz,
        (double)r->phi_acc_deg, (double)r->omega_dps, (double)r->yaw_dps, (double)r->phi_hat_deg,
        r->dt_us, r->int_count, r->i2c_err);
    if (n > 0 && (size_t)n < sizeof(s_buf) - s_buf_len) {
        s_buf_len += (size_t)n;
        s_buf_rows++;
    }
}

/* Write the buffer to SD (if not empty). */
static esp_err_t buf_flush(rec_stat_t *st)
{
    if (s_buf_len == 0U) {
        return ESP_OK;
    }
    int64_t dt = 0;
    const esp_err_t err = sdlog_write(s_buf, s_buf_len, &dt);
    if (err == ESP_OK) {
        st->writes++;
        st->bytes += s_buf_len;
        if (dt > st->write_max_us) {
            st->write_max_us = dt;
        }
    }
    s_buf_len = 0U;
    s_buf_rows = 0U;
    return err;
}

static void print_status(const rec_stat_t *st, const char *prefix)
{
    const float t_s = (float)(esp_timer_get_time() - st->t_start_us) * 1e-6f;
    printf("# %s %.1f s  rows=%" PRIu32 "  drop=%u  queue_max=%" PRIu32 "/%u  "
           "write=%" PRIu32 " (max %.1f ms)  fsync_max=%.1f ms  %.1f kB  i2c_err=%" PRIu32 "\n",
           prefix, (double)t_s, st->rows, atomic_load(&s_drop), st->queue_max, (unsigned)SD_QUEUE_LEN,
           st->writes, (double)((float)st->write_max_us * 1e-3f), (double)((float)st->sync_max_us * 1e-3f),
           (double)((float)st->bytes / 1024.0f), st->i2c_err);
}

static bool rec_start(rec_stat_t *st)
{
    *st = (rec_stat_t){ 0 };
    if (sdlog_open_new(st->name, sizeof(st->name)) != ESP_OK) {
        printf("# FAILED to open a new file, recording cancelled\n");
        return false;
    }
    xQueueReset(s_queue);
    atomic_store(&s_drop, 0U);
    s_buf_len = 0U;
    s_buf_rows = 0U;

    char line[SD_LINE_MAX];
    (void)snprintf(line, sizeof(line), "# TWSBR SD test, file %s\n", st->name);
    buf_append_text(line);
    (void)snprintf(line, sizeof(line), "# chip %s, WHO_AM_I 0x%02X, +/-500 dps, +/-2 g, DLPF_CFG=2\n",
                   mpu6050_chip_name(s_imu.chip), s_imu.who_am_i);
    buf_append_text(line);
    (void)snprintf(line, sizeof(line), "# gyro bias [dps]: gx=%.4f gy=%.4f gz=%.4f\n",
                   (double)s_imu.bias_gx_dps, (double)s_imu.bias_gy_dps, (double)s_imu.bias_gz_dps);
    buf_append_text(line);
    (void)snprintf(line, sizeof(line), "# Ts=%.3f s, tau=%.3f s, SX=%+.0f SY=%+.0f SZ=%+.0f SYAW=%+.0f\n",
                   (double)CF_TS, (double)CF_TAU, (double)SIGN_SX, (double)SIGN_SY,
                   (double)SIGN_SZ, (double)SIGN_SYAW);
    buf_append_text(line);
    buf_append_text(COLUMNS);

    st->t_start_us = esp_timer_get_time();
    atomic_store(&s_rec, true);
    printf("# recording to %s (press x to stop)\n", st->name);
    return true;
}

/* Stop: samples already in the queue are still written, then the file is closed. */
static void rec_stop(rec_stat_t *st, bool write_ok)
{
    atomic_store(&s_rec, false);
    vTaskDelay(pdMS_TO_TICKS(2 * CTRL_PERIOD_MS));   /* let the ctrl task's last send finish */

    esp_err_t err = write_ok ? ESP_OK : ESP_FAIL;
    sample_t r;
    while (xQueueReceive(s_queue, &r, 0) == pdTRUE) {
        if (err != ESP_OK) {
            continue;   /* just drop it, the card already failed */
        }
        buf_append_sample(&r);
        st->rows++;
        st->i2c_err = r.i2c_err;
        if (sizeof(s_buf) - s_buf_len < SD_LINE_MAX) {
            err = buf_flush(st);
        }
    }
    if (err == ESP_OK) {
        err = buf_flush(st);
    }
    const esp_err_t cerr = sdlog_close();
    print_status(st, "end");
    if (err == ESP_OK && cerr == ESP_OK) {
        printf("# %s closed correctly, the card is safe to remove\n", st->name);
    } else {
        printf("# WARNING: write/close error, %s may be incomplete\n", st->name);
    }
}

static void log_task(void *arg)
{
    (void)arg;
    rec_stat_t st = { 0 };
    bool rec = false;
    int64_t last_sync = 0;
    int64_t last_status = 0;

    for (;;) {
        const int cmd = atomic_exchange(&s_cmd, 0);
        if (!rec && cmd == 's') {
            rec = rec_start(&st);
            last_sync = esp_timer_get_time();
            last_status = last_sync;
        } else if (rec && cmd == 'x') {
            rec_stop(&st, true);
            rec = false;
        }

        if (!rec) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        /* Take all available samples (wait up to 20 ms if empty) */
        esp_err_t err = ESP_OK;
        sample_t r;
        TickType_t wait = pdMS_TO_TICKS(20);
        while (err == ESP_OK && xQueueReceive(s_queue, &r, wait) == pdTRUE) {
            wait = 0;
            const uint32_t waiting = (uint32_t)uxQueueMessagesWaiting(s_queue) + 1U;
            if (waiting > st.queue_max) {
                st.queue_max = waiting;
            }
            buf_append_sample(&r);
            st.rows++;
            st.i2c_err = r.i2c_err;
            if (s_buf_rows >= SD_WRITE_ROWS || sizeof(s_buf) - s_buf_len < SD_LINE_MAX) {
                err = buf_flush(&st);
            }
        }

        const int64_t now = esp_timer_get_time();
        if (err == ESP_OK && (now - last_sync) >= (int64_t)SD_FSYNC_MS * 1000) {
            int64_t dt = 0;
            err = sdlog_sync(&dt);
            if (dt > st.sync_max_us) {
                st.sync_max_us = dt;
            }
            last_sync = now;
        }
        if (err != ESP_OK) {
            printf("# SD write ERROR, recording stopped\n");
            rec_stop(&st, false);
            rec = false;
            continue;
        }
        if ((now - last_status) >= (int64_t)SD_STATUS_MS * 1000) {
            print_status(&st, "rec");
            last_status = now;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Task key (core 0)                                                   */
/* ------------------------------------------------------------------ */

static void print_help(void)
{
    printf("#\n"
           "# microSD test: %u Hz IMU data to the card, written every %u rows, fsync every %u ms\n"
           "#   s  start recording to a new file LOGnnn.TXT\n"
           "#   x  stop, write the remaining data, close the file\n"
           "#   h  help\n"
           "#\n",
           1000U / CTRL_PERIOD_MS, (unsigned)SD_WRITE_ROWS, (unsigned)SD_FSYNC_MS);
}

static void key_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint8_t c = 0;
        if (uart_read_bytes(KEY_UART, &c, 1, portMAX_DELAY) != 1) {
            continue;
        }
        if (c == 's' || c == 'x') {
            atomic_store(&s_cmd, (int)c);
        } else if (c == 'h') {
            print_help();
        }
        /* other keys are ignored so a recording is not stopped by accident */
    }
}

/* ------------------------------------------------------------------ */

void sd_test_run(void)
{
    /* 1. Safety: motors off, SD not selected */
    safe_outputs_init();
    ESP_LOGI(TAG, "Motor pins 25/26/27/14 = LOW, SD CS 4 = HIGH. This test does not use the motors.");

    /* 2. SD card first, so card problems show up immediately */
    esp_err_t err = sdlog_mount();
    if (err != ESP_OK) {
        imu_halt_forever("microSD mount failed", err, 0);
    }

    /* 3. MPU6050 and gyro bias (does not return on failure) */
    imu_setup_run(&s_imu);

    err = uart_driver_install(KEY_UART, KEY_UART_RX_BUF, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        imu_halt_forever("keyboard UART init failed", err, 0);
    }

    atomic_store(&s_rec, false);
    atomic_store(&s_drop, 0U);
    atomic_store(&s_cmd, 0);

    s_queue = xQueueCreateStatic(SD_QUEUE_LEN, sizeof(sample_t), s_queue_storage, &s_queue_buf);

    xTaskCreateStaticPinnedToCore(log_task, "log", SD_TASK_STACK, NULL, SD_TASK_PRIO,
                                  s_log_stack, &s_log_tcb, SD_TASK_CORE);
    xTaskCreateStaticPinnedToCore(ctrl_task, "ctrl", CTRL_TASK_STACK, NULL, CTRL_TASK_PRIO,
                                  s_ctrl_stack, &s_ctrl_tcb, CTRL_TASK_CORE);
    xTaskCreateStaticPinnedToCore(key_task, "key", KEY_TASK_STACK, NULL, KEY_TASK_PRIO,
                                  s_key_stack, &s_key_tcb, KEY_TASK_CORE);

    ESP_LOGI(TAG, "Queue %u samples (%.1f s), buffer %u bytes",
             (unsigned)SD_QUEUE_LEN, (double)((float)SD_QUEUE_LEN * CF_TS), (unsigned)SD_BUF_BYTES);
    print_help();
}
