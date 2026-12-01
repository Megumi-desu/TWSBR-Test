/*
 * balance_test.c - rough test of PD angle + PI velocity/position
 *
 * Control law (gains in twsbr_config.h, all signs + = forward / leaning forward):
 *   V_pd = KP*(phi_hat - PHI0) + KD*omega
 *   V_pi = KV*v_f + KX*sat(x)        POSITIVE feedback as in Yahboom: when the robot
 *                                    moves forward, the wheels are first pushed forward
 *                                    so the body leans back, then the PD brings it back.
 *   V    = sat(V_pd + V_pi),  u = V / vbat,  u_drv = SIGN_MOTOR * u  (same for both wheels)
 * No dead-zone compensation and no yaw loop.
 *
 * States (motors off except in RUN):
 *   After start-up: auto ARM once after BAL_AUTO_ARM_MS (any key during the
 *   countdown cancels it). After a stop, ARM again with 'a'.
 *   DISARMED --'a'--> ARMED --(|phi-PHI0| < START for START_HOLD)--> RUN
 *   RUN/ARMED -> DISARMED on: any key, |phi-PHI0| > STOP, |x| > X_STOP,
 *                low vbat, consecutive I2C errors, motor error.
 *
 * Tasks:
 *   ctrl  (core 1, 5 ms): IMU, filter, encoders, vbat, control, motors. No printf/SD.
 *   log   (core 0): one SD file per attempt (opened on ARM, closed when the motors stop),
 *         every 200 Hz sample.
 *   print (core 0): 10 Hz summary and stop reasons to the monitor.
 *   key   (core 0): keys from idf.py monitor.
 */
#include <inttypes.h>
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>

#include "balance_test.h"
#include "twsbr_config.h"

#include "mpu6050.h"
#include "comp_filter.h"
#include "imu_setup.h"
#include "safe_io.h"
#include "motor.h"
#include "encoder.h"
#include "vbat.h"
#include "sdlog.h"

#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define DEG2RAD         (0.017453292f)
#define RAD2DEG         (57.29578f)
#define PI_F            (3.14159265f)
#define KEY_UART        UART_NUM_0
#define BAL_LINE_MAX    320

static const char *TAG = "balance";

typedef enum {
    ST_DISARMED = 0,
    ST_ARMED,
    ST_RUN,
} bal_state_t;

typedef enum {
    STOP_NONE = 0,
    STOP_KEY,
    STOP_TILT,
    STOP_XLIM,
    STOP_VBAT,
    STOP_I2C,
    STOP_MOTOR,
    STOP_ARM_VBAT,      /* arm refused: battery low */
} stop_reason_t;

static const char *const STOP_TEXT[] = {
    [STOP_NONE] = "-",
    [STOP_KEY] = "key pressed",
    [STOP_TILT] = "tilt angle over limit",
    [STOP_XLIM] = "position x over limit",
    [STOP_VBAT] = "battery low",
    [STOP_I2C] = "consecutive I2C errors",
    [STOP_MOTOR] = "motor driver error",
    [STOP_ARM_VBAT] = "arm refused, battery low",
};

static const char *const STATE_TEXT[] = {
    [ST_DISARMED] = "OFF",
    [ST_ARMED] = "ARM",
    [ST_RUN] = "RUN",
};

/* One sample (one file row) */
typedef struct {
    uint32_t k;
    int64_t  t_us;
    uint8_t  state;
    uint8_t  stop;              /* last stop reason */
    int32_t  cnt[MOTOR_COUNT];  /* raw counts */
    float    ax, az, gy;        /* sensor frame, no bias/signs: [g], [g], [dps] */
    float    phi_acc_deg;
    float    phi_deg;           /* phi_hat */
    float    omega_dps;
    float    yaw_dps;
    float    x_m;               /* since RUN started, mean of both wheels */
    float    v_mps;             /* v_f, low-pass filtered */
    float    v_pd, v_pi, v_cmd; /* [V] */
    float    vbat;              /* [V], low-pass filtered */
    float    u;                 /* V / vbat, before the motor sign factors */
    int32_t  dt_us;
    uint32_t i2c_err;
} bal_row_t;

static imu_setup_t s_imu;

static atomic_int  s_cmd;           /* key from the key task, 0 = none */
static atomic_int  s_state;         /* written by the ctrl task */
static atomic_uint s_stop_count;    /* incremented on every stop / refused arm */
static atomic_int  s_stop_reason;
static atomic_bool s_rec;           /* true = ctrl task sends samples to the log */
static atomic_bool s_auto_pending;  /* true = auto ARM has not happened / not been cancelled yet */
static atomic_uint s_drop;

/* Static allocation */
static StaticQueue_t s_log_qbuf;
static uint8_t s_log_qstore[BAL_QUEUE_LEN * sizeof(bal_row_t)];
static QueueHandle_t s_log_q;

static StaticQueue_t s_print_qbuf;
static uint8_t s_print_qstore[PRINT_QUEUE_LEN * sizeof(bal_row_t)];
static QueueHandle_t s_print_q;

static char s_buf[BAL_BUF_BYTES];

static StaticTask_t s_ctrl_tcb;
static StackType_t s_ctrl_stack[CTRL_TASK_STACK];
static StaticTask_t s_log_tcb;
static StackType_t s_log_stack[SD_TASK_STACK];
static StaticTask_t s_print_tcb;
static StackType_t s_print_stack[PRINT_TASK_STACK];
static StaticTask_t s_key_tcb;
static StackType_t s_key_stack[KEY_TASK_STACK];

static const float SIGN_MOTOR[MOTOR_COUNT] = { [MOTOR_L] = SIGN_MOTOR_L, [MOTOR_R] = SIGN_MOTOR_R };
static const float SIGN_ENC[MOTOR_COUNT]   = { [MOTOR_L] = SIGN_ENC_L,   [MOTOR_R] = SIGN_ENC_R };

/* ------------------------------------------------------------------ */
/* Task ctrl (core 1)                                                  */
/* ------------------------------------------------------------------ */

static inline float clampf(float v, float lim)
{
    if (v > lim) {
        return lim;
    }
    if (v < -lim) {
        return -lim;
    }
    return v;
}

static void stop_motors(stop_reason_t why)
{
    (void)motor_stop_all();
    atomic_store(&s_stop_reason, (int)why);
    (void)atomic_fetch_add(&s_stop_count, 1U);
}

static void ctrl_task(void *arg)
{
    (void)arg;
    const float m_per_count = PI_F * WHEEL_DIAMETER_M / ENC_COUNTS_PER_REV;
    const uint32_t start_hold_n = BAL_START_HOLD_MS / CTRL_PERIOD_MS;
    const uint32_t vbat_low_n = BAL_VBAT_LOW_MS / CTRL_PERIOD_MS;
    const uint32_t auto_arm_n = BAL_AUTO_ARM_MS / CTRL_PERIOD_MS;

    comp_filter_t cf;
    comp_filter_init(&cf, CF_TAU, CF_TS);

    bal_row_t row = { 0 };
    bal_state_t state = ST_DISARMED;
    uint32_t k = 0;
    uint32_t i2c_err = 0;
    uint32_t i2c_err_run = 0;       /* consecutive */
    uint32_t upright_n = 0;
    uint32_t vbat_low_cnt = 0;
    int32_t cnt0[MOTOR_COUNT] = { 0 };
    float x_prev = 0.0f;
    float v_f = 0.0f;
    float vbat_f = 0.0f;
    int64_t t_prev = 0;
    bool have_prev = false;

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
        const int64_t t_us = esp_timer_get_time();

        /* --- IMU --- */
        mpu6050_raw_t raw;
        bool imu_ok = (mpu6050_read_raw(&raw) == ESP_OK);
        if (imu_ok) {
            i2c_err_run = 0;
            const float ax = (float)raw.ax / MPU6050_ACC_LSB_PER_G;
            const float az = (float)raw.az / MPU6050_ACC_LSB_PER_G;
            const float gy = (float)raw.gy / MPU6050_GYRO_LSB_PER_DPS;
            const float gz = (float)raw.gz / MPU6050_GYRO_LSB_PER_DPS;
            const float phi_acc = atan2f(SIGN_SX * ax, SIGN_SZ * az);   /* rad */
            const float omega_dps = SIGN_SY * (gy - s_imu.bias_gy_dps);
            const float phi_hat = comp_filter_update(&cf, phi_acc, omega_dps * DEG2RAD);
            row.ax = ax;
            row.az = az;
            row.gy = gy;
            row.phi_acc_deg = phi_acc * RAD2DEG;
            row.phi_deg = phi_hat * RAD2DEG;
            row.omega_dps = omega_dps;
            row.yaw_dps = SIGN_SYAW * (gz - s_imu.bias_gz_dps);
        } else {
            i2c_err++;
            i2c_err_run++;
        }

        /* --- Encoder --- */
        int32_t cnt[MOTOR_COUNT] = { 0 };
        bool enc_ok = true;
        for (int m = 0; m < MOTOR_COUNT; m++) {
            if (encoder_get((motor_side_t)m, &cnt[m]) != ESP_OK) {
                enc_ok = false;
            }
        }

        /* --- Battery (low-pass) --- */
        int adc = 0;
        if (vbat_read_raw(&adc) == ESP_OK) {
            const float vb = vbat_raw_to_bat_v((float)adc);
            vbat_f = (k == 0U) ? vb : (BAL_VBAT_FILT_A * vbat_f + (1.0f - BAL_VBAT_FILT_A) * vb);
        }
        vbat_low_cnt = (vbat_f < BAL_VBAT_MIN_V) ? (vbat_low_cnt + 1U) : 0U;

        /* --- Position and velocity (relative to the robot, since RUN) --- */
        float x = 0.0f;
        for (int m = 0; m < MOTOR_COUNT; m++) {
            x += SIGN_ENC[m] * (float)(cnt[m] - cnt0[m]) * m_per_count;
        }
        x *= 0.5f;
        const float v_raw = (x - x_prev) / CF_TS;
        x_prev = x;
        v_f = BAL_V_FILT_A * v_f + (1.0f - BAL_V_FILT_A) * v_raw;

        const float dphi = row.phi_deg - BAL_PHI0_DEG;
        const int cmd = atomic_exchange(&s_cmd, 0);

        /* --- State --- */
        if (state == ST_DISARMED) {
            bool arm = (cmd == 'a');
            if (atomic_load(&s_auto_pending)) {
                if (cmd != 0 && cmd != 'a') {
                    atomic_store(&s_auto_pending, false);   /* cancelled by a key */
                } else if (arm || k >= auto_arm_n) {
                    atomic_store(&s_auto_pending, false);
                    arm = true;
                }
            }
            if (arm) {
                if (vbat_f < BAL_VBAT_MIN_V) {
                    stop_motors(STOP_ARM_VBAT);
                } else {
                    state = ST_ARMED;
                    upright_n = 0;
                }
            }
        } else {
            stop_reason_t why = STOP_NONE;
            if (cmd != 0) {
                why = STOP_KEY;
            } else if (i2c_err_run >= BAL_I2C_ERR_STOP || !enc_ok) {
                why = STOP_I2C;
            } else if (vbat_low_cnt >= vbat_low_n) {
                why = STOP_VBAT;
            } else if (state == ST_RUN && fabsf(dphi) > BAL_PHI_STOP_DEG) {
                why = STOP_TILT;
            } else if (state == ST_RUN && fabsf(x) > BAL_X_STOP_M) {
                why = STOP_XLIM;
            }
            if (why != STOP_NONE) {
                stop_motors(why);
                state = ST_DISARMED;
            } else if (state == ST_ARMED) {
                upright_n = (imu_ok && fabsf(dphi) < BAL_PHI_START_DEG) ? (upright_n + 1U) : 0U;
                if (upright_n >= start_hold_n) {
                    /* Start: x and velocity from zero */
                    for (int m = 0; m < MOTOR_COUNT; m++) {
                        cnt0[m] = cnt[m];
                    }
                    x = 0.0f;
                    x_prev = 0.0f;
                    v_f = 0.0f;
                    state = ST_RUN;
                }
            }
        }

        /* --- Control --- */
        float v_pd = 0.0f, v_pi = 0.0f, v_cmd = 0.0f, u = 0.0f;
        if (state == ST_RUN) {
            v_pd = BAL_KP_V_PER_DEG * dphi + BAL_KD_V_PER_DPS * row.omega_dps;
            v_pi = BAL_KV_V_PER_MPS * v_f + BAL_KX_V_PER_M * clampf(x, BAL_X_LIM_M);
            v_cmd = clampf(v_pd + v_pi, BAL_V_MAX);
            u = (vbat_f > 1.0f) ? clampf(v_cmd / vbat_f, 1.0f) : 0.0f;
            esp_err_t err = ESP_OK;
            for (int m = 0; m < MOTOR_COUNT && err == ESP_OK; m++) {
                err = motor_set((motor_side_t)m, SIGN_MOTOR[m] * u, NULL);
            }
            if (err != ESP_OK) {
                stop_motors(STOP_MOTOR);
                state = ST_DISARMED;
                v_cmd = 0.0f;
                u = 0.0f;
            }
        }
        if (state != ST_RUN) {
            x = 0.0f;           /* x only has meaning during RUN */
            x_prev = 0.0f;
            v_f = 0.0f;
            for (int m = 0; m < MOTOR_COUNT; m++) {
                cnt0[m] = cnt[m];
            }
        }
        atomic_store(&s_state, (int)state);

        /* --- Row --- */
        row.k = k;
        row.t_us = t_us;
        row.state = (uint8_t)state;
        row.stop = (uint8_t)atomic_load(&s_stop_reason);
        row.cnt[MOTOR_L] = cnt[MOTOR_L];
        row.cnt[MOTOR_R] = cnt[MOTOR_R];
        row.x_m = x;
        row.v_mps = v_f;
        row.v_pd = v_pd;
        row.v_pi = v_pi;
        row.v_cmd = v_cmd;
        row.vbat = vbat_f;
        row.u = u + 0.0f;
        row.dt_us = have_prev ? (int32_t)(t_us - t_prev) : 0;
        row.i2c_err = i2c_err;

        if (atomic_load(&s_rec)) {
            if (xQueueSend(s_log_q, &row, 0) != pdTRUE) {
                (void)atomic_fetch_add(&s_drop, 1U);
            }
        }
        if ((k % BAL_PRINT_DECIM) == 0U) {
            (void)xQueueSend(s_print_q, &row, 0);
        }

        t_prev = t_us;
        have_prev = true;
        k++;
    }
}

/* ------------------------------------------------------------------ */
/* Log task (core 0): one file per attempt                             */
/* ------------------------------------------------------------------ */

static size_t s_buf_len;
static uint32_t s_buf_rows;

static const char COLUMNS[] =
    "k\tt_us\tstate\tstop\tcntL\tcntR\tax\taz\tgy\tphi_acc_deg\tphi_deg\tomega_dps\tyaw_dps\t"
    "x_m\tv_mps\tV_pd\tV_pi\tV\tvbat\tu\tdt_us\ti2c_err\n";

static void buf_append_text(const char *text)
{
    const int n = snprintf(s_buf + s_buf_len, sizeof(s_buf) - s_buf_len, "%s", text);
    if (n > 0 && (size_t)n < sizeof(s_buf) - s_buf_len) {
        s_buf_len += (size_t)n;
    }
}

static void buf_append_row(const bal_row_t *r)
{
    const int n = snprintf(s_buf + s_buf_len, sizeof(s_buf) - s_buf_len,
        "%" PRIu32 "\t%" PRId64 "\t%u\t%u\t%" PRId32 "\t%" PRId32 "\t"
        "%.4f\t%.4f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t"
        "%.5f\t%.4f\t%.3f\t%.3f\t%.3f\t%.2f\t%.4f\t%" PRId32 "\t%" PRIu32 "\n",
        r->k, r->t_us, (unsigned)r->state, (unsigned)r->stop, r->cnt[MOTOR_L], r->cnt[MOTOR_R],
        (double)r->ax, (double)r->az, (double)r->gy, (double)r->phi_acc_deg, (double)r->phi_deg,
        (double)r->omega_dps, (double)r->yaw_dps,
        (double)r->x_m, (double)r->v_mps, (double)r->v_pd, (double)r->v_pi, (double)r->v_cmd,
        (double)r->vbat, (double)r->u, r->dt_us, r->i2c_err);
    if (n > 0 && (size_t)n < sizeof(s_buf) - s_buf_len) {
        s_buf_len += (size_t)n;
        s_buf_rows++;
    }
}

static esp_err_t buf_flush(void)
{
    if (s_buf_len == 0U) {
        return ESP_OK;
    }
    const esp_err_t err = sdlog_write(s_buf, s_buf_len, NULL);
    s_buf_len = 0U;
    s_buf_rows = 0U;
    return err;
}

static bool rec_open(char *name, size_t name_len)
{
    if (sdlog_open_new(name, name_len) != ESP_OK) {
        printf("# FAILED to open SD file, this run is not recorded\n");
        return false;
    }
    xQueueReset(s_log_q);
    atomic_store(&s_drop, 0U);
    s_buf_len = 0U;
    s_buf_rows = 0U;

    char line[BAL_LINE_MAX];
    (void)snprintf(line, sizeof(line), "# TWSBR balance test PD + PI, file %s\n", name);
    buf_append_text(line);
    (void)snprintf(line, sizeof(line),
                   "# KP=%.4f V/deg KD=%.4f V/dps KV=%.4f V/(m/s) KX=%.4f V/m PHI0=%.3f deg\n",
                   (double)BAL_KP_V_PER_DEG, (double)BAL_KD_V_PER_DPS, (double)BAL_KV_V_PER_MPS,
                   (double)BAL_KX_V_PER_M, (double)BAL_PHI0_DEG);
    buf_append_text(line);
    (void)snprintf(line, sizeof(line),
                   "# V_MAX=%.2f V X_LIM=%.2f m V_FILT_A=%.3f START=%.1f deg STOP=%.1f deg X_STOP=%.2f m\n",
                   (double)BAL_V_MAX, (double)BAL_X_LIM_M, (double)BAL_V_FILT_A,
                   (double)BAL_PHI_START_DEG, (double)BAL_PHI_STOP_DEG, (double)BAL_X_STOP_M);
    buf_append_text(line);
    (void)snprintf(line, sizeof(line),
                   "# Ts=%.3f s tau=%.3f s chip %s bias gy=%.4f gz=%.4f dps, CPR=%.1f, D=%.4f m\n",
                   (double)CF_TS, (double)CF_TAU, mpu6050_chip_name(s_imu.chip),
                   (double)s_imu.bias_gy_dps, (double)s_imu.bias_gz_dps,
                   (double)ENC_COUNTS_PER_REV, (double)WHEEL_DIAMETER_M);
    buf_append_text(line);
    (void)snprintf(line, sizeof(line),
                   "# SIGN_MOTOR L=%+.0f R=%+.0f, SIGN_ENC L=%+.0f R=%+.0f; state 0=OFF 1=ARM 2=RUN; "
                   "stop 1=key 2=tilt 3=x 4=vbat 5=i2c 6=motor\n",
                   (double)SIGN_MOTOR_L, (double)SIGN_MOTOR_R, (double)SIGN_ENC_L, (double)SIGN_ENC_R);
    buf_append_text(line);
    buf_append_text(COLUMNS);

    atomic_store(&s_rec, true);
    printf("# recording to %s\n", name);
    return true;
}

static void rec_close(const char *name, esp_err_t err)
{
    atomic_store(&s_rec, false);
    vTaskDelay(pdMS_TO_TICKS(2 * CTRL_PERIOD_MS));   /* let the ctrl task's last send finish */
    bal_row_t r;
    while (xQueueReceive(s_log_q, &r, 0) == pdTRUE) {
        if (err != ESP_OK) {
            continue;
        }
        buf_append_row(&r);
        if (sizeof(s_buf) - s_buf_len < BAL_LINE_MAX) {
            err = buf_flush();
        }
    }
    if (err == ESP_OK) {
        err = buf_flush();
    }
    const esp_err_t cerr = sdlog_close();
    printf("# %s closed%s, drop=%u\n", name,
           (err == ESP_OK && cerr == ESP_OK) ? "" : " WITH ERROR (content may be incomplete)",
           atomic_load(&s_drop));
}

static void log_task(void *arg)
{
    (void)arg;
    char name[32] = { 0 };
    bool open = false;
    int64_t last_sync = 0;

    for (;;) {
        const int state = atomic_load(&s_state);
        if (!open && state != ST_DISARMED) {
            open = rec_open(name, sizeof(name));
            last_sync = esp_timer_get_time();
        } else if (open && state == ST_DISARMED) {
            rec_close(name, ESP_OK);
            open = false;
        }
        if (!open) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        esp_err_t err = ESP_OK;
        bal_row_t r;
        TickType_t wait = pdMS_TO_TICKS(20);
        while (err == ESP_OK && xQueueReceive(s_log_q, &r, wait) == pdTRUE) {
            wait = 0;
            buf_append_row(&r);
            if (s_buf_rows >= SD_WRITE_ROWS || sizeof(s_buf) - s_buf_len < BAL_LINE_MAX) {
                err = buf_flush();
            }
        }
        const int64_t now = esp_timer_get_time();
        if (err == ESP_OK && (now - last_sync) >= (int64_t)SD_FSYNC_MS * 1000) {
            err = sdlog_sync(NULL);
            last_sync = now;
        }
        if (err != ESP_OK) {
            /* Only the recording stops; control keeps running. */
            printf("# SD write ERROR, recording of this run stopped\n");
            rec_close(name, err);
            open = false;
            /* Do not open a new file until this attempt ends */
            while (atomic_load(&s_state) != ST_DISARMED) {
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Print and key tasks (core 0)                                        */
/* ------------------------------------------------------------------ */

static void print_help(void)
{
    printf("#\n"
           "# Balance test PD + PI. Gains in twsbr_config.h:\n"
           "#   KP=%.3f V/deg  KD=%.4f V/dps  KV=%.3f V/(m/s)  KX=%.3f V/m  PHI0=%.2f deg\n"
           "#   auto ARM %u ms after start (any key during the countdown cancels it)\n"
           "#   a  arm: motors start once the robot is upright (|phi-PHI0| < %.0f deg for %u ms)\n"
           "#   ANY key in ARM/RUN -> motors off\n"
           "#   h  help\n"
           "# Limits: |phi-PHI0| > %.0f deg, |x| > %.1f m, vbat < %.1f V -> motors off\n"
           "#\n",
           (double)BAL_KP_V_PER_DEG, (double)BAL_KD_V_PER_DPS, (double)BAL_KV_V_PER_MPS,
           (double)BAL_KX_V_PER_M, (double)BAL_PHI0_DEG, (unsigned)BAL_AUTO_ARM_MS,
           (double)BAL_PHI_START_DEG,
           (unsigned)BAL_START_HOLD_MS, (double)BAL_PHI_STOP_DEG, (double)BAL_X_STOP_M,
           (double)BAL_VBAT_MIN_V);
}

static void print_task(void *arg)
{
    (void)arg;
    unsigned last_stop_count = 0;
    int last_state = ST_DISARMED;
    printf("state\tt_s\tphi_deg\tomega_dps\tx_m\tv_mps\tV_pd\tV_pi\tV\tvbat\n");
    bal_row_t r;
    for (;;) {
        if (xQueueReceive(s_print_q, &r, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        const unsigned sc = atomic_load(&s_stop_count);
        if (sc != last_stop_count) {
            last_stop_count = sc;
            const int why = atomic_load(&s_stop_reason);
            printf("# MOTORS OFF: %s\n", (why >= 0 && why <= STOP_ARM_VBAT) ? STOP_TEXT[why] : "?");
        }
        if ((int)r.state != last_state) {
            if (r.state == ST_ARMED) {
                printf("# ARM: slowly stand the robot up at its balance point\n");
            } else if (r.state == ST_RUN) {
                printf("# RUN: motors active\n");
            }
            last_state = (int)r.state;
        }
        if (r.state == ST_DISARMED && (r.k % (BAL_PRINT_DECIM * 10U)) != 0U) {
            continue;   /* 1 Hz is enough while OFF */
        }
        printf("%s\t%.2f\t%.2f\t%.1f\t%.3f\t%.3f\t%.2f\t%.2f\t%.2f\t%.2f\n",
               STATE_TEXT[r.state], (double)((float)r.t_us * 1e-6f), (double)r.phi_deg,
               (double)r.omega_dps, (double)r.x_m, (double)r.v_mps, (double)r.v_pd,
               (double)r.v_pi, (double)r.v_cmd, (double)r.vbat);
    }
}

static void key_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint8_t c = 0;
        if (uart_read_bytes(KEY_UART, &c, 1, portMAX_DELAY) != 1) {
            continue;
        }
        if (atomic_load(&s_state) != ST_DISARMED) {
            atomic_store(&s_cmd, (int)c);       /* any key = stop */
        } else if (atomic_load(&s_auto_pending) && c != 'a') {
            atomic_store(&s_cmd, (int)c);       /* cancel the auto ARM */
            printf("# auto ARM cancelled, press a to ARM\n");
        } else if (c == 'a') {
            atomic_store(&s_cmd, (int)c);
        } else if (c == 'h') {
            print_help();
        }
    }
}

/* ------------------------------------------------------------------ */

void balance_test_run(void)
{
    /* 1. Safety: motors off, SD not selected */
    safe_outputs_init();
    ESP_LOGI(TAG, "Motor pins 25/26/27/14 = LOW, SD CS 4 = HIGH");

    esp_err_t err = motor_init();
    if (err != ESP_OK) {
        imu_halt_forever("motor init (LEDC) failed", err, 0);
    }
    (void)motor_stop_all();
    err = encoder_init();
    if (err != ESP_OK) {
        imu_halt_forever("encoder init (PCNT) failed", err, 0);
    }
    err = vbat_init();
    if (err != ESP_OK) {
        imu_halt_forever("battery ADC init failed", err, 0);
    }
    err = sdlog_mount();
    if (err != ESP_OK) {
        imu_halt_forever("microSD mount failed", err, 0);
    }

    /* 2. MPU6050 and gyro bias (does not return on failure). The robot must be still. */
    imu_setup_run(&s_imu);

    err = uart_driver_install(KEY_UART, KEY_UART_RX_BUF, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        imu_halt_forever("keyboard UART init failed", err, 0);
    }

    atomic_store(&s_cmd, 0);
    atomic_store(&s_state, (int)ST_DISARMED);
    atomic_store(&s_stop_count, 0U);
    atomic_store(&s_stop_reason, (int)STOP_NONE);
    atomic_store(&s_rec, false);
    atomic_store(&s_drop, 0U);
    atomic_store(&s_auto_pending, BAL_AUTO_ARM_MS > 0U);

    s_log_q = xQueueCreateStatic(BAL_QUEUE_LEN, sizeof(bal_row_t), s_log_qstore, &s_log_qbuf);
    s_print_q = xQueueCreateStatic(PRINT_QUEUE_LEN, sizeof(bal_row_t), s_print_qstore, &s_print_qbuf);

    xTaskCreateStaticPinnedToCore(log_task, "log", SD_TASK_STACK, NULL, SD_TASK_PRIO,
                                  s_log_stack, &s_log_tcb, SD_TASK_CORE);
    xTaskCreateStaticPinnedToCore(print_task, "print", PRINT_TASK_STACK, NULL, PRINT_TASK_PRIO,
                                  s_print_stack, &s_print_tcb, PRINT_TASK_CORE);
    xTaskCreateStaticPinnedToCore(ctrl_task, "ctrl", CTRL_TASK_STACK, NULL, CTRL_TASK_PRIO,
                                  s_ctrl_stack, &s_ctrl_tcb, CTRL_TASK_CORE);
    xTaskCreateStaticPinnedToCore(key_task, "key", KEY_TASK_STACK, NULL, KEY_TASK_PRIO,
                                  s_key_stack, &s_key_tcb, KEY_TASK_CORE);

    print_help();
}
