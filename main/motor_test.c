/*
 * motor_test.c - test of 2 motors (AT8236) + 2 encoders, direction relative to the robot
 *
 * u (u_robot) > 0 means the robot moves FORWARD: left wheel CCW and right wheel CW,
 * each seen from outside its wheel. Command to the driver:
 *   uL_drv = SIGN_MOTOR_L * u,  uR_drv = SIGN_MOTOR_R * u
 * Wheel position relative to the robot:
 *   xL = SIGN_ENC_L * cntL * circumference / CPR,  xR = SIGN_ENC_R * cntR * circumference / CPR
 * All sign factors are verified (2026-11-28). The raw uL_drv/uR_drv and
 * cntL/cntR columns are still printed.
 *
 * Keyboard commands (type in idf.py monitor, no Enter):
 *   1 : direction test (u +1 then -1 = full speed, 4 s each)
 *   2 : PWM test       (u 0.05..0.70 forward, then -0.05..-0.70, 2 s per step)
 *   3 : manual encoder (motors off, turn both wheels by hand)
 *   4 : dead-zone test (u 0.01..0.10 forward then backward, 2 s per step)
 *   z : zero both encoder counts (when idle or in mode 3)
 *   h : help
 * While test 1/2/4 runs, ANY KEY stops both motors.
 *
 * The battery voltage (vbat) is read every 5 ms and averaged per output row.
 * v_mot = u * vbat is the ideal average voltage at the motor terminals (OUT1-OUT2).
 * Output columns are TAB-separated.
 *
 * Tasks:
 *   test  (core 1, 5 ms, xTaskDelayUntil): step sequence, motors, encoders, ADC. No printf.
 *   print (core 0): 20 Hz output from the queue.
 *   key   (core 0): read UART0, send commands to the test task.
 */
#include <inttypes.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>

#include "motor_test.h"
#include "twsbr_config.h"

#include "safe_io.h"
#include "motor.h"
#include "encoder.h"
#include "vbat.h"

#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define PI_F                (3.14159265f)
#define KEY_UART            UART_NUM_0

#define U_DIR_TEST          (1.0f)      /* direction test: full speed */

static const char *TAG = "motor_test";

static const float SIGN_MOTOR[MOTOR_COUNT] = { [MOTOR_L] = SIGN_MOTOR_L, [MOTOR_R] = SIGN_MOTOR_R };
static const float SIGN_ENC[MOTOR_COUNT]   = { [MOTOR_L] = SIGN_ENC_L,   [MOTOR_R] = SIGN_ENC_R };

/* ------------------------------------------------------------------ */
/* Test sequences (u relative to the robot)                           */
/* ------------------------------------------------------------------ */

typedef enum {
    MODE_IDLE = 0,
    MODE_DIR,
    MODE_PWM,
    MODE_MANUAL,
    MODE_DEADZONE,
} test_mode_t;

typedef struct {
    float    u;
    uint32_t ms;
} step_t;

/* 4 s glide so the wheels (about 530 rpm) stop before the direction reverses */
static const step_t DIR_STEPS[] = {
    { 0.0f,        1000 },
    { +U_DIR_TEST, 4000 },
    { 0.0f,        4000 },
    { -U_DIR_TEST, 4000 },
    { 0.0f,        3000 },
};

static const step_t PWM_STEPS[] = {
    { 0.0f,   1000 },
    { 0.05f,  2000 }, { 0.10f,  2000 }, { 0.15f,  2000 }, { 0.20f,  2000 },
    { 0.25f,  2000 }, { 0.30f,  2000 }, { 0.35f,  2000 }, { 0.40f,  2000 },
    { 0.45f,  2000 }, { 0.50f,  2000 }, { 0.55f,  2000 }, { 0.60f,  2000 },
    { 0.65f,  2000 }, { 0.70f,  2000 },
    { 0.0f,   3000 },
    { -0.05f, 2000 }, { -0.10f, 2000 }, { -0.15f, 2000 }, { -0.20f, 2000 },
    { -0.25f, 2000 }, { -0.30f, 2000 }, { -0.35f, 2000 }, { -0.40f, 2000 },
    { -0.45f, 2000 }, { -0.50f, 2000 }, { -0.55f, 2000 }, { -0.60f, 2000 },
    { -0.65f, 2000 }, { -0.70f, 2000 },
    { 0.0f,   3000 },
};

/* Dead zone: 1% steps up from rest, to find the smallest u that turns the wheels */
static const step_t DZ_STEPS[] = {
    { 0.0f,   1000 },
    { 0.01f,  2000 }, { 0.02f,  2000 }, { 0.03f,  2000 }, { 0.04f,  2000 }, { 0.05f,  2000 },
    { 0.06f,  2000 }, { 0.07f,  2000 }, { 0.08f,  2000 }, { 0.09f,  2000 }, { 0.10f,  2000 },
    { 0.0f,   3000 },
    { -0.01f, 2000 }, { -0.02f, 2000 }, { -0.03f, 2000 }, { -0.04f, 2000 }, { -0.05f, 2000 },
    { -0.06f, 2000 }, { -0.07f, 2000 }, { -0.08f, 2000 }, { -0.09f, 2000 }, { -0.10f, 2000 },
    { 0.0f,   3000 },
};

#define N_STEPS(a)  ((uint32_t)(sizeof(a) / sizeof((a)[0])))

/* ------------------------------------------------------------------ */
/* Output row                                                          */
/* ------------------------------------------------------------------ */

#define ROW_FIRST   0x01U
#define ROW_LAST    0x02U

typedef enum {
    END_NONE = 0,
    END_DONE,
    END_KEY,
    END_MOTOR_ERR,
    END_ENC_ERR,
} end_reason_t;

typedef struct {
    uint8_t  flags;
    uint8_t  mode;
    uint8_t  end_reason;
    uint8_t  step;
    uint32_t k;
    uint32_t t_ms;
    float    u;                     /* command relative to the robot */
    float    u_drv[MOTOR_COUNT];    /* command to the driver (raw) */
    float    vbat;                  /* battery voltage [V], mean since the previous row */
    float    v_mot;                 /* u * vbat [V] */
    int32_t  cnt[MOTOR_COUNT];      /* raw counts since the start of the test */
    float    x_mm[MOTOR_COUNT];     /* wheel travel relative to the robot (+ = forward) */
    float    rpm[MOTOR_COUNT];      /* wheel speed relative to the robot (+ = forward) */
} row_t;

/* ------------------------------------------------------------------ */
/* Static allocation and shared state                                  */
/* ------------------------------------------------------------------ */

static StaticQueue_t s_queue_buf;
static uint8_t s_queue_storage[PRINT_QUEUE_LEN * sizeof(row_t)];
static QueueHandle_t s_queue;

static StaticTask_t s_test_tcb;
static StackType_t s_test_stack[CTRL_TASK_STACK];
static StaticTask_t s_print_tcb;
static StackType_t s_print_stack[PRINT_TASK_STACK];
static StaticTask_t s_key_tcb;
static StackType_t s_key_stack[KEY_TASK_STACK];

static atomic_int s_cmd;        /* command from the key task, 0 = none */
static atomic_int s_mode;       /* active mode, written by the test task only */

/* ------------------------------------------------------------------ */

static const char *mode_name(int m)
{
    switch (m) {
    case MODE_DIR:      return "direction";
    case MODE_PWM:      return "PWM";
    case MODE_MANUAL:   return "manual encoder";
    case MODE_DEADZONE: return "dead zone";
    default:            return "idle";
    }
}

static const char *end_name(int r)
{
    switch (r) {
    case END_DONE:      return "done";
    case END_KEY:       return "stopped by key";
    case END_MOTOR_ERR: return "motor ERROR (LEDC)";
    case END_ENC_ERR:   return "encoder ERROR (PCNT)";
    default:            return "-";
    }
}

static void print_help(void)
{
    printf("\n# Commands (no Enter): 1=direction test  2=PWM test  3=manual encoder  4=dead-zone test"
           "  z=zero counts  h=help\n"
           "# u > 0 = robot forward (left CCW, right CW seen from outside the wheel).\n"
           "# While test 1/2/4 runs, any key stops the motors. In mode 3, z=zero, any other key=exit.\n");
}

/* Stop here and keep reporting the problem. Motors are forced off. */
static void halt_forever(const char *msg, esp_err_t err)
{
    (void)motor_stop_all();
    for (;;) {
        ESP_LOGE(TAG, "HALTED: %s (err=%s)", msg, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static float counts_to_mm(motor_side_t m, int32_t cnt)
{
    return SIGN_ENC[m] * ((float)cnt / ENC_COUNTS_PER_REV) * PI_F * WHEEL_DIAMETER_M * 1000.0f;
}

/* ------------------------------------------------------------------ */
/* Task test (core 1)                                                  */
/* ------------------------------------------------------------------ */

static void clear_encoders(void)
{
    (void)encoder_clear(MOTOR_L);
    (void)encoder_clear(MOTOR_R);
}

static void test_task(void *arg)
{
    (void)arg;
    test_mode_t mode = MODE_IDLE;
    const step_t *steps = NULL;
    uint32_t n_steps = 0;
    uint32_t step = 0;
    uint32_t tick_in_step = 0;
    uint32_t tick = 0;              /* ticks since the start of the test */
    uint32_t k = 0;                 /* output row number */
    uint32_t last_row_tick = 0;
    int32_t last_row_cnt[MOTOR_COUNT] = { 0, 0 };
    int32_t adc_sum = 0;            /* sum of raw ADC values since the previous row */
    uint32_t adc_n = 0;
    float vbat_last = 0.0f;

    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CTRL_PERIOD_MS));

        int cmd = atomic_exchange(&s_cmd, 0);

        if (mode == MODE_IDLE) {
            if (cmd == 'z') {
                clear_encoders();
            } else if (cmd == '1' || cmd == '2' || cmd == '3' || cmd == '4') {
                switch (cmd) {
                case '1': mode = MODE_DIR;      steps = DIR_STEPS; n_steps = N_STEPS(DIR_STEPS); break;
                case '2': mode = MODE_PWM;      steps = PWM_STEPS; n_steps = N_STEPS(PWM_STEPS); break;
                case '4': mode = MODE_DEADZONE; steps = DZ_STEPS;  n_steps = N_STEPS(DZ_STEPS);  break;
                default:  mode = MODE_MANUAL;   steps = NULL;      n_steps = 0U;                 break;
                }
                step = 0;
                tick_in_step = 0;
                tick = 0;
                k = 0;
                last_row_tick = 0;
                last_row_cnt[MOTOR_L] = 0;
                last_row_cnt[MOTOR_R] = 0;
                adc_sum = 0;
                adc_n = 0;
                (void)motor_stop_all();
                clear_encoders();
                atomic_store(&s_mode, (int)mode);
                cmd = 0;    /* the start command has been used */
            } else {
                continue;   /* idle: nothing to do */
            }
        }

        /* --- test running --- */
        end_reason_t end = END_NONE;

        if (cmd != 0) {
            if (mode == MODE_MANUAL && cmd == 'z') {
                clear_encoders();
                last_row_cnt[MOTOR_L] = 0;
                last_row_cnt[MOTOR_R] = 0;
            } else {
                end = END_KEY;
            }
        }

        int32_t cnt[MOTOR_COUNT] = { 0, 0 };
        for (int m = 0; m < MOTOR_COUNT; m++) {
            if (encoder_get((motor_side_t)m, &cnt[m]) != ESP_OK && end == END_NONE) {
                end = END_ENC_ERR;
            }
        }

        int raw = 0;
        if (vbat_read_raw(&raw) == ESP_OK) {
            adc_sum += raw;
            adc_n++;
        }

        /* next step */
        float u = 0.0f;
        if (mode != MODE_MANUAL && end == END_NONE) {
            if (tick_in_step * CTRL_PERIOD_MS >= steps[step].ms) {
                step++;
                tick_in_step = 0;
            }
            if (step >= n_steps) {
                end = END_DONE;
            } else {
                u = steps[step].u;
            }
        }
        if (u > MOTOR_TEST_U_MAX) {
            u = MOTOR_TEST_U_MAX;
        } else if (u < -MOTOR_TEST_U_MAX) {
            u = -MOTOR_TEST_U_MAX;
        }
        if (end != END_NONE) {
            u = 0.0f;
        }

        float u_drv[MOTOR_COUNT];
        for (int m = 0; m < MOTOR_COUNT; m++) {
            u_drv[m] = SIGN_MOTOR[m] * u + 0.0f;    /* + 0.0f: avoid -0.000 in the output */
            if (motor_set((motor_side_t)m, u_drv[m], NULL) != ESP_OK) {
                (void)motor_stop_all();
                if (end == END_NONE) {
                    end = END_MOTOR_ERR;
                }
                u = 0.0f;
                u_drv[MOTOR_L] = 0.0f;
                u_drv[MOTOR_R] = 0.0f;
                break;
            }
        }

        const bool first = (tick == 0U);
        const bool due = ((tick - last_row_tick) >= PRINT_DECIM);
        if (first || due || end != END_NONE) {
            if (adc_n > 0U) {
                vbat_last = vbat_raw_to_bat_v((float)adc_sum / (float)adc_n);
            }
            adc_sum = 0;
            adc_n = 0;

            row_t r = {
                .flags = (uint8_t)((first ? ROW_FIRST : 0U) | ((end != END_NONE) ? ROW_LAST : 0U)),
                .mode = (uint8_t)mode,
                .end_reason = (uint8_t)end,
                .step = (uint8_t)step,
                .k = k++,
                .t_ms = tick * CTRL_PERIOD_MS,
                .u = u,
                .vbat = vbat_last,
                .v_mot = u * vbat_last,
            };
            const uint32_t dticks = tick - last_row_tick;
            for (int m = 0; m < MOTOR_COUNT; m++) {
                r.u_drv[m] = u_drv[m];
                r.cnt[m] = cnt[m];
                r.x_mm[m] = counts_to_mm((motor_side_t)m, cnt[m]);
                if (dticks > 0U) {
                    const float dt_s = (float)(dticks * CTRL_PERIOD_MS) * 0.001f;
                    r.rpm[m] = SIGN_ENC[m] * ((float)(cnt[m] - last_row_cnt[m]) / ENC_COUNTS_PER_REV)
                               / dt_s * 60.0f + 0.0f;
                } else {
                    r.rpm[m] = 0.0f;
                }
                last_row_cnt[m] = cnt[m];
            }
            (void)xQueueSend(s_queue, &r, 0);
            last_row_tick = tick;
        }

        tick++;
        tick_in_step++;

        if (end != END_NONE) {
            (void)motor_stop_all();
            mode = MODE_IDLE;
            atomic_store(&s_mode, (int)MODE_IDLE);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Task print (core 0)                                                 */
/* ------------------------------------------------------------------ */

static void print_task(void *arg)
{
    (void)arg;
    row_t r;
    for (;;) {
        if (xQueueReceive(s_queue, &r, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (r.flags & ROW_FIRST) {
            printf("\n# start %s test (2 motors, u > 0 = robot forward)\n", mode_name(r.mode));
            printf("k\tt_ms\tstep\tu\tuL_drv\tuR_drv\tvbat\tv_mot\tcntL\tcntR\txL_mm\txR_mm\trpmL\trpmR\n");
        }
        printf("%" PRIu32 "\t%" PRIu32 "\t%u\t%.3f\t%.3f\t%.3f\t%.2f\t%.2f\t%" PRId32 "\t%" PRId32
               "\t%.2f\t%.2f\t%.1f\t%.1f\n",
               r.k, r.t_ms, (unsigned)r.step, (double)r.u,
               (double)r.u_drv[MOTOR_L], (double)r.u_drv[MOTOR_R],
               (double)r.vbat, (double)r.v_mot,
               r.cnt[MOTOR_L], r.cnt[MOTOR_R],
               (double)r.x_mm[MOTOR_L], (double)r.x_mm[MOTOR_R],
               (double)r.rpm[MOTOR_L], (double)r.rpm[MOTOR_R]);
        if (r.flags & ROW_LAST) {
            printf("# %s test ended: %s. Motors off.\n", mode_name(r.mode), end_name(r.end_reason));
            printf("# left : count=%" PRId32 " (%.4f turns), xL=%.2f mm\n",
                   r.cnt[MOTOR_L], (double)((float)r.cnt[MOTOR_L] / ENC_COUNTS_PER_REV),
                   (double)r.x_mm[MOTOR_L]);
            printf("# right: count=%" PRId32 " (%.4f turns), xR=%.2f mm\n",
                   r.cnt[MOTOR_R], (double)((float)r.cnt[MOTOR_R] / ENC_COUNTS_PER_REV),
                   (double)r.x_mm[MOTOR_R]);
            print_help();
        }
    }
}

/* ------------------------------------------------------------------ */
/* Task key (core 0)                                                   */
/* ------------------------------------------------------------------ */

static void key_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint8_t c = 0;
        if (uart_read_bytes(KEY_UART, &c, 1, portMAX_DELAY) != 1) {
            continue;
        }
        const int mode = atomic_load(&s_mode);
        if (mode == MODE_IDLE) {
            if (c == '1' || c == '2' || c == '3' || c == '4' || c == 'z') {
                atomic_store(&s_cmd, (int)c);
                if (c == 'z') {
                    printf("# both encoder counts zeroed\n");
                }
            } else if (c == '\r' || c == '\n') {
                /* ignore Enter when idle */
            } else {
                print_help();
            }
        } else {
            /* Test running: every key is passed on, the test task decides */
            atomic_store(&s_cmd, (int)c);
        }
    }
}

/* ------------------------------------------------------------------ */

void motor_test_run(void)
{
    /* First step: all motor pins LOW, SD CS HIGH */
    safe_outputs_init();

    ESP_LOGI(TAG, "Test of 2 motors + 2 encoders. Robot on a stand, both wheels off the ground.");
    ESP_LOGI(TAG, "PWM %u Hz, %u bit, slow decay. |u| max %.2f.",
             (unsigned)MOTOR_PWM_FREQ_HZ, (unsigned)MOTOR_PWM_RES_BITS, (double)MOTOR_TEST_U_MAX);
    ESP_LOGI(TAG, "Signs: SIGN_MOTOR_L=%+.0f SIGN_ENC_L=%+.0f (verified), "
             "SIGN_MOTOR_R=%+.0f SIGN_ENC_R=%+.0f (verified).",
             (double)SIGN_MOTOR_L, (double)SIGN_ENC_L, (double)SIGN_MOTOR_R, (double)SIGN_ENC_R);
    ESP_LOGI(TAG, "Encoder: %.1f counts/wheel turn (11 PPR x 1:%.1f x4). "
             "Wheel D=%.1f mm, circumference=%.2f mm.",
             (double)ENC_COUNTS_PER_REV, (double)ENC_GEAR_RATIO, (double)(WHEEL_DIAMETER_M * 1000.0f),
             (double)(PI_F * WHEEL_DIAMETER_M * 1000.0f));

    esp_err_t err = motor_init();
    if (err != ESP_OK) {
        halt_forever("motor init (LEDC) failed", err);
    }
    err = encoder_init();
    if (err != ESP_OK) {
        halt_forever("encoder init (PCNT) failed", err);
    }
    err = vbat_init();
    if (err != ESP_OK) {
        halt_forever("battery ADC init failed", err);
    }
    {
        int32_t sum = 0;
        int n = 0;
        for (int i = 0; i < 64; i++) {
            int raw = 0;
            if (vbat_read_raw(&raw) == ESP_OK) {
                sum += raw;
                n++;
            }
        }
        const float raw_avg = (n > 0) ? (float)sum / (float)n : 0.0f;
        ESP_LOGI(TAG, "Battery: raw ADC=%.0f, pin=%.3f V, VM=%.2f V (ratio %.2f, calibration %s)",
                 (double)raw_avg, (double)vbat_raw_to_pin_v(raw_avg), (double)vbat_raw_to_bat_v(raw_avg),
                 (double)VBAT_DIVIDER_RATIO, vbat_cali_from_efuse() ? "eFuse" : "Vref default");
    }
    err = uart_driver_install(KEY_UART, KEY_UART_RX_BUF, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        halt_forever("keyboard UART init failed", err);
    }

    atomic_store(&s_cmd, 0);
    atomic_store(&s_mode, (int)MODE_IDLE);

    s_queue = xQueueCreateStatic(PRINT_QUEUE_LEN, sizeof(row_t), s_queue_storage, &s_queue_buf);

    xTaskCreateStaticPinnedToCore(print_task, "print", PRINT_TASK_STACK, NULL, PRINT_TASK_PRIO,
                                  s_print_stack, &s_print_tcb, PRINT_TASK_CORE);
    xTaskCreateStaticPinnedToCore(test_task, "test", CTRL_TASK_STACK, NULL, CTRL_TASK_PRIO,
                                  s_test_stack, &s_test_tcb, CTRL_TASK_CORE);
    xTaskCreateStaticPinnedToCore(key_task, "key", KEY_TASK_STACK, NULL, KEY_TASK_PRIO,
                                  s_key_stack, &s_key_tcb, KEY_TASK_CORE);

    print_help();
}
