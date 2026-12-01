/*
 * twsbr_config.h
 *
 * The only place where pins, sign factors and timing constants are defined.
 * Pins follow the PCB schematic (DIFFERENT from Table 3.3 of the proposal).
 */
#pragma once

#include "driver/gpio.h"

/* ------------------------------------------------------------------ */
/* Select the program to build (only one app_main is active)          */
/* ------------------------------------------------------------------ */

#define TWSBR_APP_IMU_TEST      1   /* imu_test.c   */
#define TWSBR_APP_MOTOR_TEST    2   /* motor_test.c */
#define TWSBR_APP_SD_TEST       3   /* sd_test.c    */
#define TWSBR_APP_BALANCE_TEST  4   /* balance_test.c */

#define TWSBR_APP               TWSBR_APP_BALANCE_TEST

/* ------------------------------------------------------------------ */
/* Pin                                                               */
/* ------------------------------------------------------------------ */

/* Motor (AT8236). In the IMU and SD tests they are only forced LOW at start-up. */
#define PIN_MOTOR_L_IN1     GPIO_NUM_25
#define PIN_MOTOR_L_IN2     GPIO_NUM_26
#define PIN_MOTOR_R_IN1     GPIO_NUM_27
#define PIN_MOTOR_R_IN2     GPIO_NUM_14   /* May spin the motor during reset/boot. NOT decided yet. */

/* Encoders. E1 = left motor, E2 = right motor (both verified 2026-11-28). */
#define PIN_ENC1_A          GPIO_NUM_34
#define PIN_ENC1_B          GPIO_NUM_35
#define PIN_ENC2_A          GPIO_NUM_36
#define PIN_ENC2_B          GPIO_NUM_39

/* microSD (SPI3/VSPI). Module with its own regulator, powered from 5 V. Other tests only force CS HIGH. */
#define PIN_SD_SCK          GPIO_NUM_18
#define PIN_SD_MISO         GPIO_NUM_19
#define PIN_SD_MOSI         GPIO_NUM_23
#define PIN_SD_CS           GPIO_NUM_4

/* Supply voltage ADC. Not used in the IMU test. */
#define PIN_VBAT_ADC        GPIO_NUM_32

/* MPU6050 */
#define PIN_I2C_SDA         GPIO_NUM_21
#define PIN_I2C_SCL         GPIO_NUM_22
#define PIN_MPU_INT         GPIO_NUM_13

/* ------------------------------------------------------------------ */
/* I2C / MPU6050                                                       */
/* ------------------------------------------------------------------ */

#define TWSBR_I2C_PORT              0
#define TWSBR_I2C_SCL_HZ            400000U
#define TWSBR_I2C_TIMEOUT_MS        2

#define MPU6050_I2C_ADDR            0x68

/* 1 = run the gyro diagnostic once at start-up (imu_diag.c), 0 = skip */
#define IMU_RUN_GYRO_DIAG           1

/* Accepted WHO_AM_I values. The first GY-521 module answered 0x70 (MPU-6500). */
#define MPU_WHO_AM_I_MPU6050        0x68
#define MPU_WHO_AM_I_MPU6500        0x70

/* ------------------------------------------------------------------ */
/* IMU sign factors (VERIFIED with the tilt test, 2026-11-27)         */
/* MPU6050 +X points to the back of the robot.                       */
/*   phi_acc = atan2f(SX*ax, SZ*az)                                    */
/*   omega   = SY*(gy - bias_gy)                                       */
/*   yaw     = SYAW*(gz - bias_gz)                                     */
/* Do not flip them before the raw tilt-test data is reported.       */
/* ------------------------------------------------------------------ */

#define SIGN_SX             (1.0f)
#define SIGN_SY             (-1.0f)
#define SIGN_SZ             (1.0f)
#define SIGN_SYAW           (1.0f)

/* ------------------------------------------------------------------ */
/* Motors and encoders                                                 */
/* u_drv > 0 means AT8236 "Forward" mode (OUT1=H, OUT2=L).           */
/* u_drv < 0 means AT8236 "Reverse" mode (OUT1=L, OUT2=H).           */
/*   u_drv   = SIGN_MOTOR_x * u_robot   (u_robot > 0 = robot forward)  */
/*   x_robot = SIGN_ENC_x   * count                                    */
/* Left motor VERIFIED (2026-11-28), seen from outside the wheel:     */
/*   u_drv = +1 -> wheel CW  (robot backward), count decreases         */
/*   u_drv = -1 -> wheel CCW (robot forward),  count increases         */
/*   wheel turned CCW by hand (forward)       -> count increases        */
/* Encoder E1 (GPIO34/35) is confirmed to belong to the left motor.  */
/* ------------------------------------------------------------------ */

#define SIGN_MOTOR_L        (-1.0f)     /* verified 2026-11-28 */
#define SIGN_ENC_L          (1.0f)      /* verified 2026-11-28 */

/* Right motor VERIFIED (2026-11-28, two-motor test), seen from outside the wheel:
 *   u_drv = +1 -> wheel CW  (robot forward),  count decreases
 *   u_drv = -1 -> wheel CCW (robot backward), count increases
 * At u = -0.05 only the left wheel turned and only the E1 count changed, so E2 = right. */
#define SIGN_MOTOR_R        (1.0f)      /* verified 2026-11-28 */
#define SIGN_ENC_R          (-1.0f)     /* verified 2026-11-28 */

/* PWM: LEDC 20 kHz, 11 bit (80 MHz / 20 kHz = 4000 >= 2048). Slow-decay mode. */
#define MOTOR_PWM_FREQ_HZ       20000U
#define MOTOR_PWM_RES_BITS      11U
#define MOTOR_PWM_MAX_DUTY      (1U << MOTOR_PWM_RES_BITS)  /* 2048 = 100% on the ESP32 LEDC */

/* |u_drv| limit for the tests. The direction test uses u = 1 (full 12.6 V, 12 V motor). */
#define MOTOR_TEST_U_MAX        (1.0f)

/* JGB37-520 encoder: 11 PPR on the motor shaft, gear 1:18.8, quadrature x4.
 * Counts per wheel revolution = 11 * 18.8 * 4 = 827.2.
 * Verified 2026-11-28 by turning the wheel by hand: 1 turn = 822, 10 turns = 8243
 * (1:19 would give 836 / 8360). */
#define ENC_PPR_MOTOR           11.0f
#define ENC_GEAR_RATIO          18.8f
#define ENC_QUAD                4.0f
#define ENC_COUNTS_PER_REV      (ENC_PPR_MOTOR * ENC_GEAR_RATIO * ENC_QUAD)
#define ENC_GLITCH_NS           1000U   /* pulses < 1 us are ignored */

#define WHEEL_DIAMETER_M        (0.0675f)

/* Battery voltage (AT8236 VM) through the divider on the driver module to GPIO32 (ADC1 CH4).
 * Measured: 12.6 V -> 1.15 V; 11.1 V -> 1.01 V; 9 V -> 0.82 V; 12.56 V -> 1.13 V
 * (nominal ratio 11, same as the Yahboom example 3.3*11/4096).
 * One-point calibration 2026-11-28: ESP32 12.55 V vs multimeter 12.46 V
 * -> 11 * 12.46 / 12.55 = 10.92. */
#define VBAT_DIVIDER_RATIO      (10.92f)
#define VBAT_DEFAULT_VREF_MV    1100U   /* only used if the ESP32 eFuse holds no calibration */

/* ------------------------------------------------------------------ */
/* Timing and complementary filter                                   */
/* ------------------------------------------------------------------ */

#define CTRL_PERIOD_MS      5           /* control task period */
#define CF_TS               (0.005f)    /* Ts [s], must match CTRL_PERIOD_MS */
#define CF_TAU              (0.5f)      /* tau [s], provisional value */

/* Print 1 of every PRINT_DECIM samples: 200 Hz / 10 = 20 Hz */
#define PRINT_DECIM         10U

/* ------------------------------------------------------------------ */
/* microSD (SD and balance tests)                                      */
/* The control task never writes to the SD card. Every sample goes into */
/* a queue and the logger task writes it in blocks, so card write delays */
/* (can be >100 ms) do not disturb the 5 ms period.                     */
/* ------------------------------------------------------------------ */

#define SD_MOUNT_POINT          "/sdcard"
/* 20 MHz failed (2026-11-28): init at 400 kHz worked, but re-reading the SCR after
 * the clock switch gave ESP_ERR_INVALID_CRC (signal integrity of the module/wiring).
 * The data rate is only ~25 kB/s, so 5 MHz is more than enough. */
#define SD_SPI_FREQ_KHZ         5000
#define SD_QUEUE_LEN            800U    /* 800 samples = 4 s at 200 Hz */
#define SD_WRITE_ROWS           100U    /* write() every 100 rows = 0.5 s */
#define SD_FSYNC_MS             2000U   /* fsync every 2 s: at most ~2 s of data lost on power loss */
#define SD_STATUS_MS            1000U   /* logger status to the monitor */
#define SD_BUF_BYTES            16384U  /* > 100 rows x ~110 bytes */

/* ------------------------------------------------------------------ */
/* Balance test: PD angle + PI velocity (= P velocity + P position)  */
/*   V_pd = KP*(phi_hat - PHI0) + KD*omega                             */
/*   V_pi = KV*v_f + KX*sat(x, +-X_LIM)     (positive feedback)        */
/*   V    = sat(V_pd + V_pi, +-V_MAX),  u = V / vbat                   */
/* All signs: + = forward / leaning forward (CLAUDE.md convention).  */
/* Gains found by hand tuning (rough). Yahboom reference converted to  */
/* these units: KP~0.42 V/deg, KD~0.053 V/dps, KV~18 V/(m/s), KX~18 V/m */
/* (motor 1:30, fast decay; rough reference only).                     */
/* ------------------------------------------------------------------ */

#define BAL_PHI0_DEG            (0.0f)      /* mechanical balance angle, NOT measured yet */
#define BAL_KP_V_PER_DEG        (0.75f)     // 0.75
#define BAL_KD_V_PER_DPS        (0.04f)     // 0.04
#define BAL_KV_V_PER_MPS        (2.0f)      // 2.0    /* 0 = PI off (tuning step 1) */
#define BAL_KX_V_PER_M          (2.5f)      // 2.5

#define BAL_V_MAX               (10.0f)     /* max |V| to the motors [V] */
#define BAL_X_LIM_M             (0.5f)      /* x fed to the PI is limited (anti-windup) */
#define BAL_V_FILT_A            (0.84f)     /* velocity low-pass as in Yahboom (tau ~26 ms) */

/* Start and stop */
#define BAL_AUTO_ARM_MS         3000U       /* auto ARM once, this many ms after the control task
                                               starts (after calibration). 0 = press 'a'.
                                               Any key during the countdown cancels it. */
#define BAL_PHI_START_DEG       (5.0f)      /* |phi-PHI0| below this for START_HOLD -> RUN */
#define BAL_START_HOLD_MS       500U
#define BAL_PHI_STOP_DEG        (45.0f)     /* |phi-PHI0| above this -> motors off */
#define BAL_X_STOP_M            (7.5f)      /* robot runs further than this -> motors off */
#define BAL_VBAT_MIN_V          (10.5f)     /* LiPo 3S, 3.5 V/cell */
#define BAL_VBAT_LOW_MS         1000U       /* vbat below the limit for this long -> motors off */
#define BAL_VBAT_FILT_A         (0.99f)     /* vbat low-pass per 5 ms (tau ~0.5 s) */
#define BAL_I2C_ERR_STOP        2U          /* consecutive I2C errors -> motors off */

/* Log and monitor */
#define BAL_QUEUE_LEN           400U        /* 2 s at 200 Hz */
#define BAL_BUF_BYTES           24576U
#define BAL_PRINT_DECIM         20U         /* monitor 200 Hz / 20 = 10 Hz */

/* ------------------------------------------------------------------ */
/* Gyro bias calibration                                               */
/* ------------------------------------------------------------------ */

#define CAL_N_SAMPLES           2000
#define CAL_PERIOD_MS           1       /* = sensor ODR 1 kHz, about 2 s in total */
#define CAL_GYRO_RANGE_MAX_DPS  (2.0f)  /* max-min of each gyro axis during calibration */
#define CAL_ACC_RANGE_MAX_G     (0.10f) /* max-min of each accel axis during calibration */
#define CAL_RETRY_DELAY_MS      1000

/* ------------------------------------------------------------------ */
/* Task                                                               */
/* ------------------------------------------------------------------ */

#define CTRL_TASK_CORE          1
#define CTRL_TASK_PRIO          20
#define CTRL_TASK_STACK         4096

#define PRINT_TASK_CORE         0
#define PRINT_TASK_PRIO         5
#define PRINT_TASK_STACK        4096
#define PRINT_QUEUE_LEN         8

/* microSD logger task (SD and balance tests) */
#define SD_TASK_CORE            0
#define SD_TASK_PRIO            5
#define SD_TASK_STACK           4096

/* Keyboard reader task (motor, SD and balance tests) */
#define KEY_TASK_CORE           0
#define KEY_TASK_PRIO           4
#define KEY_TASK_STACK          3072
#define KEY_UART_RX_BUF         256     /* must be > UART FIFO (128 bytes) */
