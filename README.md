# Testing-TWSBR: hardware test programs

This project holds two test programs. `main/main.c` holds `app_main` and runs one
of them, selected in `main/twsbr_config.h`:

```c
#define TWSBR_APP   TWSBR_APP_IMU_TEST     /* MPU6050 + complementary filter */
#define TWSBR_APP   TWSBR_APP_MOTOR_TEST   /* both motors + both encoders    */
#define TWSBR_APP   TWSBR_APP_SD_TEST      /* IMU data logged to microSD     */
#define TWSBR_APP   TWSBR_APP_BALANCE_TEST /* PD angle + PI velocity/position */
```

The IMU test is described first; the motor test is in
[Motor and encoder test](#motor-and-encoder-test).

## IMU test: MPU6050 + complementary filter

Test firmware to check the **orientation and sign conventions** of the MPU6050 on
the TWSBR before identification data acquisition. This program contains no motor,
encoder, or microSD code. Result (2026-11-27): all criteria passed, signs
SX=+1, SZ=+1, SY=-1, SYAW=+1 verified.

- Platform: ESP32 DevKit V1, ESP-IDF v6.0.2, FreeRTOS 1000 Hz
- Build and flash are done by the project owner.

## Safety

- **Motor battery disconnected**, USB power only.
- First step of `app_main`: GPIO 25, 26, 27, 14 output LOW; GPIO 4 (SD CS) HIGH.
- GPIO14 is still at risk during reset/boot (before `app_main`). Status: not decided yet.

## Wiring

| Signal | GPIO |
|---|---|
| SDA / SCL (400 kHz, address 0x68) | 21 / 22 |
| MPU6050 INT (data-ready, rising edge) | 13 |

All pins and sign factors are defined in [main/twsbr_config.h](main/twsbr_config.h).

## Sensor chip

The board is a GY-521 ("MPU-6050" silkscreen), but the chip answers
**WHO_AM_I = 0x70**, which is the MPU-6500 ID (RM-MPU-6500A, register 117).
The firmware accepts:

| WHO_AM_I | Chip | Extra configuration |
|---|---|---|
| 0x68 | MPU6050 | none |
| 0x70 | MPU-6500 | ACCEL_CONFIG2 = 0x02 |

Any other value halts the program and prints the value every 1 s.

## Sensor configuration

| Register | Value | Meaning |
|---|---|---|
| PWR_MGMT_1 (0x6B) | 0x01 | wake up, auto/PLL clock |
| SMPLRT_DIV (0x19) | 0 | 1 kHz sample rate |
| CONFIG (0x1A) | DLPF_CFG=2 | gyro DLPF (see table below) |
| GYRO_CONFIG (0x1B) | 0x08 | ±500 dps, 65.5 LSB/dps (MPU-6500: FCHOICE_B=00) |
| ACCEL_CONFIG (0x1C) | 0x00 | ±2 g, 16384 LSB/g |
| ACCEL_CONFIG2 (0x1D) | 0x02 | **MPU-6500 only**: accel DLPF A_DLPF_CFG=2 |
| INT_PIN_CFG (0x37) | 0x00 | active high, push-pull, 50 µs pulse |
| INT_ENABLE (0x38) | 0x01 | data-ready |

Resulting filters (Fs = 1 kHz for both):

| Chip | Gyro bandwidth / delay | Accel bandwidth / delay |
|---|---|---|
| MPU6050 | 98 Hz / 2.8 ms | 94 Hz / 3.0 ms |
| MPU-6500 | 92 Hz / 3.9 ms | 92 Hz / 7.8 ms |

Without ACCEL_CONFIG2 the MPU-6500 accel bandwidth would be 460 Hz (reset value),
above the 100 Hz Nyquist frequency at Ts = 5 ms.

Data is read as a 14-byte burst starting at 0x3B in a single I2C transaction.

Because the sensor runs at 1 kHz and the loop at 200 Hz, `int_count` increases by
about 5 per control iteration (about 50 per CSV line).

## Processing

```
phi_acc = atan2f(SX*ax, SZ*az)          SX = +1, SZ = +1
omega   = SY*(gy - bias_gy)             SY = -1
yaw     = SYAW*(gz - bias_gz)           SYAW = +1
phi_hat = a*(phi_hat + Ts*omega) + (1-a)*phi_acc
a = tau/(tau+Ts),  Ts = 0.005 s,  tau = 0.5 s (provisional)
```

- `phi_hat` is initialized with the first `phi_acc`.
- The gyro bias is computed from 2000 samples (1 ms per sample, about 2 s) at rest.
  Calibration is rejected and repeated if the range (max−min) of any gyro axis
  exceeds 2 dps or of any accel axis exceeds 0.1 g.
- At start-up, TEMP_OUT is read once and converted with both formulas
  (MPU6050: raw/340 + 36.53; MPU-6500: raw/333.87 + 21) as extra evidence of the
  chip identity.

## Output

Output goes over USB serial at 115200 baud. Open the Device Monitor. To save it to a
file on the laptop, press **Ctrl+T then Ctrl+L** in the monitor (press again to stop).

After calibration, the CSV header is printed once, then one line every 50 ms (20 Hz):

```
k,t_us,ax,ay,az,gx,gy,gz,phi_acc_deg,omega_dps,yaw_dps,phi_hat_deg,dt_us,int_count,i2c_err
```

| Column | Meaning |
|---|---|
| k | control task iteration index (increases by 10 per line) |
| t_us | iteration start time, `esp_timer_get_time()` |
| ax, ay, az | accel [g], raw sensor frame, no sign factors |
| gx, gy, gz | gyro [dps], raw sensor frame, no bias or sign factors |
| phi_acc_deg | angle from the accelerometer [°] |
| omega_dps | pitch rate, bias- and sign-corrected [°/s] |
| yaw_dps | yaw rate, bias- and sign-corrected [°/s] |
| phi_hat_deg | complementary filter output [°] |
| dt_us | difference between `t_us` and the previous iteration |
| int_count | total number of data-ready INT pulses |
| i2c_err | total number of failed I2C transactions |

## Test procedure (pass criteria)

Before starting, make sure the motor battery is disconnected. During calibration
(about 2 s after reset), hold the robot upright and still.

0. **Chip identity.** The log shows the WHO_AM_I value and chip name. In the
   "Cek suhu" lines, the formula marked `<- dipakai` should give a plausible die
   temperature (room temperature plus a few degrees, roughly 28–40 °C). At room
   temperature the raw value is negative for an MPU6050 and positive for an
   MPU-6500. If the used formula gives an implausible value, report the raw value.
1. **Upright, at rest.** `az` is about +1 g, and `phi_hat_deg` is stable (no drift).
2. **Tilt forward.** `phi_acc_deg` and `phi_hat_deg` increase, `ax` is positive,
   `omega_dps` is positive while moving.
3. **Tilt backward.** Opposite of step 2: phi decreases, `ax` is negative,
   `omega_dps` is negative while moving.
4. **Rotate counterclockwise as seen from above.** `gz` and `yaw_dps` are positive.
5. **Timing and bus.** `dt_us` is about 5000, `i2c_err` = 0, and `int_count` keeps increasing.

**If a sign does not match:** save the log (Ctrl+T Ctrl+L) and report the raw data
(`ax, az, gy, gz` and the motion performed). **Do not flip the sign right away**
in `twsbr_config.h`.

## Motor and encoder test

Tests **both** motors through the AT8236 and both encoders together. The command
`u` is **relative to the robot**: `u > 0` means the robot moves forward, so the
left wheel turns CCW and the right wheel turns CW (each seen from outside its
wheel). No IMU or SD code runs.

| Side | IN1/IN2 | Encoder | SIGN_MOTOR | SIGN_ENC | Status |
|---|---|---|---|---|---|
| Left | 25, 26 | E1, GPIO34/35 | -1 | +1 | verified 2026-11-28 |
| Right | 27, 14 | E2, GPIO36/39 | +1 | -1 | verified 2026-11-28 |

Right motor, verified with the two-motor test: u_drv = +1 turns the right wheel
CW (robot forward) and the count decreases. At u = -0.05 only the left wheel
turned and only the E1 count changed, so E2 is the right encoder.

Measured asymmetry (wheels free, 12.4 V): each motor is about 3% faster and has
a slightly lower dead zone (5% vs 6%) when its own u_drv > 0. Because the motors
are mirrored, the right wheel is faster when the robot moves forward and the left
wheel is faster when it moves backward.

### Safety

- Put the robot on a stand with both wheels off the ground.
- All motor pins are LOW before anything else runs. Both motors are stopped
  (IN1 = IN2 = 0, glide) at the end of every test and on any error.
- The direction test runs at full speed (|u| = 1, 12.6 V on a 12 V motor).
  There is a 4 s glide between directions so the wheels stop before reversing.
- During tests 1, 2 and 4, **any key stops both motors** within 5 ms.
- GPIO14 (right IN2) may briefly spin the right motor during boot.

### Drive (slow decay, LEDC 20 kHz, 11 bit)

Per motor, with `u_drv = SIGN_MOTOR x u`:

| u_drv | IN1 | IN2 | AT8236 mode |
|---|---|---|---|
| > 0 | 1 | PWM, duty (1 - u_drv) | Forward PWM, slow decay |
| < 0 | PWM, duty (1 - \|u_drv\|) | 1 | Reverse PWM, slow decay |
| 0 | 0 | 0 | Glide (motor off) |

Left motor, verified (seen from outside the wheel): u_drv = +1 turns the wheel
CW (robot backward) and the count decreases; turning it CCW by hand (robot
forward) increases the count.

### Battery voltage

GPIO32 (ADC1 channel 4) reads VM through the divider on the driver module.
Measured: 12.6 V -> 1.15 V, 11.1 V -> 1.01 V, 9 V -> 0.82 V, 12.56 V -> 1.13 V,
so the nominal ratio is 11. After a one-point calibration against a multimeter
(ESP32 12.55 V, meter 12.46 V) `VBAT_DIVIDER_RATIO` = 10.92. ADC oneshot, 6 dB
attenuation, line-fitting calibration from eFuse. The value is logged once at
start-up and averaged over each output row (10 samples).

To check `v_mot` with a multimeter, measure DC volts **across the motor terminals
(OUT1 and OUT2)**, not at IN1/IN2. IN1/IN2 are 3.3 V logic inputs from the ESP32.

### Encoder

PCNT quadrature x4 (one unit per encoder), glitch filter 1 us. Counts per wheel
revolution = 11 PPR x 18.8 (gear) x 4 = **827.2**. Verified by hand on the left
wheel: 1 turn = 822, 10 turns = 8243 counts (a 1:19 gear would give 836 / 8360).
Wheel diameter 67.5 mm, circumference 212.06 mm.

### Keyboard commands

Type in `idf.py monitor` (no Enter needed):

| Key | Action |
|---|---|
| `1` | Direction test at full speed: u +1 for 4 s, glide 4 s, -1 for 4 s |
| `2` | PWM test: u 0.05 to 0.70 in steps of 0.05 (2 s each), glide 3 s, then -0.05 to -0.70 |
| `3` | Manual encoder: motors off, turn the wheels by hand. `z` zeroes the counts, any other key exits |
| `4` | Dead-zone test: u 0.01 to 0.10 in steps of 0.01 (2 s each), glide 3 s, then -0.01 to -0.10 |
| `z` | Zero both encoder counts (when idle) |
| `h` | Help |

### Output

Tab-separated rows at 20 Hz, starting with `# mulai tes ...` and ending with
`# tes ... berakhir` plus a per-wheel summary. Read with
`pandas.read_csv(f, sep='\t', comment='#')`.

| Column | Meaning |
|---|---|
| `k`, `t_ms` | row index, time since test start [ms] |
| `step` | step index in the test sequence |
| `u` | command relative to the robot (+ = forward) |
| `uL_drv`, `uR_drv` | command sent to each driver channel (raw driver direction) |
| `vbat` | battery voltage [V], averaged since the previous row |
| `v_mot` | u x vbat, ideal average motor voltage [V] |
| `cntL`, `cntR` | raw encoder counts since test start |
| `xL_mm`, `xR_mm` | wheel travel relative to the robot (+ = forward) |
| `rpmL`, `rpmR` | wheel speed relative to the robot (+ = forward), over 50 ms |

### Test procedure

1. **Direction (`1`).** With u = +1, check from outside each wheel: left should
   turn CCW and right CW (robot forward). Both `rpmL` and `rpmR` should be
   positive. Then u = -1 should reverse both. If the right wheel turns the
   wrong way, or `rpmR` has the wrong sign, report the raw `uR_drv` and `cntR`
   data; do not change the sign factors before that.
2. **Encoder side.** If `cntR` stays 0 while the right wheel turns (or changes
   with the left wheel), E2 is not the right encoder.
3. **Manual encoder (`3`).** Turn each wheel forward by hand (left CCW, right
   CW). Both `xL_mm` and `xR_mm` should increase, about 212 mm per turn.
4. **PWM (`2`) and dead zone (`4`).** Compare left and right: dead zone, rpm per
   step, and forward/reverse symmetry. Rated speed is 530 rpm at 12 V, so
   u = 0.70 should give roughly 370 rpm without load.

## microSD test

Records the IMU data (same columns as the IMU test) to the microSD card at the
full 200 Hz. No motor code runs; the motor pins stay LOW.

Hardware: microSD module with its own regulator, powered from 5 V, on SPI3
(VSPI): SCK 18, MISO 19, MOSI 23, CS 4. Card: 8 GB FAT32. The firmware never
formats the card (`format_if_mount_failed = false`).

### How data reaches the card

```
ctrl task (core 1, 5 ms)              log task (core 0)
  read MPU6050, filter                  take samples from the queue
  every sample -> queue (no wait) --->  format as tab-separated text
  queue full -> sample dropped,         write() every 100 rows (0.5 s)
  counted as "drop"                     fsync() every 2 s
```

- The control task never touches the SD card. One card write can block for
  1-100 ms or more (erase, wear levelling), which would break the 5 ms period.
- Queue: 800 samples (4 s). Text buffer: 16 KB (100 rows are about 11 KB).
- fsync every 2 s: if power is lost, at most about 2 s of data is lost.
- Constants: `SD_*` in `twsbr_config.h`. SPI clock is 5 MHz: at 20 MHz the
  card initialised at 400 kHz but the SCR check after the clock switch failed
  with ESP_ERR_INVALID_CRC (signal integrity). The data rate is only ~25 kB/s.

### Keyboard commands

| Key | Action |
|---|---|
| `s` | Start recording to a new file `/sdcard/LOGnnn.TXT` (never overwrites) |
| `x` | Stop: write the remaining samples, fsync, close. Then the card is safe to remove |
| `h` | Help |

Other keys are ignored so a recording is not stopped by accident. Recording has
no time limit.

### File format

Lines starting with `#` hold the chip, gyro bias, Ts, tau and sign factors,
followed by a tab-separated header and one row per sample. Read with
`pandas.read_csv(f, sep='\t', comment='#')`.

### Monitor output

Once per second while recording, and once at the end:

```
# rekam 12.0 s  baris=2400  drop=0  antrean_maks=3/800  write=24 (maks 18.2 ms)  fsync_maks=25.1 ms  263.4 kB  i2c_err=0
```

| Field | Meaning |
|---|---|
| `baris` | rows written to the text buffer |
| `drop` | samples lost because the queue was full (should be 0) |
| `antrean_maks` | largest queue fill seen; close to 800 means the card is too slow |
| `write`, `maks` | number of write() calls, longest write() time |
| `fsync_maks` | longest fsync() time |
| `i2c_err` | I2C read errors in the control task |

### Test procedure

1. Insert the card, power the board, keep the robot still for gyro calibration.
2. Press `s`, record for a few minutes (move the robot by hand), press `x`.
3. Pass: `drop=0`, the file opens on a PC, `k` increases by 1 on every row,
   `dt_us` stays near 5000, and the row count matches 200 per second.
4. Optional: pull power during a recording. The file should still hold the data
   up to the last fsync (at most about 2 s missing).

## Balance test: PD angle + PI velocity/position (rough)

A first, rough balancing test. Gains come only from `twsbr_config.h` (`BAL_*`);
changing them needs a rebuild and flash. They are **not tuned yet**.

```
V_pd = KP*(phi_hat - PHI0) + KD*omega
V_pi = KV*v_f + KX*sat(x, +-X_LIM)        positive feedback, as in the Yahboom code
V    = sat(V_pd + V_pi, +-V_MAX),  u = V / vbat,  u_drv = SIGN_MOTOR * u
```

- Units: V/deg, V/(deg/s), V/(m/s), V/m. The output is a voltage, divided by the
  filtered battery voltage, so the plant input does not depend on battery charge.
- `x` = mean of both wheels, zeroed when RUN starts. `v_f` = encoder speed with
  a first-order low-pass (0.84/0.16, tau about 26 ms).
- No dead-zone compensation, no yaw loop.
- "PI on velocity" as in Yahboom is the same as P on velocity plus P on position,
  because the integral of velocity is position.
- Yahboom gains converted to these units (motor 1:30, fast decay, rough reference
  only): KP about 0.42 V/deg, KD about 0.053 V/dps, KV about 18 V/(m/s), KX about 18 V/m.

### States and safety

After start-up (after gyro calibration) the test arms itself once after
`BAL_AUTO_ARM_MS` = 3 s. Any key during that countdown cancels it. After a stop,
press `a` to arm again (no automatic re-arm, so a key press really stops it).
Set `BAL_AUTO_ARM_MS` to 0 to always need `a`.

```
OFF --'a' or auto--> ARM --(|phi-PHI0| < 3 deg for 0.5 s)--> RUN
ARM/RUN --> OFF on: any key, |phi-PHI0| > 35 deg, |x| > 1.5 m,
                    vbat < 10.5 V for 1 s (LiPo 3S), 2 I2C errors in a row, motor error
```

Motors are off in OFF and ARM. The reason for every stop is printed.

### Output

- Monitor: 10 Hz in ARM/RUN (1 Hz in OFF): state, t, phi, omega, x, v, V_pd, V_pi, V, vbat.
- SD: one new `LOGnnn.TXT` per attempt (opened at `a`, closed when the motors
  stop), every 200 Hz sample. The header holds all gains, PHI0, limits and signs.
  Columns: `k t_us state stop cntL cntR ax az gy phi_acc_deg phi_deg omega_dps
  yaw_dps x_m v_mps V_pd V_pi V vbat u dt_us i2c_err`.

### Procedure

1. Boot with the robot still (gyro calibration). It arms 3 s later; then stand
   it up at its balance point and it starts after 0.5 s.
2. **Sign check, robot lifted.** Press `a`, hold the robot upright in the air,
   then tilt it forward a little: both wheels must turn forward. With `KV` > 0,
   turning a wheel forward by hand must make the wheels push forward too.
3. **PHI0.** Hold the robot at the point where it falls neither forward nor
   backward and read `phi_deg` in OFF. Put it in `BAL_PHI0_DEG`.
4. **PD only** (`KV = KX = 0`). Raise KP until the robot stands but sways
   slowly, then raise KD until it jitters fast, and back KD off to about 60%.
   The robot will drift slowly; that is expected without the position loop.
5. **Add PI.** Raise KV in small steps with KX about KV x 1 s^-1 (Yahboom ratio)
   until the robot holds its place without large oscillation.

## Structure

```
main/
  twsbr_config.h    pins, sign factors, Ts, tau, calibration, tasks
  mpu6050.c/.h      I2C master, chip detection (MPU6050/MPU-6500), configuration,
                    burst read, temperature conversion, INT ISR
  comp_filter.c/.h  complementary filter
  main.c            app_main, runs the test selected by TWSBR_APP
  imu_setup.c/.h    MPU6050 init and gyro bias calibration (IMU and SD tests)
  imu_test.c/.h     IMU test: control task, print task
  imu_diag.c/.h     gyro diagnostic at start-up (IMU test)
  safe_io.c/.h      motor pins LOW and SD CS HIGH at start-up (all tests)
  motor.c/.h        left and right motor, AT8236 slow decay PWM (LEDC)
  encoder.c/.h      left and right encoder, PCNT quadrature x4
  vbat.c/.h         battery voltage, ADC1 on GPIO32
  motor_test.c/.h   motor test: keyboard, test sequences, CSV
  sdlog.c/.h        microSD: SPI bus, FAT mount, new file, write, fsync
  sd_test.c/.h      SD test: control task, log task, keyboard
  balance_test.c/.h balance test: PD + PI, states, SD log per attempt
```
