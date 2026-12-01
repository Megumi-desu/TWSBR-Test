/*
 * main.c - main program of Testing-TWSBR
 *
 * The test that runs is selected with TWSBR_APP in twsbr_config.h:
 *   TWSBR_APP_IMU_TEST     -> imu_test.c     (MPU6050 + complementary filter)
 *   TWSBR_APP_MOTOR_TEST   -> motor_test.c   (2 motors + 2 encoders)
 *   TWSBR_APP_SD_TEST      -> sd_test.c      (IMU data recorded to microSD)
 *   TWSBR_APP_BALANCE_TEST -> balance_test.c (PD angle + PI velocity/position)
 */
#include "twsbr_config.h"
#include "imu_test.h"
#include "motor_test.h"
#include "sd_test.h"
#include "balance_test.h"

void app_main(void)
{
#if TWSBR_APP == TWSBR_APP_IMU_TEST
    imu_test_run();
#elif TWSBR_APP == TWSBR_APP_MOTOR_TEST
    motor_test_run();
#elif TWSBR_APP == TWSBR_APP_SD_TEST
    sd_test_run();
#elif TWSBR_APP == TWSBR_APP_BALANCE_TEST
    balance_test_run();
#else
#error "Unknown TWSBR_APP, select one in twsbr_config.h"
#endif
}
