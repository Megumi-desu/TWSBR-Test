/*
 * imu_test.h - MPU6050 + complementary filter test (see imu_test.c)
 */
#pragma once

/* Called from app_main. Creates the control and print tasks, then returns. */
void imu_test_run(void);
