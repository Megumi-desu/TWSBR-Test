/*
 * sd_test.h - microSD test: IMU data recorded to the card (see sd_test.c)
 */
#pragma once

/* Called from app_main. Creates the ctrl, log and key tasks, then returns. */
void sd_test_run(void);
