/*
 * safe_io.h - safe output pin levels at start-up
 *
 * All four motor pins LOW (AT8236: IN1=IN2=0 = glide) and SD CS HIGH.
 * Called as the first step of app_main in every test program.
 */
#pragma once

void safe_outputs_init(void);
