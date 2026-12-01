idf_component_register(SRCS "balance_test.c" "sd_test.c" "sdlog.c" "imu_setup.c" "vbat.c" "main.c" "motor_test.c" "imu_test.c" "mpu6050.c" "comp_filter.c" "imu_diag.c"
                            "motor.c" "encoder.c" "safe_io.c"
                       PRIV_REQUIRES esp_driver_i2c esp_driver_gpio esp_driver_ledc esp_driver_pcnt
                                     esp_driver_uart esp_driver_spi esp_driver_sdspi sdmmc fatfs
                                     esp_adc esp_timer freertos log
                       INCLUDE_DIRS ".")

# Warn on every float -> double promotion (single-precision float in the control task)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wdouble-promotion)
