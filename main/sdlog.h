/*
 * sdlog.h - microSD card over SPI (ESP-IDF sdspi + FATFS)
 *
 * Called only from the logger task (core 0), never from the control task.
 * The firmware never formats the card (format_if_mount_failed = false).
 */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

/* Init the SPI3 bus (GPIO18/19/23, CS GPIO4) and mount FAT at SD_MOUNT_POINT.
 * Card info is printed to the log. */
esp_err_t sdlog_mount(void);

/* Open a new file LOGnnn.TXT (nnn = lowest free number, never overwrites).
 * name_out must hold at least 32 bytes. */
esp_err_t sdlog_open_new(char *name_out, size_t name_len);

/* Write the whole buffer to the file. *dt_us = write() duration [us]. */
esp_err_t sdlog_write(const char *buf, size_t len, int64_t *dt_us);

/* fsync: data and FAT table are written to the card. *dt_us = fsync duration [us]. */
esp_err_t sdlog_sync(int64_t *dt_us);

/* fsync, then close the file. Safe to call when no file is open. */
esp_err_t sdlog_close(void);
