/*
 * sdlog.c - see sdlog.h
 *
 * Uses POSIX open/write/fsync (no stdio buffering) so one sdlog_write becomes
 * one FATFS f_write. The caller already collects many rows.
 */
#include "sdlog.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <sys/stat.h>
#include <unistd.h>

#include "twsbr_config.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"

#define SD_SPI_HOST     SPI3_HOST   /* VSPI: GPIO18/19/23 are its IOMUX pins */

static const char *TAG = "sdlog";

static sdmmc_card_t *s_card;
static int s_fd = -1;

esp_err_t sdlog_mount(void)
{
    const spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_SD_MOSI,
        .miso_io_num = PIN_SD_MISO,
        .sclk_io_num = PIN_SD_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    esp_err_t err = spi_bus_initialize(SD_SPI_HOST, &bus_cfg, SDSPI_DEFAULT_DMA);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed (%s)", esp_err_to_name(err));
        return err;
    }

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SD_SPI_HOST;
    host.max_freq_khz = SD_SPI_FREQ_KHZ;

    sdspi_device_config_t slot_cfg = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_cfg.gpio_cs = PIN_SD_CS;
    slot_cfg.host_id = SD_SPI_HOST;

    const esp_vfs_fat_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,    /* never format the user's card */
        .max_files = 2,
        .allocation_unit_size = 16 * 1024,
    };
    err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_cfg, &mount_cfg, &s_card);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mount failed (%s). Check the card (FAT32), wiring and the module 5 V supply.",
                 esp_err_to_name(err));
        (void)spi_bus_free(SD_SPI_HOST);
        return err;
    }
    sdmmc_card_print_info(stdout, s_card);
    ESP_LOGI(TAG, "Mounted at %s, SPI %d kHz", SD_MOUNT_POINT, SD_SPI_FREQ_KHZ);
    return ESP_OK;
}

esp_err_t sdlog_open_new(char *name_out, size_t name_len)
{
    if (s_fd >= 0) {
        return ESP_ERR_INVALID_STATE;
    }
    for (int n = 0; n < 1000; n++) {
        char path[32];
        (void)snprintf(path, sizeof(path), SD_MOUNT_POINT "/LOG%03d.TXT", n);
        struct stat st;
        if (stat(path, &st) == 0) {
            continue;   /* already exists, do not overwrite */
        }
        const int fd = open(path, O_WRONLY | O_CREAT | O_EXCL, 0644);
        if (fd < 0) {
            ESP_LOGE(TAG, "open %s failed (errno %d)", path, errno);
            return ESP_FAIL;
        }
        s_fd = fd;
        (void)snprintf(name_out, name_len, "%s", path);
        return ESP_OK;
    }
    ESP_LOGE(TAG, "LOG000..LOG999 are all used");
    return ESP_FAIL;
}

esp_err_t sdlog_write(const char *buf, size_t len, int64_t *dt_us)
{
    if (s_fd < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    const int64_t t0 = esp_timer_get_time();
    size_t done = 0;
    while (done < len) {
        const ssize_t w = write(s_fd, buf + done, len - done);
        if (w <= 0) {
            ESP_LOGE(TAG, "write failed (errno %d), %u of %u bytes",
                     errno, (unsigned)done, (unsigned)len);
            return ESP_FAIL;
        }
        done += (size_t)w;
    }
    if (dt_us != NULL) {
        *dt_us = esp_timer_get_time() - t0;
    }
    return ESP_OK;
}

esp_err_t sdlog_sync(int64_t *dt_us)
{
    if (s_fd < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    const int64_t t0 = esp_timer_get_time();
    if (fsync(s_fd) != 0) {
        ESP_LOGE(TAG, "fsync failed (errno %d)", errno);
        return ESP_FAIL;
    }
    if (dt_us != NULL) {
        *dt_us = esp_timer_get_time() - t0;
    }
    return ESP_OK;
}

esp_err_t sdlog_close(void)
{
    if (s_fd < 0) {
        return ESP_OK;
    }
    esp_err_t err = ESP_OK;
    if (fsync(s_fd) != 0) {
        ESP_LOGE(TAG, "fsync on close failed (errno %d)", errno);
        err = ESP_FAIL;
    }
    if (close(s_fd) != 0) {
        ESP_LOGE(TAG, "close failed (errno %d)", errno);
        err = ESP_FAIL;
    }
    s_fd = -1;
    return err;
}
