#include "app_logic.h"
#include "app_driver.h"
#include "app_config.h"
#include <esp_log.h>
/* vTaskDelay / pdMS_TO_TICKS. Explicit because driver/i2c_master.h does NOT
   pull FreeRTOS in the way the legacy driver/i2c.h did (via
   driver/i2c_types_legacy.h, whose timeouts are TickType_t). Blocks that
   relied on that transitive include compiled only in products where some
   other block happened to include it. */
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/i2c_master.h>
#include <esp_timer.h>
#include <esp_console.h>
#include <inttypes.h>
#include <ctype.h>
#include <esp_chip_info.h>
#include <esp_flash.h>
#include <esp_mac.h>
#include <esp_psram.h>
#include <sdkconfig.h>
#include <esp_app_desc.h>
#include <esp_idf_version.h>
#include <esp_log.h>
#include <string.h>
#include <strings.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <nvs_flash.h>
#include <nvs.h>

static const char *TAG = "control";

/* drivers/sht3x (SHT) */
/* THE BUS IS SOMEBODY ELSE'S. Whoever owns this port created it — an earlier
 * peripherals/i2c_bus instance in a product that wires its own, or the board
 * manager on a board that owns the port — and ESP-IDF's own registry is the
 * join. So this block names a PORT, asks the driver for that port's bus, and
 * attaches ONE device to it. See CLAUDE.md → How an I2C block gets its bus. */
static i2c_master_dev_handle_t s_sht_i2c_dev = NULL;

static esp_err_t sht_i2c_attach(void)
{
    if (s_sht_i2c_dev != NULL) return ESP_OK;
    i2c_master_bus_handle_t sht_bus = NULL;
    esp_err_t sht_err = i2c_master_get_bus_handle((i2c_port_num_t)SHT_SHT3_PORT, &sht_bus);
    if (sht_err != ESP_OK) {
        /* Fail CLOSED, and say which port. Aborting would take a whole product
         * down for one absent sensor; staying quiet is how a device ends up
         * silent with nothing in any report saying why. */
        ESP_LOGE(TAG, "sht: no I2C bus on port %d (%s) — needs a bus provider EARLIER in the product, or a board that owns the port",
                 (int)SHT_SHT3_PORT, esp_err_to_name(sht_err));
        return sht_err;
    }
    /* Field-by-field, not a designated-initializer list: these files compile as
     * C++, where initializer order is fixed and a nested flags struct makes the
     * positional form brittle. SCL speed is per DEVICE under this driver. */
    i2c_device_config_t sht_dev_cfg = {};
    sht_dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    sht_dev_cfg.device_address = SHT_SHT3_ADDR;
    sht_dev_cfg.scl_speed_hz = SHT_SHT3_FREQ_HZ;
    sht_err = i2c_master_bus_add_device(sht_bus, &sht_dev_cfg, &s_sht_i2c_dev);
    if (sht_err != ESP_OK) {
        ESP_LOGE(TAG, "sht: i2c_master_bus_add_device(0x%02x): %s",
                 (unsigned)SHT_SHT3_ADDR, esp_err_to_name(sht_err));
        s_sht_i2c_dev = NULL;
    }
    return sht_err;
}

/* Sensirion CRC-8 over one 2-byte word: polynomial 0x31, init 0xFF (datasheet). */
static uint8_t sht_sht3_crc8(const uint8_t *w)
{
    uint8_t crc = 0xFF;
    for (int i = 0; i < 2; i++) {
        crc ^= w[i];
        for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
    }
    return crc;
}

static esp_err_t sht_sht3_read(int16_t *t_x100, int16_t *rh_x100)
{
    /* 0x2400 = single shot, high repeatability, NO clock stretching. The
       stretching variant (0x2C06) holds SCL low until the measurement is done
       — up to 15 ms — and the I2C master gives up on a stretched clock after
       its default scl_wait_us (~2 ms, I2C_LL_SCL_WAIT_US_VAL_DEFAULT), so an
       early read timed out. Without stretching an early read is a plain NACK,
       and the wait below makes it not early. */
    uint8_t cmd[2] = { 0x24, 0x00 };
    esp_err_t err = i2c_master_transmit(s_sht_i2c_dev, cmd, sizeof(cmd), 50);
    if (err != ESP_OK) return err;
    /* vTaskDelay(n) waits (n-1, n] ticks, so the floor is n-1 ticks. That
       must cover the 15 ms maximum measurement time: 15 ms ROUNDED UP to
       whole ticks, plus one. pdMS_TO_TICKS rounds down — at the default
       100 Hz pdMS_TO_TICKS(15) + 1 is 2 ticks, a 10 ms floor, and the early
       read is NACKed. This is 3 ticks at 100 Hz, 16 at 1000 Hz. */
    vTaskDelay((15 * configTICK_RATE_HZ + 999) / 1000 + 1);
    uint8_t buf[6] = {0};
    err = i2c_master_receive(s_sht_i2c_dev, buf, sizeof(buf), 50);
    if (err != ESP_OK) return err;
    /* A corrupted frame publishes as a real reading unless the CRC says no. */
    if (sht_sht3_crc8(&buf[0]) != buf[2] || sht_sht3_crc8(&buf[3]) != buf[5]) return ESP_ERR_INVALID_CRC;
    uint16_t t_raw = ((uint16_t)buf[0] << 8) | buf[1];
    uint16_t h_raw = ((uint16_t)buf[3] << 8) | buf[4];
    int32_t t = -4500 + (int32_t)((17500LL * (int32_t)t_raw) / 65535);
    int32_t h =          (int32_t)((10000LL * (int32_t)h_raw) / 65535);
    if (h < 0) h = 0;
    if (h > 10000) h = 10000;
    *t_x100  = (int16_t)t;
    *rh_x100 = (int16_t)h;
    return ESP_OK;
}

static void sht_sht3_poll_cb(void *arg)
{
    int16_t t = 0, h = 0;
    esp_err_t err = sht_sht3_read(&t, &h);
    if (err == ESP_OK) {
        app_driver_param_val_t tv = { .i16 = t };
        app_driver_set_param(APP_DRIVER_PARAM_TEMP, tv, APP_DRIVER_SOURCE_LOCAL);
        app_driver_param_val_t hv = { .i16 = h };
        app_driver_set_param(APP_DRIVER_PARAM_HUMIDITY, hv, APP_DRIVER_SOURCE_LOCAL);
    } else {
        /* Say so: a failed read used to return silently, so a dead or
           miswired sensor left nothing in the device log. First failure at
           WARN, then at most once a minute while it keeps failing. */
        static bool s_sht_fail_logged = false;
        static int64_t s_sht_fail_last_us = 0;
        int64_t now_us = esp_timer_get_time();
        if (!s_sht_fail_logged || now_us - s_sht_fail_last_us >= 60 * 1000000LL) {
            s_sht_fail_logged = true;
            s_sht_fail_last_us = now_us;
            ESP_LOGW(TAG, "sht: SHT3x read failed: %s", esp_err_to_name(err));
        }
    }
}

static void zc_sht_init(void)
{
    /* Nothing starts until the device is on the bus. A poll timer
       ticking against a handle that was never created would log one
       transfer error per period forever; one line at boot is the
       report a person can act on. */
    if (sht_i2c_attach() != ESP_OK) {
        ESP_LOGE(TAG, "SHT3x sht: not started — no I2C bus");
    } else {
        /* On the bus's poll task, not the shared esp_timer task: the read waits
           for the bus and the device (app_driver_poll_every, app_driver.h). */
        if (app_driver_poll_every(&sht_sht3_poll_cb, NULL, (uint32_t)(SHT_SHT3_POLL_MS)) != ESP_OK) {
            ESP_LOGE(TAG, "sht3x sht: could not start polling");
        }
        ESP_LOGI(TAG, "SHT3x sht: I2C port %d addr 0x%02x", SHT_SHT3_PORT, SHT_SHT3_ADDR);
    }
}

void control_logic_init(void)
{
    zc_sht_init();
}
