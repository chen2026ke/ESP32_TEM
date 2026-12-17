#include "app_driver.h"
#include "app_config.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <driver/i2c_master.h>

#include <driver/i2c_master.h>

#include <driver/i2c_master.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

static const char *TAG = "app_driver";

/* SSD1306 cannot report a failed write, so the only trace is the log. Log a
 * failed display write at most once a minute instead of per command byte. */
static int64_t s_screen_err_log_us = 0;
static void screen_oled_log_err(const char *what, esp_err_t err)
{
    int64_t now = esp_timer_get_time();
    if (s_screen_err_log_us == 0 || now - s_screen_err_log_us >= 60 * 1000000LL) {
        s_screen_err_log_us = now;
        ESP_LOGW(TAG, "SSD1306 screen: display write failed (%s): %s", what, esp_err_to_name(err));
    }
}

/* THE BUS IS SOMEBODY ELSE'S. Whoever owns this port created it — an earlier
 * peripherals/i2c_bus instance in a product that wires its own, or the board
 * manager on a board that owns the port — and ESP-IDF's own registry is the
 * join. So this block names a PORT, asks the driver for that port's bus, and
 * attaches ONE device to it. See CLAUDE.md → How an I2C block gets its bus. */
static i2c_master_dev_handle_t s_screen_i2c_dev = NULL;

static esp_err_t screen_i2c_attach(void)
{
    if (s_screen_i2c_dev != NULL) return ESP_OK;
    i2c_master_bus_handle_t screen_bus = NULL;
    esp_err_t screen_err = i2c_master_get_bus_handle((i2c_port_num_t)SCREEN_OLED_PORT, &screen_bus);
    if (screen_err != ESP_OK) {
        /* Fail CLOSED, and say which port. Aborting would take a whole product
         * down for one absent sensor; staying quiet is how a device ends up
         * silent with nothing in any report saying why. */
        ESP_LOGE(TAG, "screen: no I2C bus on port %d (%s) — needs a bus provider EARLIER in the product, or a board that owns the port",
                 (int)SCREEN_OLED_PORT, esp_err_to_name(screen_err));
        return screen_err;
    }
    /* Field-by-field, not a designated-initializer list: these files compile as
     * C++, where initializer order is fixed and a nested flags struct makes the
     * positional form brittle. SCL speed is per DEVICE under this driver. */
    i2c_device_config_t screen_dev_cfg = {};
    screen_dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    screen_dev_cfg.device_address = SCREEN_OLED_ADDR;
    screen_dev_cfg.scl_speed_hz = SCREEN_OLED_FREQ_HZ;
    screen_err = i2c_master_bus_add_device(screen_bus, &screen_dev_cfg, &s_screen_i2c_dev);
    if (screen_err != ESP_OK) {
        ESP_LOGE(TAG, "screen: i2c_master_bus_add_device(0x%02x): %s",
                 (unsigned)SCREEN_OLED_ADDR, esp_err_to_name(screen_err));
        s_screen_i2c_dev = NULL;
    }
    return screen_err;
}

static uint8_t s_screen_oled_fb[1024]; /* 128x64 / 8 */
/* Frame + panel transfers from several tasks: one lock around both. */
static SemaphoreHandle_t s_screen_oled_lock = NULL;
static void screen_oled_lock(void) { if (s_screen_oled_lock) xSemaphoreTakeRecursive(s_screen_oled_lock, portMAX_DELAY); }
static void screen_oled_unlock(void) { if (s_screen_oled_lock) xSemaphoreGiveRecursive(s_screen_oled_lock); }

/* 6x8 ASCII font (printable subset 0x20-0x7E). 5 columns + 1 spacer. */
static const uint8_t s_screen_oled_font[][5] = {
    {0,0,0,0,0},{0,0,0x5F,0,0},{0,7,0,7,0},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,8,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},
    {0,5,3,0,0},{0,0x1C,0x22,0x41,0},{0,0x41,0x22,0x1C,0},{8,0x2A,0x1C,0x2A,8},
    {8,8,0x3E,8,8},{0,0x50,0x30,0,0},{8,8,8,8,8},{0,0x60,0x60,0,0},{0x20,0x10,8,4,2},
    {0x3E,0x51,0x49,0x45,0x3E},{0,0x42,0x7F,0x40,0},{0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},{1,0x71,9,5,3},{0x36,0x49,0x49,0x49,0x36},
    {6,0x49,0x49,0x29,0x1E},{0,0x36,0x36,0,0},{0,0x56,0x36,0,0},{8,0x14,0x22,0x41,0},
    {0x14,0x14,0x14,0x14,0x14},{0,0x41,0x22,0x14,8},{2,1,0x51,9,6},
    {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},
    {0x7F,9,9,9,1},{0x3E,0x41,0x49,0x49,0x7A},{0x7F,8,8,8,0x7F},{0,0x41,0x7F,0x41,0},
    {0x20,0x40,0x41,0x3F,1},{0x7F,8,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,2,0x0C,2,0x7F},{0x7F,4,8,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,9,9,9,6},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,9,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},{1,1,0x7F,1,1},{0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,8,0x14,0x63},
    {7,8,0x70,8,7},{0x61,0x51,0x49,0x45,0x43},{0,0x7F,0x41,0x41,0},
    {2,4,8,0x10,0x20},{0,0x41,0x41,0x7F,0},{4,2,1,2,4},{0x40,0x40,0x40,0x40,0x40},
    {0,1,2,4,0},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},
    {0x38,0x44,0x44,0x44,0x20},{0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},
    {8,0x7E,9,1,2},{0x0C,0x52,0x52,0x52,0x3E},{0x7F,8,4,4,0x78},{0,0x44,0x7D,0x40,0},
    {0x20,0x40,0x44,0x3D,0},{0x7F,0x10,0x28,0x44,0},{0,0x41,0x7F,0x40,0},
    {0x7C,4,0x18,4,0x78},{0x7C,8,4,4,0x78},{0x38,0x44,0x44,0x44,0x38},
    {0x7C,0x14,0x14,0x14,8},{8,0x14,0x14,0x18,0x7C},{0x7C,8,4,4,8},
    {0x48,0x54,0x54,0x54,0x20},{4,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},
    {0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},{0x44,0x28,0x10,0x28,0x44},
    {0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0,8,0x36,0x41,0},
    {0,0,0x7F,0,0},{0,0x41,0x36,8,0},{0x10,8,8,0x10,8},
};

static esp_err_t screen_oled_cmd(uint8_t c)
{
    uint8_t buf[2] = {0x00, c};
    esp_err_t err = i2c_master_transmit(s_screen_i2c_dev, buf, 2, 50);
    if (err != ESP_OK) screen_oled_log_err("command", err);
    return err;
}

static esp_err_t screen_oled_flush(void)
{
    esp_err_t first_err = ESP_OK;
    for (int p = 0; p < 8; ++p) {
        esp_err_t err = screen_oled_cmd(0xB0 + p); /* page */
        if (first_err == ESP_OK) first_err = err;
        err = screen_oled_cmd(0x00);     /* lo col */
        if (first_err == ESP_OK) first_err = err;
        err = screen_oled_cmd(0x10);     /* hi col */
        if (first_err == ESP_OK) first_err = err;
        uint8_t pkt[129];
        pkt[0] = 0x40;
        memcpy(pkt + 1, &s_screen_oled_fb[p * 128], 128);
        err = i2c_master_transmit(s_screen_i2c_dev, pkt, sizeof(pkt), 50);
        if (err != ESP_OK) screen_oled_log_err("page data", err);
        if (first_err == ESP_OK) first_err = err;
    }
    return first_err;
}

void screen_oled_show(void)
{
    if (s_screen_i2c_dev == NULL) return;
    screen_oled_lock();
    esp_err_t err = screen_oled_flush();
    screen_oled_unlock();
    if (err != ESP_OK) {
        /* Already logged (rate-limited) by screen_oled_log_err; the frame stays
         * in the buffer and is retried on the next redraw. */
    }
}

void screen_oled_clear(void)
{
    screen_oled_lock();
    memset(s_screen_oled_fb, 0, sizeof(s_screen_oled_fb));
    screen_oled_show();
    screen_oled_unlock();
}

static void screen_oled_px(int x, int y, int on)
{
    if (x < 0 || x > 127 || y < 0 || y > 63) return;
    uint8_t bit = (uint8_t)(1u << (y & 7));
    if (on) s_screen_oled_fb[(y >> 3) * 128 + x] |= bit;
    else    s_screen_oled_fb[(y >> 3) * 128 + x] &= (uint8_t)~bit;
}

void screen_oled_fill(int x, int y, int w, int h, int on)
{
    screen_oled_lock();
    for (int yy = y; yy < y + h; ++yy)
        for (int xx = x; xx < x + w; ++xx) screen_oled_px(xx, yy, on);
    screen_oled_unlock();
}

/* The 5x7 font scaled up: a character is 6*scale wide (one column of space)
 * and 8*scale tall; its cell is cleared first, so redrawing a value in place
 * leaves no old pixels behind. */
void screen_oled_text(int x, int y, int scale, const char *s)
{
    if (!s) return;
    if (scale < 1) scale = 1;
    if (scale > 8) scale = 8;
    screen_oled_lock();
    for (; *s && x < 128; ++s, x += 6 * scale) {
        char ch = *s;
        if (ch < 0x20 || ch > 0x7E) ch = ' ';
        const uint8_t *g = s_screen_oled_font[ch - 0x20];
        for (int c = 0; c < 6; ++c) {
            uint8_t col = c < 5 ? g[c] : 0;
            for (int r = 0; r < 8; ++r) {
                int on = (col >> r) & 1;
                for (int dy = 0; dy < scale; ++dy)
                    for (int dx = 0; dx < scale; ++dx)
                        screen_oled_px(x + c * scale + dx, y + r * scale + dy, on);
            }
        }
    }
    screen_oled_unlock();
}

void screen_oled_print(int row, const char *s)
{
    if (row < 0 || row > 7 || !s) return;
    screen_oled_lock();
    int col = 0;
    while (*s && col < 126) {
        char ch = *s++;
        if (ch < 0x20 || ch > 0x7E) ch = ' ';
        const uint8_t *g = s_screen_oled_font[ch - 0x20];
        for (int i = 0; i < 5 && col < 127; ++i) s_screen_oled_fb[row * 128 + col++] = g[i];
        if (col < 127) s_screen_oled_fb[row * 128 + col++] = 0;
    }
    screen_oled_show();
    screen_oled_unlock();
}

static void zc_screen_driver_init(void)
{
    /* Nothing runs until the device is on the bus. Driving a panel through a
       handle that was never created would log a transfer error per byte of
       the init sequence; one line at boot is the report a person can act on. */
    s_screen_oled_lock = xSemaphoreCreateRecursiveMutex();
    if (screen_i2c_attach() != ESP_OK) {
        ESP_LOGE(TAG, "SSD1306 screen: not started — no I2C bus");
    } else {
        const uint8_t init[] = {
            0xAE, 0xD5,0x80, 0xA8,0x3F, 0xD3,0x00, 0x40,
            0x8D,0x14, 0x20,0x00, 0xA1, 0xC8,
            0xDA,0x12, 0x81,0xCF, 0xD9,0xF1, 0xDB,0x40,
            0xA4, 0xA6, 0xAF,
        };
        esp_err_t init_err = ESP_OK;
        for (size_t i = 0; i < sizeof(init); ++i) {
            esp_err_t e = screen_oled_cmd(init[i]);
            if (init_err == ESP_OK) init_err = e;
        }
        memset(s_screen_oled_fb, 0, sizeof(s_screen_oled_fb));
        esp_err_t flush_err = screen_oled_flush();
        if (init_err == ESP_OK && flush_err == ESP_OK) {
            ESP_LOGI(TAG, "SSD1306 OLED screen: 128x64 ready", "");
        } else {
            ESP_LOGE(TAG, "SSD1306 OLED screen: panel did not answer (%s) — no 'ready': init %s, blank flush %s",
                     esp_err_to_name(init_err != ESP_OK ? init_err : flush_err),
                     ESP_OK == init_err ? "ok" : "failed",
                     ESP_OK == flush_err ? "ok" : "failed");
        }
    }
}

esp_err_t app_driver_init(void)
{
    /* peripherals/i2c_bus (SENSOR_BUS): pin brought up by the board manager (esp_board_manager_init, before this runs) — nothing to do here */
    /* peripherals/i2c_bus (OLED_BUS): pin brought up by the board manager (esp_board_manager_init, before this runs) — nothing to do here */
    zc_screen_driver_init();


    ESP_LOGI(TAG, "Hardware drivers initialized");
    return ESP_OK;
}

esp_err_t app_driver_apply_param(app_driver_param_id_t id, app_driver_param_val_t val)
{
    switch (id) {

        default:
            return ESP_ERR_NOT_SUPPORTED;
    }
}
