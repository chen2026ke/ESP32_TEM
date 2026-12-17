#include "app_logic.h"
#include "app_driver.h"
#include "app_config.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "app_logic";

/* The SSD1306 driver (generated from drivers/oled_ssd1306) draws onto a
 * 128x64 frame; the SHT3x driver (drivers/sht3x) reads the sensor every 2 s
 * and publishes the readings as i16 x100 into TEMP and HUMIDITY. This task
 * redraws the two lines every 2 s, slightly after the sensor poll so the
 * fresh reading of this cycle is on the screen. */

#define DISPLAY_REFRESH_MS   2000
#define FIRST_DRAW_DELAY_MS  500
/* A reading counts as live when the SHT3x driver wrote it within this window:
 * polls are SHT_SHT3_POLL_MS (2000 ms) apart and the redraw sits ~500 ms after
 * each poll, so the latest poll's timestamp is ~0.5 s old on success, while a
 * failed latest poll leaves it ~2.5 s old. This follows the most recent poll
 * result rather than whether the timestamp moved since the last redraw. */
#define READING_STALE_US     1500000LL
#define DISPLAY_TEXT_SCALE   2      /* 16x8 px per character */
#define LINE1_Y              0
#define LINE2_Y              16

static void fmt_reading(char *buf, size_t n, const char *prefix, const char *suffix, int16_t x100)
{
    /* Round to 0.1 (the driver publishes hundredths). */
    int32_t tenths = (x100 >= 0) ? (((int32_t)x100 + 5) / 10) : -((-(int32_t)x100 + 5) / 10);
    int32_t a = tenths < 0 ? -tenths : tenths;
    snprintf(buf, n, "%s%s%d.%d%s", prefix, tenths < 0 ? "-" : "", (int)(a / 10), (int)(a % 10), suffix);
}

static void draw_screen(const char *line1, const char *line2)
{
    screen_oled_fill(0, 0, 128, 64, 0);
    screen_oled_text(0, LINE1_Y, DISPLAY_TEXT_SCALE, line1);
    screen_oled_text(0, LINE2_Y, DISPLAY_TEXT_SCALE, line2);
    screen_oled_show();
}

static void monitor_task(void *arg)
{
    (void)arg;

    /* Let the poll task's first read (started during control_logic_init) land. */
    vTaskDelay(pdMS_TO_TICKS(FIRST_DRAW_DELAY_MS));
    int64_t next_draw_us = esp_timer_get_time();

    for (;;) {
        /* Fixed 2 s cadence: wait for the deadline, so the draw time is part
         * of the period rather than added to it. */
        int64_t now_us = esp_timer_get_time();
        if (now_us < next_draw_us) {
            int64_t wait_ms = (next_draw_us - now_us + 999) / 1000;
            TickType_t ticks = pdMS_TO_TICKS(wait_ms);
            vTaskDelay(ticks > 0 ? ticks : 1);
            continue;   /* re-check the deadline: pdMS_TO_TICKS rounds down */
        }

        int64_t temp_us = app_driver_param_written_us(APP_DRIVER_PARAM_TEMP);
        int64_t hum_us = app_driver_param_written_us(APP_DRIVER_PARAM_HUMIDITY);
        /* A successful SHT3x read writes both params (even when unchanged, the
         * written timestamp moves); a failed read writes nothing. Compare the
         * latest write against now to judge the MOST RECENT poll. */
        int64_t last_ok_us = temp_us > hum_us ? temp_us : hum_us;
        bool fresh = temp_us > 0 && hum_us > 0 && (now_us - last_ok_us) <= READING_STALE_US;

        char line1[24], line2[24];
        if (fresh) {
            app_driver_param_val_t tv = {}, hv = {};
            app_driver_get_param(APP_DRIVER_PARAM_TEMP, &tv);
            app_driver_get_param(APP_DRIVER_PARAM_HUMIDITY, &hv);
            fmt_reading(line1, sizeof(line1), "T ", " C", tv.i16);
            fmt_reading(line2, sizeof(line2), "H ", " %", hv.i16);
        } else {
            snprintf(line1, sizeof(line1), "T --.- C");
            snprintf(line2, sizeof(line2), "H --.- %%");
        }
        draw_screen(line1, line2);

        next_draw_us += DISPLAY_REFRESH_MS * 1000LL;
        if (next_draw_us <= esp_timer_get_time()) {
            /* A draw ran past its slot: restart from now, never burst. */
            next_draw_us = esp_timer_get_time() + DISPLAY_REFRESH_MS * 1000LL;
        }
    }
}

esp_err_t app_logic_init(void)
{
    BaseType_t ok = xTaskCreate(monitor_task, "monitor_display", 3072, NULL, 3, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "could not create the display task");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "Temperature/humidity monitor display task started (refresh %d ms)", DISPLAY_REFRESH_MS);
    return ESP_OK;
}
