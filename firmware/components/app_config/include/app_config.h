#pragma once

#define SENSOR_BUS_I2C_PORT     0
#define SENSOR_BUS_I2C_SDA_GPIO 18
#define SENSOR_BUS_I2C_SCL_GPIO 19
#define SENSOR_BUS_I2C_FREQ_HZ  100000

#define SHT_SHT3_PORT     0
#define SHT_SHT3_ADDR     68
#define SHT_SHT3_POLL_MS  2000
#define SHT_SHT3_FREQ_HZ  100000

#define OLED_BUS_I2C_PORT     1
#define OLED_BUS_I2C_SDA_GPIO 21
#define OLED_BUS_I2C_SCL_GPIO 22
#define OLED_BUS_I2C_FREQ_HZ  100000

#define SCREEN_OLED_PORT  1
#define SCREEN_OLED_ADDR  60
#define SCREEN_OLED_FREQ_HZ  100000

#ifdef __cplusplus
extern "C" {
#endif
/* drivers/oled_ssd1306 (screen): the drawing API, defined in app_driver.
 * Coordinates are pixels, x 0-127 left to right, y 0-63 top to bottom.
 * _text/_fill only change the frame; _show sends it to the panel once.
 * _print and _clear send it themselves. Safe from any task. */
void screen_oled_clear(void);
void screen_oled_print(int row, const char *s);
void screen_oled_text(int x, int y, int scale, const char *s);
void screen_oled_fill(int x, int y, int w, int h, int on);
void screen_oled_show(void);
#ifdef __cplusplus
}
#endif

#define APP_PRODUCT_NAME        "ZeroCode Temperature & Humidity Monitor"
#define APP_VENDOR_NAME         "ZeroCode AI"
