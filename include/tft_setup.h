#pragma once

// Konfigurasi permanen TFT_eSPI untuk ESP32-S3 + ST7796 4 inci.
// Layar native 320x480; program memilih rotasi landscape 480x320.
#define ST7796_DRIVER
#define TFT_WIDTH  320
#define TFT_HEIGHT 480

// Satu bus SPI bersama touchscreen XPT2046.
#define TFT_MOSI 11
#define TFT_MISO 8
#define TFT_SCLK 12
#define TFT_CS   10
#define TFT_DC   13
#define TFT_RST  14
#define TFT_BL   9
#define TFT_BACKLIGHT_ON HIGH
#define TOUCH_CS 15

#define SPI_FREQUENCY       40000000
#define SPI_READ_FREQUENCY  20000000
#define SPI_TOUCH_FREQUENCY 2500000

#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define LOAD_FONT6
#define LOAD_FONT7
#define LOAD_FONT8
#define LOAD_GFXFF
