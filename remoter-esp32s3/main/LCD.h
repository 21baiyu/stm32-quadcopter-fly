#ifndef __LCD_H
#define __LCD_H

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"

#define LCD_H_RES   320
#define LCD_V_RES   240

#define LCD_RST         GPIO_NUM_41
#define LCD_SCL         GPIO_NUM_12
#define LCD_DC          GPIO_NUM_10
#define LCD_CS          GPIO_NUM_46
#define LCD_MOSI        GPIO_NUM_13
#define LCD_BLK         GPIO_NUM_3

#define LCD_RST_L      gpio_set_level(LCD_RST, 0)
#define LCD_RST_H      gpio_set_level(LCD_RST, 1)
#define LCD_DC_L       gpio_set_level(LCD_DC, 0)
#define LCD_DC_H       gpio_set_level(LCD_DC, 1)
#define LCD_CS_L       gpio_set_level(LCD_CS, 0)
#define LCD_CS_H       gpio_set_level(LCD_CS, 1)
#define LCD_BLK_L      gpio_set_level(LCD_BLK, 0)
#define LCD_BLK_H      gpio_set_level(LCD_BLK, 1)


extern esp_lcd_panel_handle_t lcd_panel;
extern esp_lcd_panel_io_handle_t lcd_io;

void LCD_Init(void);
void LCD_Clear(uint16_t color);

#endif
