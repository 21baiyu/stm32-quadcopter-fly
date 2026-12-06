#include "LCD.h"
#include "esp_heap_caps.h"

esp_lcd_panel_handle_t lcd_panel = NULL;
esp_lcd_panel_io_handle_t lcd_io = NULL;

void LCD_Init(void)
{
    gpio_config_t bk_cfg = {
        .pin_bit_mask = 1ULL << LCD_BLK,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&bk_cfg);
    LCD_BLK_L;

    spi_bus_config_t buscfg={
    .miso_io_num=-1,   // GPIO13 MISO
    .mosi_io_num=LCD_MOSI,        // MOSI
    .sclk_io_num=LCD_SCL,   // SCLK
    .quadwp_io_num=-1,
    .quadhd_io_num=-1,
    .max_transfer_sz=LCD_H_RES * 80 * sizeof(uint16_t),
    };
    esp_err_t ret;
    ESP_ERROR_CHECK(ret = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_spi_config_t io_config = {
        .cs_gpio_num = LCD_CS,
        .dc_gpio_num = LCD_DC,
        .spi_mode = 0,
        .pclk_hz = (40 * 1000 * 1000),          //40MHZ
        .trans_queue_depth = 10,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    esp_lcd_panel_io_handle_t io_handle = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_config, &io_handle));
    lcd_io = io_handle;

     /* 4. 创建 ST7789 面板：RGB565 */
    esp_lcd_panel_handle_t panel = NULL;
    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = LCD_RST,
        .bits_per_pixel = 16,
        .rgb_ele_order  = LCD_RGB_ELEMENT_ORDER_RGB,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &panel_cfg, &panel));

    /* 5. 复位 + 初始化（驱动内部会发 0x11/0x3A/0xB2/0xB7/... /0x29） */
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));

    /* 6. 与例程保持一致：竖屏、不反色 */
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel, false));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel, false, false));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel, false));  /* 颜色反了就改 true */
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));
    lcd_panel = panel;

    /* 7. 背光保持关闭，由 UI 在开机时点亮 */
}

void LCD_Clear(uint16_t color)
{
    const int strip_lines = 40;
    uint16_t *buf = heap_caps_malloc(LCD_H_RES * strip_lines * sizeof(uint16_t),MALLOC_CAP_DMA);
    if (buf == NULL) {
        return;
    }
    for (int i = 0; i < LCD_H_RES * strip_lines; i++) {
        buf[i] = color;
    }
    for (int y = 0; y < LCD_V_RES; y += strip_lines) {
        esp_lcd_panel_draw_bitmap(lcd_panel, 0, y, LCD_H_RES, y + strip_lines, buf);
    }
    free(buf);
}


