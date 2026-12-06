#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led.h"
#include "LCD.h"
#include "key.h"
#include "beep.h"
#include "ui.h"
#include "fc_link.h"

/* 红灯：运行指示灯（开机后慢闪）；蓝灯：飞控链路指示灯（由 fc_link 控制） */
static void led_task(void *arg)
{
    (void)arg;
    while (1) {
        if (UI_IsPoweredOn()) {
            LED0_ON();
            vTaskDelay(pdMS_TO_TICKS(500));
            LED0_OFF();
            vTaskDelay(pdMS_TO_TICKS(500));
        } else {
            LED0_OFF();
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

void app_main(void)
{
    LED_Init();
    KEY_Init();
    BEEP_Init();
    LCD_Init();

    /* LVGL 界面（菜单 + 摇杆校准 + 摄像头页） */
    UI_Init();

    xTaskCreate(led_task, "led", 2048, NULL, 3, NULL);

    /* 只保留 ESP-NOW 飞控链路，不再初始化手机蓝牙串口 */
    FC_Link_Init();
}
