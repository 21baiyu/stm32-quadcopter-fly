#include "beep.h"

#include <stdbool.h>

#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "beep";

#define BEEP_GPIO        GPIO_NUM_38
#define BEEP_FREQ_HZ     2700
#define BEEP_TIMER       LEDC_TIMER_1
#define BEEP_CHANNEL     LEDC_CHANNEL_1
#define BEEP_MODE        LEDC_LOW_SPEED_MODE
#define BEEP_DUTY        512        /* 10bit 分辨率下约 50% */
#define BEEP_MAX_SEG     8
#define BEEP_MAX_MS      2000

typedef struct {
    uint16_t ms;
    uint8_t  on;
} beep_seg_t;

static bool s_inited;
static QueueHandle_t s_queue;

static void beep_out(bool on)
{
    ledc_set_duty(BEEP_MODE, BEEP_CHANNEL, on ? BEEP_DUTY : 0);
    ledc_update_duty(BEEP_MODE, BEEP_CHANNEL);
}

static void beep_task(void *arg)
{
    (void)arg;
    beep_seg_t seg;

    while (1) {
        if (xQueueReceive(s_queue, &seg, portMAX_DELAY) == pdTRUE) {
            beep_out(seg.on != 0);
            if (seg.ms > 0) {
                vTaskDelay(pdMS_TO_TICKS(seg.ms));
            }
        }
        /* 队列空了就关闭，避免最后一个“响”段结束后一直响 */
        if (uxQueueMessagesWaiting(s_queue) == 0) {
            beep_out(false);
        }
    }
}

void BEEP_Init(void)
{
    if (s_inited) {
        return;
    }

    ledc_timer_config_t tcfg = {
        .speed_mode      = BEEP_MODE,
        .timer_num       = BEEP_TIMER,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz         = BEEP_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&tcfg);

    ledc_channel_config_t ccfg = {
        .gpio_num   = BEEP_GPIO,
        .speed_mode = BEEP_MODE,
        .channel    = BEEP_CHANNEL,
        .timer_sel  = BEEP_TIMER,
        .duty       = 0,
        .hpoint     = 0,
        .intr_type  = LEDC_INTR_DISABLE,
    };
    ledc_channel_config(&ccfg);

    s_queue = xQueueCreate(BEEP_MAX_SEG + 4, sizeof(beep_seg_t));
    if (s_queue == NULL) {
        ESP_LOGE(TAG, "beep queue create failed");
        return;
    }
    if (xTaskCreate(beep_task, "beep", 2048, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "beep task create failed");
        return;
    }

    s_inited = true;
    ESP_LOGI(TAG, "BEEP_Init done (IO38, %dHz)", BEEP_FREQ_HZ);
}

void BEEP_Play(const uint16_t *pattern, int n)
{
    if (!s_inited || pattern == NULL || n <= 0) {
        return;
    }
    if (n > BEEP_MAX_SEG) {
        n = BEEP_MAX_SEG;
    }

    xQueueReset(s_queue);
    for (int i = 0; i < n; i++) {
        beep_seg_t seg;
        seg.ms = pattern[i] > BEEP_MAX_MS ? BEEP_MAX_MS : pattern[i];
        seg.on = (i & 1) == 0;
        if (xQueueSend(s_queue, &seg, 0) != pdTRUE) {
            break;
        }
    }
}

void BEEP_Beep(uint16_t ms)
{
    BEEP_Play(&ms, 1);
}
