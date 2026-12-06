/*
 * 飞控端 ESP32-S3 桥接固件（fly）
 *
 * 职责：
 *   1. ESP-NOW 收发由 wifi.c 负责（见 wifi.h）
 *   2. 本文件做业务：遥控器控制帧 -> STM32 ATKP 串口，STM32 遥测 -> 遥控器
 *      （具体协议换算在 fc_bridge.c，STM32 侧是 xydFlyerV1.3）
 *   3. 摄像头推流由 camera.c 负责
 *
 * 硬件连接（《无刷小四轴飞控V1.0.pdf》）：
 *   ESP32 GPIO2  -> STM32 PA3 (USART2_RX)
 *   ESP32 GPIO45 <- STM32 PA2 (USART2_TX)
 */

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"

#include "wifi.h"
#include "camera.h"
#include "fc_bridge.h"

static const char *TAG = "fly";

/* 电源自锁：原理图 POWER_EN = ESP32 GPIO1（U2 pin40 / U4 pin15）。
 * 按键只负责瞬时上电，ESP32 启动后必须把 GPIO1 拉高，
 * 松开按键电源才不掉；否则整板（含 STM32）会断电。 */
#define POWER_EN_GPIO   GPIO_NUM_1

/* 硬件流控：ESP32 GPIO41 -> STM32 PA0（ESP32_FLOW_CTRL）。
 * STM32 端 uart_syslink.c 的 TXEN 中断规定：PA0 高电平 = 暂停 DMA 发送，低 = 允许。
 * 这根线在 ESP32 侧悬空时会被噪声来回触发，一旦在发送过程中出现上升沿，
 * DMA 会被永久暂停，STM32 的串口就再也发不出数据（表现为 RX 一直是 0）；
 * 而且 Bootloader 也用它判断是否进升级模式（PA0=1 会停在 Bootloader 60 秒）。
 * 所以 ESP32 一上电就把它拉低。 */
#define FC_FLOW_CTRL_GPIO  GPIO_NUM_41

static void flow_ctrl_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << FC_FLOW_CTRL_GPIO,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(FC_FLOW_CTRL_GPIO, 0);
    ESP_LOGI(TAG, "ESP32_FLOW_CTRL(GPIO41) 拉低：允许 STM32 串口发送");
}

/* 控制帧格式：[type][len=18][payload 17][pair][sum]，共 21 字节
 * 载荷就是 fc_bridge.h 里的 fc_control_t（与遥控器端逐字节一致） */
#define FC_CTRL_PAYLOAD   17
#define FC_CTRL_FRAME_LEN (4 + FC_CTRL_PAYLOAD)
#define FC_CTRL_PAIR_OFS  (2 + FC_CTRL_PAYLOAD)

/* -------------------------------------------------------------------------- */
/*                         ESP-NOW -> STM32 控制转发                          */
/* -------------------------------------------------------------------------- */
static void udp_rx_task(void *arg)
{
    (void)arg;
    uint8_t data[FRAME_MAX_DATA];
    fc_control_t last_ctrl;
    bool have_ctrl = false;

    while (1) {
        uint16_t len = 0;
        int ret = FC_WiFi_Recv(data, sizeof(data), &len, 100);
        if (ret <= 0) {
            continue;
        }

        ESP_LOGD(TAG, "收到 %u 字节, type=0x%02X", len, len ? data[0] : 0);

        /* 回复 ACK，供遥控器判断链路（遥控器侧目前只打日志） */
        uint8_t ack[2] = { TYPE_ACK, (len >= 2) ? data[1] : 0 };
        FC_WiFi_Send(ack, sizeof(ack));

        if (len == 0) {
            continue;
        }

        /* 摄像头命令由本机处理，不转发给 STM32 */
        if (data[0] == TYPE_CAM_START) {
            Camera_Start();
            continue;
        }
        if (data[0] == TYPE_CAM_STOP) {
            Camera_Stop();
            continue;
        }

        /* 控制帧：校验配对编号后交给飞控桥接 */
        if (data[0] == TYPE_CONTROL && len == FC_CTRL_FRAME_LEN) {
            if (data[FC_CTRL_PAIR_OFS] != FC_PAIR_ID) {
                ESP_LOGD(TAG, "配对编号不匹配，丢弃控制帧");
                continue;
            }
            memcpy(&last_ctrl, &data[2], sizeof(last_ctrl));
            have_ctrl = true;
            fc_bridge_on_control(&last_ctrl);
            continue;
        }

        /* 心跳帧：STM32 的遥测是靠"收到一帧下行就回一帧上行"驱动的，
         * 心跳也补发一次最近的控制量，把遥测吞吐从 50 帧/s 提到约 100 帧/s，
         * 否则电机/激光帧 4~5 帧/s 的间隔会贴近遥控器 500ms 的有效期边界。
         * 补发时清掉 cmd，避免一次性命令被重复执行。 */
        if (data[0] == TYPE_HEARTBEAT && have_ctrl) {
            fc_control_t ctrl = last_ctrl;
            ctrl.cmd = FC_CMD_NONE;
            fc_bridge_on_control(&ctrl);
        }
    }
}

/* -------------------------------------------------------------------------- */
static void failsafe_task(void *arg)
{
    (void)arg;
    while (1) {
        fc_bridge_failsafe_tick();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* -------------------------------------------------------------------------- */
static void power_hold_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << POWER_EN_GPIO,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(POWER_EN_GPIO, 1);
    ESP_LOGI(TAG, "POWER_EN(GPIO1) 已拉高，电源自锁");
}

/* -------------------------------------------------------------------------- */
void app_main(void)
{
    flow_ctrl_init();           /* 必须先做：让 STM32 的 TXEN 流控保持"允许发送" */
    power_hold_init();          /* 必须最先执行，否则松手就断电 */
    ESP_ERROR_CHECK(FC_WiFi_Init());
    fc_bridge_init();           /* UART1 + ATKP，1Mbps */
    Camera_Init();

    xTaskCreate(udp_rx_task, "udp_rx", 6144, NULL, 8, NULL);
    xTaskCreate(failsafe_task, "failsafe", 3072, NULL, 5, NULL);
}
