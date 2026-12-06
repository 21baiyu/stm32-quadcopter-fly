/*
 * OV3660 摄像头推流（飞控端）
 *
 * 硬件（《无刷小四轴飞控V1.0.pdf》/ 教程一致）：
 *   PWDN=GPIO8  XCLK=GPIO9  SIOD=GPIO39  SIOC=GPIO38
 *   D7..D0 = GPIO18,17,16,15,7,6,5,4
 *   VSYNC=GPIO47  HREF=GPIO21  PCLK=GPIO14
 *
 * 模块实际为 OV3660（PID=0x3660，教程同步使用该型号）。
 * OV3660 的 JPEG 输出在该驱动下码流异常（头部正常但熵数据错乱），
 * 因此按教程方案使用 RGB565 + QQVGA(160x120)，飞控端按 234 字节分包发送：
 *   [0x82][frame_id][off_lo][off_hi][total_lo][total_hi][chunk...]
 */

#include "camera.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_camera.h"

#include "wifi.h"

static const char *TAG = "camera";

/* ------------------------- DVP 引脚 ------------------------- */
#define CAM_PIN_PWDN    8
#define CAM_PIN_RESET   (-1)        /* 原理图 RESET 未接 */
#define CAM_PIN_XCLK    9
#define CAM_PIN_SIOD    39
#define CAM_PIN_SIOC    38
#define CAM_PIN_D7      18
#define CAM_PIN_D6      17
#define CAM_PIN_D5      16
#define CAM_PIN_D4      15
#define CAM_PIN_D3      7
#define CAM_PIN_D2      6
#define CAM_PIN_D1      5
#define CAM_PIN_D0      4
#define CAM_PIN_VSYNC   47
#define CAM_PIN_HREF    21
#define CAM_PIN_PCLK    14

#define CAM_XCLK_HZ     24000000
#define CAM_W           96
#define CAM_H           96
#define CAM_FRAME_BYTES (CAM_W * CAM_H * 2)     /* RGB565 */

#define CAM_FRAME_PERIOD_MS    80
#define CAM_LINK_TIMEOUT_MS    5000     /* 遥控器 5s 无 CAM_START 才停流，给图传/任务抖动留余量 */
#define CAM_CHUNK_SIZE         (FRAME_MAX_DATA - 6)   /* 234 */
#define CAM_HDR_LEN            6

/* 摄像头状态回传（0x83）：[0x83][state][code_lo][code_hi]，遥控器据此显示诊断信息 */
#define CAM_STATE_IDLE      0
#define CAM_STATE_STARTING  1
#define CAM_STATE_STREAMING 2
#define CAM_STATE_ERROR     3

static TaskHandle_t     s_task = NULL;
static volatile bool    s_active = false;
static volatile int64_t s_last_remote_us = 0;
static bool             s_inited = false;   /* 仅 camera 任务访问 */

static void camera_send_status(uint8_t state, uint16_t code)
{
    uint8_t st[4] = { TYPE_CAM_STATUS, state,
                      (uint8_t)(code & 0xFF), (uint8_t)(code >> 8) };
    FC_WiFi_Send(st, sizeof(st));
}

/* ------------------------- 摄像头初始化 ------------------------- */
static esp_err_t camera_dev_init(void)
{
    camera_config_t cfg = {
        .pin_pwdn     = CAM_PIN_PWDN,
        .pin_reset    = CAM_PIN_RESET,
        .pin_xclk     = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD,
        .pin_sccb_scl = CAM_PIN_SIOC,
        .pin_d7       = CAM_PIN_D7,
        .pin_d6       = CAM_PIN_D6,
        .pin_d5       = CAM_PIN_D5,
        .pin_d4       = CAM_PIN_D4,
        .pin_d3       = CAM_PIN_D3,
        .pin_d2       = CAM_PIN_D2,
        .pin_d1       = CAM_PIN_D1,
        .pin_d0       = CAM_PIN_D0,
        .pin_vsync    = CAM_PIN_VSYNC,
        .pin_href     = CAM_PIN_HREF,
        .pin_pclk     = CAM_PIN_PCLK,

        .xclk_freq_hz = CAM_XCLK_HZ,
        .ledc_timer   = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,

        .pixel_format = PIXFORMAT_RGB565,
        .frame_size   = FRAMESIZE_96X96,
        /* 4 个缓冲：一帧发送期间驱动还能继续采集，避免单缓冲时
         * 取帧和发送互相等待，帧率被压到几乎不出图 */
        .fb_count     = 4,
        .fb_location  = CAMERA_FB_IN_PSRAM,
        .grab_mode    = CAMERA_GRAB_WHEN_EMPTY,
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        /* 部分模组板上已把 PWDN 拉低，GPIO8 再驱动可能反而把摄像头关掉。
         * 教程配置也是 GPIO_NUM_NC，这里失败后自动重试一次不控制 PWDN。 */
        ESP_LOGW(TAG, "esp_camera_init 失败 0x%x，尝试 PWDN=NC 重试", err);
        esp_camera_deinit();
        cfg.pin_pwdn = -1;
        err = esp_camera_init(&cfg);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init 最终失败: 0x%x（检查 PSRAM/摄像头排线）", err);
        return err;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s != NULL) {
        s->set_vflip(s, 0);         /* 当前模组安装方向不需要上下翻转 */
        s->set_hmirror(s, 0);
        s->set_saturation(s, -2);
        ESP_LOGI(TAG, "sensor PID=0x%04X, 96x96 RGB565", s->id.PID);
    }
    return ESP_OK;
}

/* ------------------------- 一帧分包发送 ------------------------- */
static int camera_send_frame(const uint8_t *buf, uint32_t total)
{
    static uint8_t pkt[FRAME_MAX_DATA];
    static uint8_t frame_id = 0;
    uint8_t id = frame_id++;          /* 每次调用都换新 id，失败重发不会串帧 */
    uint32_t off = 0;

    while (off < total) {
        uint32_t left = total - off;
        uint16_t n = (uint16_t)(left > CAM_CHUNK_SIZE ? CAM_CHUNK_SIZE : left);

        pkt[0] = TYPE_CAM_FRAME;
        pkt[1] = id;
        pkt[2] = (uint8_t)(off & 0xFF);
        pkt[3] = (uint8_t)((off >> 8) & 0xFF);
        pkt[4] = (uint8_t)(total & 0xFF);
        pkt[5] = (uint8_t)((total >> 8) & 0xFF);
        memcpy(&pkt[CAM_HDR_LEN], &buf[off], n);

        int ret = FC_WiFi_SendWait(pkt, (uint16_t)(CAM_HDR_LEN + n), 50);
        if (ret < 0) {
            vTaskDelay(1);
            ret = FC_WiFi_SendWait(pkt, (uint16_t)(CAM_HDR_LEN + n), 50);
        }
        if (ret < 0) {
            ESP_LOGW(TAG, "发送失败 off=%lu", (unsigned long)off);
            return -1;
        }

        off += n;
    }

    return 0;
}

/* ------------------------- 推流任务 ------------------------- */
static void camera_task(void *arg)
{
    (void)arg;
    uint32_t sent_frames = 0;

    while (1) {
        if (!s_active) {
            if (s_inited) {
                esp_camera_deinit();
                s_inited = false;
                ESP_LOGI(TAG, "摄像头已关闭");
            }
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }

        if (!s_inited) {
            esp_err_t err = camera_dev_init();
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "摄像头初始化失败，回传错误码 0x%x", err);
                camera_send_status(CAM_STATE_ERROR, (uint16_t)err);
                s_active = false;
                continue;
            }
            s_inited = true;
            s_last_remote_us = esp_timer_get_time();
            sent_frames = 0;
            camera_send_status(CAM_STATE_STREAMING, 0);
            ESP_LOGI(TAG, "开始推流");
        }

        if (s_last_remote_us != 0 &&
            (esp_timer_get_time() - s_last_remote_us) >
                CAM_LINK_TIMEOUT_MS * 1000LL) {
            ESP_LOGW(TAG, "遥控器链路超时，停止推流");
            s_active = false;
            continue;
        }

        camera_fb_t *fb = esp_camera_fb_get();
        if (fb != NULL) {
            if (fb->format == PIXFORMAT_RGB565 && fb->len >= CAM_FRAME_BYTES &&
                fb->len <= 0xFFFF) {
                if (camera_send_frame(fb->buf, CAM_FRAME_BYTES) == 0) {
                    sent_frames++;
                    if ((sent_frames % 20) == 1) {
                        ESP_LOGI(TAG, "已发送 %lu 帧", (unsigned long)sent_frames);
                    }
                }
            } else {
                ESP_LOGW(TAG, "帧格式异常 format=%d len=%u",
                         fb->format, (unsigned)fb->len);
            }
            esp_camera_fb_return(fb);
        } else {
            ESP_LOGW(TAG, "取帧失败");
        }

        /* 每秒回传一次推流状态，供遥控器判断链路 */
        static int64_t s_status_us = 0;
        if (esp_timer_get_time() - s_status_us >= 1000000) {
            s_status_us = esp_timer_get_time();
            camera_send_status(CAM_STATE_STREAMING, 0);
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CAM_FRAME_PERIOD_MS));
    }
}

/* ------------------------- 对外接口 ------------------------- */
void Camera_Init(void)
{
    if (s_task != NULL) {
        return;
    }
    xTaskCreate(camera_task, "camera", 8192, NULL, 4, &s_task);
}

void Camera_Start(void)
{
    if (s_task == NULL) {
        return;
    }
    if (!s_active) {
        ESP_LOGI(TAG, "收到 CAM_START");
    }
    s_active = true;
    s_last_remote_us = esp_timer_get_time();
    camera_send_status(CAM_STATE_STARTING, 0);
    xTaskNotifyGive(s_task);
}

void Camera_Stop(void)
{
    if (s_task == NULL) {
        return;
    }
    if (s_active) {
        ESP_LOGI(TAG, "收到 CAM_STOP");
    }
    s_active = false;
    camera_send_status(CAM_STATE_IDLE, 0);
    xTaskNotifyGive(s_task);
}

bool Camera_IsActive(void)
{
    return s_active;
}
