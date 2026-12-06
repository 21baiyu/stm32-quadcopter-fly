#include "wifi.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"

#include "video.h"

static const char *TAG = "wifi";

typedef struct {
    uint16_t len;
    uint8_t  data[WIFI_FRAME_MAX_DATA];
} now_pkt_t;

static QueueHandle_t     s_rx_queue = NULL;
static SemaphoreHandle_t s_peer_lock = NULL;
static uint8_t           s_peer_mac[6];
static volatile bool     s_peer_valid = false;
static bool              s_inited = false;

/* 硬绑定飞控 MAC：遥控器只接收这台飞行器的数据，也只向它发送。
 * 实测飞机启动日志："本机（飞机）MAC: 94:a9:90:32:0b:3c"
 * 换飞机时改这 6 个字节并重新烧录遥控器固件。 */
static const uint8_t FC_BIND_MAC[6] = { 0x94, 0xa9, 0x90, 0x32, 0x0b, 0x3c };

/* -------------------------------------------------------------------------- */
/*                              帧校验                                        */
/* -------------------------------------------------------------------------- */
uint8_t WIFI_Checksum(const uint8_t *frame, uint16_t data_len)
{
    uint32_t sum = frame[0] + frame[1];
    for (uint16_t i = 0; i < data_len; i++) {
        sum += frame[WIFI_FRAME_HEADER_LEN + i];
    }
    return (uint8_t)(sum & 0xFF);
}

/* -------------------------------------------------------------------------- */
/*                          确保对端 peer 已添加                              */
/* -------------------------------------------------------------------------- */
static void ensure_peer(const uint8_t mac[6])
{
    if (esp_now_is_peer_exist(mac)) {
        return;
    }
    esp_now_peer_info_t peer = { 0 };
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = ESPNOW_CHANNEL;
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;
    /* 广播用于发现，保持默认速率；单播提高速率以承载图传 */
    bool bcast = true;
    for (int i = 0; i < 6; i++) {
        if (mac[i] != 0xFF) {
            bcast = false;
            break;
        }
    }
    esp_err_t err = esp_now_add_peer(&peer);
    if (err == ESP_OK && !bcast) {
        esp_now_rate_config_t rate_cfg = {
            .phymode = WIFI_PHY_MODE_11B,
            .rate    = WIFI_PHY_RATE_11M_L,
        };
        esp_now_set_peer_rate_config(mac, &rate_cfg);
    }
}

/* -------------------------------------------------------------------------- */
/*                           ESP-NOW 接收回调                                  */
/* -------------------------------------------------------------------------- */
static void now_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (info == NULL || data == NULL ||
        len < (WIFI_FRAME_HEADER_LEN + WIFI_FRAME_TAIL_LEN) ||
        len > (WIFI_FRAME_HEADER_LEN + WIFI_FRAME_MAX_DATA + WIFI_FRAME_TAIL_LEN)) {
        return;
    }

    /* 只接受已绑定飞控的包，其他设备（别人的飞机）一律丢弃 */
    if (memcmp(info->src_addr, FC_BIND_MAC, 6) != 0) {
        return;
    }

    uint16_t dlen = (uint16_t)(data[0] | (data[1] << 8));
    if (dlen > WIFI_FRAME_MAX_DATA ||
        len != (WIFI_FRAME_HEADER_LEN + dlen + WIFI_FRAME_TAIL_LEN)) {
        return;
    }
    if (data[WIFI_FRAME_HEADER_LEN + dlen] != WIFI_Checksum(data, dlen)) {
        ESP_LOGW(TAG, "校验和错误，丢弃");
        return;
    }

    /* 首次收到即记录飞控 MAC，此后单播发送 */
    if (!s_peer_valid || memcmp(s_peer_mac, info->src_addr, 6) != 0) {
        if (xSemaphoreTake(s_peer_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            memcpy(s_peer_mac, info->src_addr, 6);
            s_peer_valid = true;
            xSemaphoreGive(s_peer_lock);
            ensure_peer(s_peer_mac);
            ESP_LOGI(TAG, "已识别飞控 MAC: " MACSTR, MAC2STR(s_peer_mac));
        }
    }

    /* 视频分包直接交给 video 模块重组，不进入接收队列
     * （一帧约 50 包，会挤爆现有队列） */
    if (dlen >= 1 && data[WIFI_FRAME_HEADER_LEN] == WIFI_TYPE_CAM_FRAME) {
        Video_OnPacket(&data[WIFI_FRAME_HEADER_LEN], dlen);
        return;
    }
    /* 摄像头状态：[0x83][state][code_lo][code_hi] */
    if (dlen >= 4 && data[WIFI_FRAME_HEADER_LEN] == WIFI_TYPE_CAM_STATUS) {
        const uint8_t *p = &data[WIFI_FRAME_HEADER_LEN];
        Video_OnStatus(p[1], (uint16_t)(p[2] | (p[3] << 8)));
        return;
    }

    now_pkt_t pkt;
    pkt.len = dlen;
    memcpy(pkt.data, &data[WIFI_FRAME_HEADER_LEN], dlen);
    xQueueSend(s_rx_queue, &pkt, 0);
}

/* -------------------------------------------------------------------------- */
/*                              初始化                                        */
/* -------------------------------------------------------------------------- */
esp_err_t WIFI_Init(void)
{
    if (s_inited) {
        return ESP_OK;
    }

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }

    /* 打印本机（遥控器）MAC：飞机端白名单必须填这个值。
     * 注意区分：日志里"已绑定飞控 MAC"打印的是飞机的 MAC。 */
    {
        uint8_t self_mac[6];
        esp_read_mac(self_mac, ESP_MAC_WIFI_STA);
        ESP_LOGI(TAG, "本机（遥控器）MAC: " MACSTR, MAC2STR(self_mac));
    }

    s_rx_queue  = xQueueCreate(32, sizeof(now_pkt_t));
    s_peer_lock = xSemaphoreCreateMutex();
    if (s_rx_queue == NULL || s_peer_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    /* ESP-NOW 不连路由器，但必须固定信道 */
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    /* 关闭 Wi-Fi 省电：图传是连续大包突发，省电模式会成片丢包 */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(now_recv_cb));

    /* 硬绑定飞控：启动时就把目标 MAC 加为 peer 并置为已连接，
     * 不必等它先发包，也不会再被其他飞机抢占 */
    memcpy(s_peer_mac, FC_BIND_MAC, 6);
    s_peer_valid = true;
    ensure_peer(s_peer_mac);
    ESP_LOGI(TAG, "已绑定飞控 MAC: " MACSTR "（硬编码）", MAC2STR(s_peer_mac));

    s_inited = true;
    ESP_LOGI(TAG, "ESP-NOW 就绪, 信道=%d", ESPNOW_CHANNEL);
    return ESP_OK;
}

/* -------------------------------------------------------------------------- */
/*                              状态查询                                      */
/* -------------------------------------------------------------------------- */
bool WIFI_IsConnected(void)
{
    return s_peer_valid;
}

int WIFI_GetRssi(void)
{
    return 0;
}

/* -------------------------------------------------------------------------- */
/*                              发送                                          */
/* -------------------------------------------------------------------------- */
int WIFI_SendPacket(const void *data, uint16_t len)
{
    /* 本函数会被 fc_link_task（心跳/控制帧）和 UI 任务（摄像头开关命令）
     * 并发调用，缓冲区必须放栈上，不能共用 static，否则 CAM_START 可能
     * 被 50Hz 控制帧覆盖，飞控收不到开始推流命令。 */
    uint8_t frame[WIFI_FRAME_HEADER_LEN + WIFI_FRAME_MAX_DATA + WIFI_FRAME_TAIL_LEN];

    if (!s_inited || data == NULL || len > WIFI_FRAME_MAX_DATA) {
        return -1;
    }

    frame[0] = (uint8_t)(len & 0xFF);
    frame[1] = (uint8_t)(len >> 8);
    memcpy(&frame[WIFI_FRAME_HEADER_LEN], data, len);
    frame[WIFI_FRAME_HEADER_LEN + len] = WIFI_Checksum(frame, len);

    const uint8_t *dst = s_peer_valid ? s_peer_mac : FC_BIND_MAC;
    esp_err_t err = esp_now_send(dst, frame, WIFI_FRAME_HEADER_LEN + len + WIFI_FRAME_TAIL_LEN);
    return err == ESP_OK ? (WIFI_FRAME_HEADER_LEN + len + WIFI_FRAME_TAIL_LEN) : -1;
}

/* -------------------------------------------------------------------------- */
/*                              接收                                          */
/* -------------------------------------------------------------------------- */
int WIFI_RecvPacket(void *buf, uint16_t max_len, uint16_t *out_len, int timeout_ms)
{
    if (out_len) {
        *out_len = 0;
    }
    if (!s_inited || buf == NULL || s_rx_queue == NULL) {
        return -1;
    }

    now_pkt_t pkt;
    if (xQueueReceive(s_rx_queue, &pkt, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return 0;                          /* 超时 */
    }

    uint16_t copy_len = (pkt.len > max_len) ? max_len : pkt.len;
    memcpy(buf, pkt.data, copy_len);
    if (out_len) {
        *out_len = copy_len;
    }
    return (int)copy_len;
}
