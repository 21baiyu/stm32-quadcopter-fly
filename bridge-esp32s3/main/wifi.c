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

static const char *TAG = "fc_now";

typedef struct {
    uint16_t len;
    uint8_t  data[FRAME_MAX_DATA];
} now_pkt_t;

static QueueHandle_t     s_rx_queue = NULL;
static SemaphoreHandle_t s_peer_lock = NULL;
static SemaphoreHandle_t s_tx_slots = NULL;   /* ESP-NOW 在途包配额，防止 TX 队列被图传塞爆 */
static uint8_t           s_peer_mac[6];
static volatile bool     s_peer_valid = false;

#define FC_TX_SLOTS  8

/* ESP-NOW 发送完成回调：归还一个在途配额 */
static void now_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    (void)mac_addr;
    (void)status;
    if (s_tx_slots) {
        xSemaphoreGive(s_tx_slots);
    }
}

/* -------------------------------------------------------------------------- */
/*                              校验和                                        */
/* -------------------------------------------------------------------------- */
uint8_t FC_WiFi_Checksum(const uint8_t *frame, uint16_t data_len)
{
    uint32_t sum = frame[0] + frame[1];
    for (uint16_t i = 0; i < data_len; i++) {
        sum += frame[FRAME_HEADER_LEN + i];
    }
    return (uint8_t)(sum & 0xFF);
}

/* -------------------------------------------------------------------------- */
/*                          确保对端 peer 已添加                              */
/* -------------------------------------------------------------------------- */
static esp_err_t ensure_peer(const uint8_t mac[6])
{
    if (esp_now_is_peer_exist(mac)) {
        return ESP_OK;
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
    return err;
}

/* -------------------------------------------------------------------------- */
/*                           ESP-NOW 接收回调                                  */
/* -------------------------------------------------------------------------- */
static void now_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (info == NULL || data == NULL ||
        len < (FRAME_HEADER_LEN + FRAME_TAIL_LEN) ||
        len > (FRAME_HEADER_LEN + FRAME_MAX_DATA + FRAME_TAIL_LEN)) {
        return;
    }

    uint16_t dlen = (uint16_t)(data[0] | (data[1] << 8));
    if (dlen > FRAME_MAX_DATA ||
        len != (FRAME_HEADER_LEN + dlen + FRAME_TAIL_LEN)) {
        return;
    }
    if (data[FRAME_HEADER_LEN + dlen] != FC_WiFi_Checksum(data, dlen)) {
        ESP_LOGW(TAG, "校验和错误，丢弃");
        return;
    }

    /* 固定遥控器白名单：只与这台遥控器（94:a9:90:31:98:ec）通信。
     * 其他遥控器的包在校验后直接丢弃，避免同场多台设备互相串控，
     * 也不会再反复打印"已绑定遥控器 MAC"。 */
    static const uint8_t s_allowed_rc[6] = { 0x94, 0xA9, 0x90, 0x31, 0x98, 0xEC };
    if (memcmp(info->src_addr, s_allowed_rc, 6) != 0) {
        return;
    }

    /* 记录遥控器 MAC，供 ACK/遥测回传 */
    if (!s_peer_valid || memcmp(s_peer_mac, info->src_addr, 6) != 0) {
        if (xSemaphoreTake(s_peer_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            memcpy(s_peer_mac, info->src_addr, 6);
            s_peer_valid = true;
            xSemaphoreGive(s_peer_lock);
            ensure_peer(s_peer_mac);
            ESP_LOGI(TAG, "已绑定遥控器 MAC: " MACSTR, MAC2STR(s_peer_mac));
        }
    }

    now_pkt_t pkt;
    pkt.len = dlen;
    memcpy(pkt.data, &data[FRAME_HEADER_LEN], dlen);
    xQueueSend(s_rx_queue, &pkt, 0);       /* 回调里不阻塞，满了就丢 */
}

/* -------------------------------------------------------------------------- */
/*                              初始化                                        */
/* -------------------------------------------------------------------------- */
esp_err_t FC_WiFi_Init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }

    /* 打印本机（飞机）MAC：遥控器端 FC_BIND_MAC 必须填这个值。
     * 注意区分：日志里"已绑定遥控器 MAC"打印的是发送方，即遥控器的 MAC。 */
    {
        uint8_t self_mac[6];
        esp_read_mac(self_mac, ESP_MAC_WIFI_STA);
        ESP_LOGI(TAG, "本机（飞机）MAC: " MACSTR, MAC2STR(self_mac));
    }

    s_rx_queue  = xQueueCreate(8, sizeof(now_pkt_t));
    s_peer_lock = xSemaphoreCreateMutex();
    s_tx_slots  = xSemaphoreCreateCounting(FC_TX_SLOTS, FC_TX_SLOTS);
    if (s_rx_queue == NULL || s_peer_lock == NULL || s_tx_slots == NULL) {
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
    ESP_ERROR_CHECK(esp_now_register_send_cb(now_send_cb));

    ESP_LOGI(TAG, "ESP-NOW 就绪, 信道=%d", ESPNOW_CHANNEL);
    return ESP_OK;
}

/* -------------------------------------------------------------------------- */
bool FC_WiFi_HasPeer(void)
{
    return s_peer_valid;
}

/* -------------------------------------------------------------------------- */
/*                              发送                                          */
/* -------------------------------------------------------------------------- */
/* 实际组帧发送，不管理 TX 配额 */
static int fc_wifi_send_raw(const void *data, uint16_t len)
{
    /* 本函数会被 UART/ACK/摄像头三个任务并发调用，缓冲区必须放栈上，
     * 不能共用 static，否则图传分包会被 ACK/遥测覆盖导致整帧丢弃 */
    uint8_t frame[FRAME_HEADER_LEN + FRAME_MAX_DATA + FRAME_TAIL_LEN];
    static const uint8_t bcast[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    static bool s_bcast_ready = false;
    const uint8_t *dst;

    if (data == NULL || len > FRAME_MAX_DATA) {
        return -1;
    }

    frame[0] = (uint8_t)(len & 0xFF);
    frame[1] = (uint8_t)(len >> 8);
    memcpy(&frame[FRAME_HEADER_LEN], data, len);
    frame[FRAME_HEADER_LEN + len] = FC_WiFi_Checksum(frame, len);

    /* 已识别遥控器 MAC 后全部走 11Mbps 单播；TX 队列由 s_tx_slots 限流，
     * 不会再出现之前"图传把队列塞爆导致单播 ACK 超时"的问题。 */
    dst = bcast;
    if (s_peer_valid) {
        dst = s_peer_mac;
    } else if (!s_bcast_ready) {
        ensure_peer(bcast);
        s_bcast_ready = true;
    }

    esp_err_t err = esp_now_send(dst, frame, FRAME_HEADER_LEN + len + FRAME_TAIL_LEN);
    return err == ESP_OK ? (FRAME_HEADER_LEN + len + FRAME_TAIL_LEN) : -1;
}

int FC_WiFi_Send(const void *data, uint16_t len)
{
    if (s_tx_slots == NULL) {
        return fc_wifi_send_raw(data, len);
    }
    if (xSemaphoreTake(s_tx_slots, 0) != pdTRUE) {
        return -1;                      /* 在途包已满，遥测直接丢，优先保图传 */
    }
    int ret = fc_wifi_send_raw(data, len);
    if (ret < 0) {
        xSemaphoreGive(s_tx_slots);
    }
    return ret;
}

int FC_WiFi_SendWait(const void *data, uint16_t len, uint32_t timeout_ms)
{
    if (s_tx_slots == NULL) {
        return fc_wifi_send_raw(data, len);
    }

    /* 先拿到一个在途配额，再发送；配额由 ESP-NOW 发送完成回调归还。
     * 这样图传不会因为 esp_now_send 只是"入队成功"就把队列瞬间塞满。 */
    if (xSemaphoreTake(s_tx_slots, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return -1;
    }

    int ret = fc_wifi_send_raw(data, len);
    if (ret < 0) {
        xSemaphoreGive(s_tx_slots);
    }
    return ret;
}

/* -------------------------------------------------------------------------- */
/*                              接收                                          */
/* -------------------------------------------------------------------------- */
int FC_WiFi_Recv(void *buf, uint16_t max_len, uint16_t *out_len, int timeout_ms)
{
    if (out_len) {
        *out_len = 0;
    }
    if (buf == NULL || s_rx_queue == NULL) {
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
