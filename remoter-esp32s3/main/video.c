/*
 * 摄像头画面显示（遥控器端）
 *
 * 接收飞控 0x82 视频分包，在 PSRAM 中重组 160x120 RGB565 原始帧，
 * 2 倍放大成 320x240 后显示在 LVGL 摄像头页上。
 */

#include "video.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_lvgl_port.h"

#include "LCD.h"
#include "wifi.h"

LV_FONT_DECLARE(lv_font_cam16);

static const char *TAG = "video";

#define VID_W               LCD_H_RES
#define VID_H               LCD_V_RES
#define VID_SRC_W           96
#define VID_SRC_H           96
#define VID_SRC_BYTES       (VID_SRC_W * VID_SRC_H * 2)
#define VID_FB_SIZE         (VID_W * VID_H * 2)     /* RGB565 */
#define VID_FRAME_MAX       (48 * 1024)
#define VID_HDR_LEN         6
#define VID_WAIT_TIMEOUT_US (2000000LL)

static lv_obj_t *s_screen;
static lv_obj_t *s_img;
static lv_obj_t *s_lbl_wait;
static lv_obj_t *s_lbl_fps;
static lv_obj_t *s_lbl_hint;

static lv_img_dsc_t s_dsc;
static uint8_t *s_fb[2];
static uint8_t *s_jpg[2];
static int      s_fb_idx;
static int      s_jpg_wr;
static bool     s_mem_ok;

static SemaphoreHandle_t s_frame_sem;
static volatile bool     s_active;
static volatile bool     s_ready;
static int               s_ready_idx;
static uint32_t          s_ready_len;
static volatile int64_t  s_last_frame_us;
static volatile uint32_t s_frames;
static uint32_t          s_fps;
static uint32_t          s_fps_last;

/* 飞控回传的摄像头状态（0x83） */
static volatile uint8_t  s_fc_state;
static volatile uint16_t s_fc_code;
static volatile int64_t  s_fc_status_us;

/* 重组状态：只在 WiFi 接收回调（同一任务）中访问 */
#define VID_CHUNK       234
#define VID_CHUNKS_MAX  ((VID_SRC_BYTES + VID_CHUNK - 1) / VID_CHUNK)
static bool     s_rx_started;
static uint8_t  s_rx_id;
static uint32_t s_rx_total;
static uint16_t s_rx_got;
static uint8_t  s_rx_map[(VID_CHUNKS_MAX + 7) / 8];
static volatile uint32_t s_pkt_rx;
static volatile uint32_t s_frame_full;
static volatile uint32_t s_frame_part;
static volatile uint32_t s_frame_drop;

/* -------------------------------------------------------------------------- */
static uint8_t *video_alloc(size_t size)
{
    uint8_t *p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p == NULL) {
        ESP_LOGW(TAG, "PSRAM 分配 %u 字节失败，退回内部 RAM", (unsigned)size);
        p = heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    return p;
}

/* -------------------------------------------------------------------------- */
static void video_decode_task(void *arg)
{
    (void)arg;
    uint32_t fail_cnt = 0;

    while (1) {
        if (xSemaphoreTake(s_frame_sem, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (!s_active) {
            s_ready = false;
            continue;
        }

        int idx = s_ready_idx;
        uint32_t len = s_ready_len;
        s_ready = false;

        if (len < VID_SRC_BYTES) {
            if ((fail_cnt++ % 20) == 0) {
                ESP_LOGW(TAG, "帧长度异常: %u", (unsigned)len);
            }
            continue;
        }
        if (!s_active) {
            continue;                     /* 已退出摄像头页，丢弃结果 */
        }

        /* 96x96 RGB565 最近邻放大到 320x240 */
        int out = s_fb_idx ^ 1;
        const uint16_t *src = (const uint16_t *)s_jpg[idx];
        uint16_t *dst = (uint16_t *)s_fb[out];
        for (int y = 0; y < VID_H; y++) {
            int sy = y * VID_SRC_H / VID_H;
            const uint16_t *srow = src + sy * VID_SRC_W;
            uint16_t *drow = dst + y * VID_W;
            for (int x = 0; x < VID_W; x++) {
                uint16_t p = srow[x * VID_SRC_W / VID_W];
                /* 摄像头 RGB565 是大端（高字节在前），ST7789 也是大端。
                 * 本工程 LV_COLOR_16_SWAP=1，LVGL 图像数据要按大端存放，
                 * 所以这里不能再交换；只有 LV_COLOR_16_SWAP=0 时才需要换字节。 */
#if LV_COLOR_16_SWAP == 0
                p = (uint16_t)((p >> 8) | (p << 8));
#endif
                drow[x] = p;
            }
        }

        lvgl_port_lock(0);
        s_fb_idx = out;
        s_dsc.data = s_fb[out];
        lv_img_cache_invalidate_src(&s_dsc);
        lv_img_set_src(s_img, &s_dsc);
        lv_obj_invalidate(s_img);
        if (s_lbl_wait != NULL) {
            lv_obj_add_flag(s_lbl_wait, LV_OBJ_FLAG_HIDDEN);
        }
        lvgl_port_unlock();

        s_last_frame_us = esp_timer_get_time();
        s_frames++;
    }
}

/* -------------------------------------------------------------------------- */
static void video_timer_cb(lv_timer_t *t)
{
    (void)t;
    if (s_lbl_fps == NULL) {
        return;
    }

    uint32_t f = s_frames;
    s_fps = f - s_fps_last;
    s_fps_last = f;

    if (!s_active || !s_mem_ok) {
        return;
    }

    lv_label_set_text_fmt(s_lbl_fps, "CAM %u fps", (unsigned)s_fps);

    ESP_LOGI(TAG, "rx pkt=%lu full=%lu part=%lu drop=%lu fps=%lu",
             (unsigned long)s_pkt_rx, (unsigned long)s_frame_full,
             (unsigned long)s_frame_part, (unsigned long)s_frame_drop,
             (unsigned long)s_fps);

    bool no_frame = (s_last_frame_us == 0) ||
                    ((esp_timer_get_time() - s_last_frame_us) >
                     VID_WAIT_TIMEOUT_US);
    if (no_frame) {
        if (s_lbl_wait != NULL) {
            /* 飞控状态 3 秒内有效才显示，避免过期状态误导 */
            bool fresh = (s_fc_status_us != 0) &&
                         ((esp_timer_get_time() - s_fc_status_us) < 3000000LL);
            if (fresh && s_fc_state == 3) {
                lv_label_set_text_fmt(s_lbl_wait, "FC CAM ERROR 0x%X",
                                      (unsigned)s_fc_code);
            } else if (fresh && s_fc_state == 2) {
                lv_label_set_text(s_lbl_wait, "FC CAM STREAMING, WAIT IMAGE");
            } else if (fresh && s_fc_state == 1) {
                lv_label_set_text(s_lbl_wait, "FC CAM STARTING...");
            } else {
                lv_label_set_text(s_lbl_wait, "等待飞控画面");
            }
            lv_obj_clear_flag(s_lbl_wait, LV_OBJ_FLAG_HIDDEN);
        }
    } else if (s_lbl_wait != NULL) {
        lv_obj_add_flag(s_lbl_wait, LV_OBJ_FLAG_HIDDEN);
    }
}

/* -------------------------------------------------------------------------- */
void Video_Init(void)
{
    s_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(s_screen, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_screen, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s_screen, LV_OBJ_FLAG_SCROLLABLE);

    s_fb[0] = video_alloc(VID_FB_SIZE);
    s_fb[1] = video_alloc(VID_FB_SIZE);
    s_jpg[0] = video_alloc(VID_FRAME_MAX);
    s_jpg[1] = video_alloc(VID_FRAME_MAX);
    s_mem_ok = (s_fb[0] && s_fb[1] && s_jpg[0] && s_jpg[1]);

    if (s_mem_ok) {
        memset(s_fb[0], 0, VID_FB_SIZE);
        memset(s_fb[1], 0, VID_FB_SIZE);

        s_dsc.header.always_zero = 0;
        s_dsc.header.w = VID_W;
        s_dsc.header.h = VID_H;
        s_dsc.header.cf = LV_IMG_CF_TRUE_COLOR;
        s_dsc.data_size = VID_FB_SIZE;
        s_dsc.data = s_fb[0];

        s_img = lv_img_create(s_screen);
        lv_img_set_src(s_img, &s_dsc);
        lv_obj_align(s_img, LV_ALIGN_CENTER, 0, 0);
        lv_obj_clear_flag(s_img, LV_OBJ_FLAG_SCROLLABLE);
    } else {
        ESP_LOGE(TAG, "显示/JPEG 缓冲分配失败，无法显示视频");
        lv_obj_t *err = lv_label_create(s_screen);
        lv_label_set_text(err, "内存不足，无法显示视频");
        lv_obj_set_style_text_font(err, &lv_font_cam16, 0);
        lv_obj_set_style_text_color(err, lv_color_white(), 0);
        lv_obj_center(err);
    }

    /* 左上角帧率 */
    s_lbl_fps = lv_label_create(s_screen);
    lv_label_set_text(s_lbl_fps, "CAM 0 fps");
    lv_obj_set_style_text_color(s_lbl_fps, lv_color_hex(0x00FF80), 0);
    lv_obj_set_style_bg_color(s_lbl_fps, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_lbl_fps, LV_OPA_50, 0);
    lv_obj_set_style_pad_all(s_lbl_fps, 2, 0);
    lv_obj_align(s_lbl_fps, LV_ALIGN_TOP_LEFT, 4, 3);

    /* 中央提示 */
    s_lbl_wait = lv_label_create(s_screen);
    lv_label_set_text(s_lbl_wait, "等待飞控画面");
    lv_obj_set_style_text_font(s_lbl_wait, &lv_font_cam16, 0);
    lv_obj_set_style_text_color(s_lbl_wait, lv_color_white(), 0);
    lv_obj_center(s_lbl_wait);

    /* 底部操作提示 */
    s_lbl_hint = lv_label_create(s_screen);
    lv_label_set_text(s_lbl_hint, "IO9/返回键 退出");
    lv_obj_set_style_text_font(s_lbl_hint, &lv_font_cam16, 0);
    lv_obj_set_style_text_color(s_lbl_hint, lv_color_hex(0xC0C0C0), 0);
    lv_obj_set_style_bg_color(s_lbl_hint, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_lbl_hint, LV_OPA_50, 0);
    lv_obj_set_style_pad_all(s_lbl_hint, 2, 0);
    lv_obj_align(s_lbl_hint, LV_ALIGN_BOTTOM_MID, 0, -3);

    s_frame_sem = xSemaphoreCreateBinary();
    if (s_mem_ok && s_frame_sem != NULL) {
        /* 解码任务优先级低于 LVGL/控制任务，保证图传不抢占摇杆刷新 */
        xTaskCreate(video_decode_task, "video", 6144, NULL, 3, NULL);
    }

    lv_timer_create(video_timer_cb, 1000, NULL);
    ESP_LOGI(TAG, "摄像头页就绪, 缓冲%s", s_mem_ok ? "已分配" : "分配失败");
}

/* -------------------------------------------------------------------------- */
lv_obj_t *Video_GetScreen(void)
{
    return s_screen;
}

/* 由 UI 在 LVGL 持锁时调用 */
void Video_Start(void)
{
    if (!s_mem_ok) {
        return;
    }

    s_active = false;                   /* 先停解码落地，避免写旧缓冲 */
    s_ready = false;
    s_rx_started = false;
    s_rx_got = 0;
    memset(s_rx_map, 0, sizeof(s_rx_map));
    s_pkt_rx = 0;
    s_frame_full = 0;
    s_frame_part = 0;
    s_frame_drop = 0;
    s_jpg_wr = 0;
    s_fb_idx = 0;
    s_frames = 0;
    s_fps_last = 0;
    s_fps = 0;
    s_last_frame_us = 0;
    s_fc_state = 0xFF;
    s_fc_code = 0;
    s_fc_status_us = 0;

    memset(s_fb[0], 0, VID_FB_SIZE);
    memset(s_fb[1], 0, VID_FB_SIZE);

    s_dsc.data = s_fb[0];
    if (s_img != NULL) {
        lv_img_cache_invalidate_src(&s_dsc);
        lv_img_set_src(s_img, &s_dsc);
        lv_obj_invalidate(s_img);
    }
    if (s_lbl_wait != NULL) {
        lv_label_set_text(s_lbl_wait, "等待飞控画面");
        lv_obj_clear_flag(s_lbl_wait, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_lbl_fps != NULL) {
        lv_label_set_text(s_lbl_fps, "CAM 0 fps");
    }

    s_active = true;
}

/* 由 UI 在 LVGL 持锁时调用 */
void Video_Stop(void)
{
    s_active = false;
    s_ready = false;
    s_rx_started = false;
    s_rx_got = 0;

    if (s_mem_ok) {
        s_fb_idx = 0;
        s_dsc.data = s_fb[0];
        if (s_img != NULL) {
            lv_img_cache_invalidate_src(&s_dsc);
            lv_img_set_src(s_img, &s_dsc);
        }
    }
}

bool Video_IsActive(void)
{
    return s_active;
}

void Video_OnStatus(uint8_t state, uint16_t code)
{
    if (!s_active) {
        return;
    }
    s_fc_state = state;
    s_fc_code = code;
    s_fc_status_us = esp_timer_get_time();
}

/* -------------------------------------------------------------------------- */
/* 结束当前帧：完整帧直接交解码；新帧到来时，收到 70% 以上也交解码，
 * 缺的包在缓冲区里是 0，画面上会有少量黑块，但不会因为丢一包就整帧没有。 */
static void video_finalize_rx(bool allow_partial)
{
    if (!s_rx_started) {
        return;
    }
    if (!s_ready) {
        uint32_t need = allow_partial ? (s_rx_total * 7u / 10u) : s_rx_total;
        if (s_rx_got >= need) {
            s_ready = true;
            s_ready_idx = s_jpg_wr;
            s_ready_len = s_rx_total;
            xSemaphoreGive(s_frame_sem);
            s_jpg_wr ^= 1;
            if (allow_partial) {
                s_frame_part++;
            } else {
                s_frame_full++;
            }
        } else if (allow_partial) {
            s_frame_drop++;
        }
    }
    s_rx_started = false;
}

void Video_OnPacket(const uint8_t *data, uint16_t len)
{
    if (!s_active || !s_mem_ok || data == NULL ||
        len < (VID_HDR_LEN + 1)) {
        return;
    }
    if (data[0] != WIFI_TYPE_CAM_FRAME) {
        return;
    }
    s_pkt_rx++;

    uint8_t  fid   = data[1];
    uint32_t off   = (uint32_t)data[2] | ((uint32_t)data[3] << 8);
    uint32_t total = (uint32_t)data[4] | ((uint32_t)data[5] << 8);
    uint16_t n     = (uint16_t)(len - VID_HDR_LEN);

    if (total == 0 || total > VID_FRAME_MAX) {
        return;
    }

    if (!s_rx_started || fid != s_rx_id) {
        video_finalize_rx(true);
        s_rx_started = true;
        s_rx_id = fid;
        s_rx_total = total;
        s_rx_got = 0;
        memset(s_rx_map, 0, sizeof(s_rx_map));
        memset(s_jpg[s_jpg_wr], 0, VID_SRC_BYTES);  /* 缺包位置保持黑色 */
    }

    if (total != s_rx_total || off >= s_rx_total ||
        (off + n) > s_rx_total) {
        return;
    }

    uint32_t idx = off / VID_CHUNK;
    if (idx >= VID_CHUNKS_MAX) {
        return;
    }
    if ((off % VID_CHUNK) != 0 && (off + n) != s_rx_total) {
        return;
    }

    uint8_t mask = (uint8_t)(1u << (idx & 7u));
    if (s_rx_map[idx >> 3] & mask) {
        return;                     /* 重复包 */
    }
    s_rx_map[idx >> 3] |= mask;

    memcpy(&s_jpg[s_jpg_wr][off], &data[VID_HDR_LEN], n);
    s_rx_got = (uint16_t)(s_rx_got + n);

    if (s_rx_got >= s_rx_total) {
        video_finalize_rx(false);
    }
}
