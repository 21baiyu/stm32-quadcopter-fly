#include "key.h"

#include <stddef.h>
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "key";

#define DEBOUNCE_CNT        2       /* 2 次扫描 ≈ 20ms 消抖 */
#define LONG_PRESS_MS       2000    /* 长按判定 2 秒 */
#define SHORT_MAX_MS        1200    /* 松开时短按最大时长 */
#define POWER_HOLD_1S_MS    1000
#define POWER_HOLD_2S_MS    2000
#define RESET_COMBO_MS      2000

typedef struct {
    gpio_num_t   pin;
    key_event_t  short_ev;
    key_event_t  long_ev;       /* KEY_EVENT_NONE 表示无长按功能 */
    bool         short_on_press;
    bool         down;
    uint8_t      cnt;
    int64_t      press_us;
    bool         long_done;
} key_item_t;

static key_item_t s_keys[] = {
    { KEY_SPEED_GPIO,  KEY_EVENT_SPEED,    KEY_EVENT_LASER,       false, false, 0, 0, false },
    { KEY_MODE_GPIO,   KEY_EVENT_FMODE,    KEY_EVENT_HEAD_TOGGLE, false, false, 0, 0, false },
    { KEY_OK_GPIO,     KEY_EVENT_OK,       KEY_EVENT_NONE,        false, false, 0, 0, false },
    { KEY_BACK_GPIO,   KEY_EVENT_BACK,     KEY_EVENT_MENU,        false, false, 0, 0, false },
    { KEY_STOP_GPIO,   KEY_EVENT_UP,       KEY_EVENT_NONE,        true,  false, 0, 0, false },
    { KEY_DOWN_GPIO,   KEY_EVENT_DOWN,     KEY_EVENT_NONE,        true,  false, 0, 0, false },
    { KEY_SENSOR_GPIO, KEY_EVENT_SENSOR,   KEY_EVENT_NONE,        true,  false, 0, 0, false },
    { KEY_VIDEO_GPIO,  KEY_EVENT_VIDEO,    KEY_EVENT_NONE,        false, false, 0, 0, false },
};
#define KEY_NUM (sizeof(s_keys) / sizeof(s_keys[0]))

/* 电源键 */
static bool    s_pwr_down;
static uint8_t s_pwr_cnt;
static int64_t s_pwr_press_us;
static bool    s_pwr_1s_done;
static bool    s_pwr_2s_done;
static bool    s_pwr_suppress;      /* 上电时已按住，松开前不响应 */

/* IO42 + IO15 组合复位 */
static int64_t s_combo_start_us;
static bool    s_combo_fired;
static bool    s_combo_suppress;
static bool    s_ok_combo;          /* IO15 本轮按下曾与 IO42 组合，松开不上报 OK */

/* 事件队列，避免同一扫描周期多个事件被丢弃 */
static key_event_t s_queue[8];
static int s_q_head;
static int s_q_tail;

static bool raw_pressed(gpio_num_t pin)
{
    return gpio_get_level(pin) == 0;   /* 低电平按下 */
}

/* 返回 true 表示消抖后的状态发生了翻转 */
static bool debounce_update(gpio_num_t pin, bool *state, uint8_t *cnt)
{
    bool raw = raw_pressed(pin);

    if (raw != *state) {
        if (++(*cnt) >= DEBOUNCE_CNT) {
            *state = raw;
            *cnt = 0;
            return true;
        }
    } else {
        *cnt = 0;
    }
    return false;
}

static void key_push(key_event_t ev)
{
    if (ev == KEY_EVENT_NONE) {
        return;
    }
    int next = (s_q_head + 1) % (int)(sizeof(s_queue) / sizeof(s_queue[0]));
    if (next == s_q_tail) {
        return;                         /* 队列满，丢弃 */
    }
    s_queue[s_q_head] = ev;
    s_q_head = next;
}

static bool key_pop(key_event_t *ev)
{
    if (s_q_tail == s_q_head) {
        return false;
    }
    *ev = s_queue[s_q_tail];
    s_q_tail = (s_q_tail + 1) % (int)(sizeof(s_queue) / sizeof(s_queue[0]));
    return true;
}

void KEY_Init(void)
{
    uint64_t mask = 1ULL << KEY_POWER_GPIO;
    for (int i = 0; i < (int)KEY_NUM; i++) {
        mask |= 1ULL << s_keys[i].pin;
    }

    gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);

    for (int i = 0; i < (int)KEY_NUM; i++) {
        s_keys[i].down = raw_pressed(s_keys[i].pin);
        s_keys[i].cnt = 0;
        s_keys[i].long_done = false;
        s_keys[i].press_us = 0;
    }

    /* 电池供电开机时电源键仍被按住：从启动时刻开始计时，2 秒后开机 */
    s_pwr_down = raw_pressed(KEY_POWER_GPIO);
    s_pwr_cnt = 0;
    s_pwr_press_us = esp_timer_get_time();
    s_pwr_1s_done = false;
    s_pwr_2s_done = false;
    s_pwr_suppress = false;

    s_combo_start_us = 0;
    s_combo_fired = false;
    s_ok_combo = false;
    s_combo_suppress = s_pwr_down && s_keys[2].down;   /* 上电即同时按住则不触发 */

    s_q_head = 0;
    s_q_tail = 0;

    ESP_LOGI(TAG, "KEY_Init done");
}

key_event_t KEY_Scan(void)
{
    int64_t now = esp_timer_get_time();
    bool edge[KEY_NUM] = { false };
    bool combo_clear = false;

    /* ---------- 1. 所有普通按键消抖 ---------- */
    for (int i = 0; i < (int)KEY_NUM; i++) {
        edge[i] = debounce_update(s_keys[i].pin, &s_keys[i].down, &s_keys[i].cnt);
    }
    bool pwr_edge = debounce_update(KEY_POWER_GPIO, &s_pwr_down, &s_pwr_cnt);

    /* ---------- 2. 组合键：IO42 + IO15 长按 2 秒 ---------- */
    bool ok_down = s_keys[2].down;      /* 表中第 3 项为 IO15 */

    if (s_pwr_down && ok_down) {
        s_ok_combo = true;
        if (!s_combo_suppress) {
            if (s_combo_start_us == 0) {
                s_combo_start_us = now;
            }
            if (!s_combo_fired &&
                (now - s_combo_start_us) / 1000 >= RESET_COMBO_MS) {
                s_combo_fired = true;
                key_push(KEY_EVENT_RESET);
            }
        }
    } else {
        s_combo_start_us = 0;
        s_combo_fired = false;
        if (!s_pwr_down && !ok_down) {
            s_combo_suppress = false;
            combo_clear = true;
        }
    }

    /* ---------- 3. 普通按键事件（短按 / 长按） ---------- */
    for (int i = 0; i < (int)KEY_NUM; i++) {
        key_item_t *k = &s_keys[i];

        if (edge[i] && k->down) {
            k->press_us = now;
            k->long_done = false;
            if (k->short_on_press) {
                /* IO15 在电源键按下时让位给复位组合 */
                bool suppress = (k->pin == KEY_OK_GPIO) && (s_pwr_down || s_combo_start_us != 0);
                if (!suppress) {
                    key_push(k->short_ev);
                }
            }
        } else if (edge[i] && !k->down) {
            int64_t held_ms = (now - k->press_us) / 1000;
            if (!k->short_on_press && !k->long_done && held_ms <= SHORT_MAX_MS) {
                /* 与电源键组成复位组合时，松开不再上报“确定” */
                bool combo = (k->pin == KEY_OK_GPIO) && s_ok_combo;
                if (!combo) {
                    key_push(k->short_ev);
                }
            }
            k->long_done = false;
        }

        if (k->down && k->long_ev != KEY_EVENT_NONE && !k->long_done) {
            int64_t held_ms = (now - k->press_us) / 1000;
            if (held_ms >= LONG_PRESS_MS) {
                k->long_done = true;
                key_push(k->long_ev);
            }
        }
    }

    /* ---------- 4. 电源键 1s / 2s ---------- */
    if (pwr_edge && s_pwr_down) {
        s_pwr_press_us = now;
        s_pwr_1s_done = false;
        s_pwr_2s_done = false;
        s_pwr_suppress = false;
    }
    if (!s_pwr_down) {
        s_pwr_suppress = false;
        s_pwr_1s_done = false;
        s_pwr_2s_done = false;
    } else if (!s_pwr_suppress) {
        int64_t held_ms = (now - s_pwr_press_us) / 1000;
        if (ok_down) {
            /* 与 IO15 组成复位组合时，不触发电源开关机 */
            s_pwr_1s_done = true;
            s_pwr_2s_done = true;
        } else if (!s_pwr_2s_done && held_ms >= POWER_HOLD_2S_MS) {
            s_pwr_1s_done = true;
            s_pwr_2s_done = true;
            key_push(KEY_EVENT_POWER_HOLD_2S);
        } else if (!s_pwr_1s_done && held_ms >= POWER_HOLD_1S_MS) {
            s_pwr_1s_done = true;
            key_push(KEY_EVENT_POWER_HOLD_1S);
        }
    }

    if (combo_clear) {
        s_ok_combo = false;
    }

    key_event_t ev = KEY_EVENT_NONE;
    key_pop(&ev);
    return ev;
}
