/*
 * 飞控端 STM32 链路（UART1）
 *
 * 硬件连接（与 xydFlyerV1.3 / HARDWARE/src/uart_syslink.c 一一对应）：
 *   ESP32 GPIO2  -> STM32 PA3 (USART2_RX)
 *   ESP32 GPIO45 <- STM32 PA2 (USART2_TX)
 *   USART2：1,000,000 bps，8N1，无流控
 *
 * 双向数据：
 *   下行：遥控器控制帧（fc_control_t）-> ATKP DOWN_REMOTER(0x50) 发给 STM32
 *   上行：STM32 直接输出「四轴飞行器」工程的 A5 5A 10 字节遥测帧，
 *         本模块只做帧边界切分并原样转发给遥控器（[0x81][pair][10B]），不再翻译字段
 *
 * 遥测帧格式（与 STM32 侧 atkp.c 的 telemSendFrame 对应）：
 *   [0xA5][0x5A][type][6 字节数据][sum]，5 种 type 每 50ms 轮发一遍
 *   0x01 陀螺 / 0x03 气压 / 0x04 激光 / 0x05 光流 / 0x07 电机+姿态
 */
#include "fc_bridge.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "atkp.h"
#include "wifi.h"

static const char *TAG = "fc_bridge";

/* ------------------------------ 串口参数 ------------------------------ */
#define FC_UART_NUM      UART_NUM_1
#define FC_UART_TX_GPIO  GPIO_NUM_2
#define FC_UART_RX_GPIO  GPIO_NUM_45
#define FC_UART_BAUD     1000000
#define FC_UART_RX_BUF   4096
#define FC_UART_TX_BUF   2048

/* --------------------------- STM32 遥测帧 --------------------------- */
#define TELEM_SYNC0       0xA5
#define TELEM_SYNC1       0x5A
#define TELEM_FRAME_LEN   10
#define TELEM_TYPE_MOTOR  0x07

/* --------------------------- 遥控量换算参数 --------------------------- */
/* 三个速度档位只改俯仰/横滚倾角上限，取自原厂遥控器（4°/8°/12°） */
#define SPEED_LOW_LIMIT   4.0f
#define SPEED_MID_LIMIT   8.0f
#define SPEED_HIGH_LIMIT  12.0f
/* 满舵偏航角速度（°/s），与原厂遥控器一致 */
#define YAW_LIMIT_DPS     200.0f
/* 遥控器微调一格 = 0.5°，±20 格 = ±10° */
#define TRIM_DEG_PER_STEP 0.5f
/* 手动模式中位油门：本机实测悬停点 68%，中位直接给 50% 会慢慢掉高 */
#define MANUAL_HOVER_THR  68.0f

/* ----------------------------- 失控保护 ----------------------------- */
#define LINK_TIMEOUT_MS      200    /* 判为丢链 */
#define FAILDROP_DELAY_MS    1000   /* 丢链 1s 后仍未恢复 -> 触发飞控自动降落 */
#define NEUTRAL_HOLD_MS      2500   /* 中立帧保持时长，之后交给飞控自身超时 */
#define NEUTRAL_PERIOD_MS    20     /* 50Hz */

/* 电机全部停转超过这个时间，认为一次自动起飞/悬停已经结束（已降落/上锁） */
#define MOTOR_IDLE_CLEAR_MS  3000

static SemaphoreHandle_t s_tx_lock;
static volatile uint32_t s_tx_bytes;       /* 串口诊断：累计发送字节数 */

/* 自动起飞/悬停状态：STM32 只有"一键起飞/降落"切换命令，
 * 这里用本地状态 + 电机遥测来保证每次按键只切换一次、且能自动校正 */
static volatile bool     s_auto_flight;
static volatile bool     s_motors_active;
static volatile uint32_t s_motor_run_ms;   /* 最近一次看到电机在转的时刻 */
static volatile bool     s_telem_ok;       /* 收到过有效遥测帧（用于停掉重复探针） */

/* 失控保护状态 */
static volatile uint32_t s_last_ctrl_ms;
static volatile uint8_t  s_last_mode;
static bool              s_fs_active;
static bool              s_land_sent;      /* 本次丢链是否已发过自动降落 */

/* 命令去重：遥控器对一次性命令会连发 5 帧（100ms），不能每帧都转发，
 * 否则 STM32 的 CMD_FLIGHT_LAND 会被反复切换（起飞/降落来回跳） */
static uint8_t  s_last_cmd;
static uint32_t s_last_cmd_ms;

static uint32_t uptime_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* --------------------------- UART 收发基础 --------------------------- */
static void uart_send(const uint8_t *buf, size_t len)
{
    if (s_tx_lock == NULL || buf == NULL || len == 0) {
        return;
    }
    if (xSemaphoreTake(s_tx_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        uart_write_bytes(FC_UART_NUM, buf, len);
        s_tx_bytes += (uint32_t)len;
        xSemaphoreGive(s_tx_lock);
    }
}

static void send_remoter(const atkp_remoter_data_t *d)
{
    uint8_t buf[40];
    size_t n = atkp_build_remoter_data(buf, sizeof(buf), d);
    if (n > 0) {
        uart_send(buf, n);
    }
}

static void send_cmd(uint8_t cmd, uint8_t param)
{
    uint8_t buf[16];
    size_t n = atkp_build_remoter_cmd(buf, sizeof(buf), cmd, param);
    if (n > 0) {
        uart_send(buf, n);
    }
}

/* --------------------------- 遥测透传 --------------------------- */
/* 把 STM32 的 10 字节 A5 5A 帧原样包进遥控器认识的 [0x81][pair][...] */
static void telem_forward(const uint8_t frame[TELEM_FRAME_LEN])
{
    uint8_t out[2 + TELEM_FRAME_LEN];

    out[0] = TYPE_TELEMETRY;
    out[1] = FC_PAIR_ID;
    memcpy(&out[2], frame, TELEM_FRAME_LEN);
    FC_WiFi_Send(out, (uint16_t)sizeof(out));
}

/* 从电机帧里更新"是否在飞"的辅助状态（数据域：m1..m4 + roll + pitch） */
static void note_motor_frame(const uint8_t frame[TELEM_FRAME_LEN])
{
    uint32_t now = uptime_ms();
    bool run = (frame[3] || frame[4] || frame[5] || frame[6]);

    s_motors_active = run;
    if (run) {
        s_motor_run_ms = now;
    }
}

/* 一帧校验通过后的处理 */
static void handle_telem_frame(const uint8_t frame[TELEM_FRAME_LEN])
{
    s_telem_ok = true;
    if (frame[2] == TELEM_TYPE_MOTOR) {
        note_motor_frame(frame);
    }
    telem_forward(frame);
}

/* ------------------------------ 对外接口 ------------------------------ */
/* 上电探针：STM32 的 USART2_TX 空闲时由芯片主动驱动为高电平。
 * 把 GPIO45 先接内部下拉再读：读到 1 说明 STM32 在跑（TX 驱动高）；
 * 读 0 再换内部上拉，若变成 1 说明这条线是悬空的 —— 飞控没运行或接线断了。
 * 注意：STM32 的 systemInit 里先 delay 1.5s 等 ESP32 启动，所以探针要放到 4s 后。
 * 探针结束后必须把 GPIO45 还给 UART1。 */
static void probe_stm32_tx_line(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << FC_UART_RX_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    vTaskDelay(pdMS_TO_TICKS(20));
    int level_pd = gpio_get_level(FC_UART_RX_GPIO);

    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.pull_up_en   = GPIO_PULLUP_ENABLE;
    gpio_config(&io);
    vTaskDelay(pdMS_TO_TICKS(20));
    int level_pu = gpio_get_level(FC_UART_RX_GPIO);

    if (level_pd == 1) {
        ESP_LOGI(TAG, "STM32 TX 线(GPIO45)探针: 下拉=%d 上拉=%d -> 飞控已运行", level_pd, level_pu);
    } else if (level_pu == 1) {
        ESP_LOGE(TAG, "STM32 TX 线(GPIO45)探针: 下拉=%d 上拉=%d -> 线路悬空，飞控没运行或接线断开",
                 level_pd, level_pu);
    } else {
        ESP_LOGE(TAG, "STM32 TX 线(GPIO45)探针: 下拉=%d 上拉=%d -> 被拉低，飞控复位/短路",
                 level_pd, level_pu);
    }

    /* 探针期间占用了引脚，恢复 UART 功能并清掉半截数据 */
    uart_set_pin(FC_UART_NUM, FC_UART_TX_GPIO, FC_UART_RX_GPIO,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_flush_input(FC_UART_NUM);
}

/* --------------------------- UART 接收任务 --------------------------- */
static void fc_rx_task(void *arg)
{
    (void)arg;

    uint8_t buf[256];
    uint8_t acc[TELEM_FRAME_LEN];
    int acc_len = 0;
    uint32_t rx_bytes = 0;
    uint32_t rx_frames = 0;
    bool first_dump = false;
    uint32_t next_probe_ms = 4000;
    int64_t stat_us = esp_timer_get_time();

    while (1) {
        /* 4s 开始探测，之后每 10s 重复一次，直到真正收到遥测为止：
         * STM32 的 systemInit 里 delay 1.5s 等 ESP32，太早探会误判悬空；
         * 重复探测是为了保证日志里一定能看到电平结论 */
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (!s_telem_ok && (int32_t)(now_ms - next_probe_ms) >= 0) {
            next_probe_ms = now_ms + 10000;
            probe_stm32_tx_line();
        }

        int n = uart_read_bytes(FC_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(20));
        if (n > 0) {
            rx_bytes += (uint32_t)n;

            if (!first_dump) {
                first_dump = true;
                ESP_LOGW(TAG, "首次收到 STM32 数据 %d 字节: %02X %02X %02X %02X %02X %02X",
                         n, buf[0], n > 1 ? buf[1] : 0, n > 2 ? buf[2] : 0,
                         n > 3 ? buf[3] : 0, n > 4 ? buf[4] : 0, n > 5 ? buf[5] : 0);
            }

            /* 按 A5 5A 帧边界切分：UART 一次可能收到半帧或好几帧 */
            for (int i = 0; i < n; i++) {
                uint8_t b = buf[i];

                if (acc_len == 0 && b != TELEM_SYNC0) {
                    continue;
                }
                if (acc_len == 1 && b != TELEM_SYNC1) {
                    acc_len = (b == TELEM_SYNC0) ? 1 : 0;
                    continue;
                }

                acc[acc_len++] = b;
                if (acc_len >= TELEM_FRAME_LEN) {
                    uint8_t sum = 0;
                    for (int k = 0; k < TELEM_FRAME_LEN - 1; k++) {
                        sum = (uint8_t)(sum + acc[k]);
                    }
                    if (sum == acc[TELEM_FRAME_LEN - 1]) {
                        rx_frames++;
                        handle_telem_frame(acc);
                    }
                    acc_len = 0;
                }
            }
        }

        int64_t now_us = esp_timer_get_time();
        if (now_us - stat_us >= 5000000) {
            stat_us = now_us;
            ESP_LOGI(TAG, "STM32 UART TX %lu 字节 / RX %lu 字节 / %lu 帧 per 5s, autoFly=%d",
                     (unsigned long)s_tx_bytes, (unsigned long)rx_bytes,
                     (unsigned long)rx_frames, s_auto_flight ? 1 : 0);
            s_tx_bytes = 0;
            rx_bytes = 0;
            rx_frames = 0;
        }
    }
}

/* --------------------------- 遥控量 -> ATKP --------------------------- */
static float speed_limit(uint8_t speed)
{
    switch (speed) {
    case 0:  return SPEED_LOW_LIMIT;
    case 1:  return SPEED_MID_LIMIT;
    default: return SPEED_HIGH_LIMIT;
    }
}

/* 遥控器油门（0..1000，定高中位 500）-> 飞控 thrust 百分数（0..100）。
 * 定高/悬停：线性对应，50% 就是"垂直速度 0"的中位。
 * 手动：中位必须是真实悬停油门，按两段折线映射。 */
static float throttle_to_thrust(const fc_control_t *c)
{
    if (c->mode == 2) {
        float x = (float)c->throttle / 500.0f;             /* 0..2 */
        if (x <= 1.0f) {
            return x * MANUAL_HOVER_THR;
        }
        return MANUAL_HOVER_THR + (x - 1.0f) * (100.0f - MANUAL_HOVER_THR);
    }
    return (float)c->throttle / 10.0f;
}

static void fc_send_neutral(void)
{
    atkp_remoter_data_t d;
    memset(&d, 0, sizeof(d));
    d.ctrl_mode   = (s_last_mode == 0) ? 0x03 : (s_last_mode == 1 ? 0x01 : 0x00);
    d.flight_mode = 0;
    d.rc_lock     = 1;
    send_remoter(&d);
}

void fc_bridge_init(void)
{
    const uart_config_t cfg = {
        .baud_rate  = FC_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(FC_UART_NUM, FC_UART_RX_BUF, FC_UART_TX_BUF, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(FC_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(FC_UART_NUM, FC_UART_TX_GPIO, FC_UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    s_tx_lock = xSemaphoreCreateMutex();
    configASSERT(s_tx_lock != NULL);

    uart_flush(FC_UART_NUM);

    xTaskCreate(fc_rx_task, "fc_rx", 4096, NULL, 6, NULL);

    ESP_LOGI(TAG, "UART%d: TX=GPIO%d, RX=GPIO%d, %d bps (ATKP 下行 / A5 5A 上行)",
             FC_UART_NUM, FC_UART_TX_GPIO, FC_UART_RX_GPIO, FC_UART_BAUD);
}

void fc_bridge_on_control(const fc_control_t *c)
{
    if (c == NULL) {
        return;
    }

    s_last_ctrl_ms = uptime_ms();
    s_last_mode    = c->mode;
    if (s_fs_active) {
        s_fs_active = false;
        s_land_sent = false;
        ESP_LOGW(TAG, "遥控链路恢复");
    }

    atkp_remoter_data_t d;
    float lim = speed_limit(c->speed);

    d.roll  = clampf((float)c->roll  * (lim / 500.0f), -lim, lim);
    d.pitch = clampf((float)c->pitch * (lim / 500.0f), -lim, lim);
    d.yaw   = clampf((float)c->yaw   * (YAW_LIMIT_DPS / 500.0f),
                     -YAW_LIMIT_DPS, YAW_LIMIT_DPS);
    d.thrust = clampf(throttle_to_thrust(c), 0.0f, 100.0f);

    d.trim_pitch = (float)c->trim_pitch * TRIM_DEG_PER_STEP;
    d.trim_roll  = (float)c->trim_roll  * TRIM_DEG_PER_STEP;

    /* 遥控器三个模式 -> 飞控 ctrlMode：
     *   悬停(0) = 0x03（定高 + 光流定点，光流不在线时飞控自动按定高跑）
     *   定高(1) = 0x01
     *   手动(2) = 0x00 */
    d.ctrl_mode   = (c->mode == 0) ? 0x03 : (c->mode == 1 ? 0x01 : 0x00);
    d.flight_mode = c->headless ? 1 : 0;
    d.rc_lock     = c->arm ? 0 : 1;

    send_remoter(&d);

    /* 上锁瞬间：如果还在自动起飞/悬停状态，补一条降落命令，
     * 否则飞控只会把油门钳到 0，飞机仍然保持高度不下来 */
    static uint8_t s_prev_arm = 0;
    if (s_prev_arm == 1 && c->arm == 0 && s_auto_flight) {
        send_cmd(RC_CMD_FLIGHT_LAND, 0);
        s_auto_flight = false;
        ESP_LOGW(TAG, "遥控器上锁且飞机在飞，自动触发降落");
    }
    s_prev_arm = c->arm;

    /* 激光开关只在变化时下发，避免 50Hz 刷命令 */
    static bool    s_laser_inited = false;
    static uint8_t s_laser_last = 1;
    if (!s_laser_inited) {
        s_laser_last = c->laser;
        s_laser_inited = true;
    } else if (c->laser != s_laser_last) {
        s_laser_last = c->laser;
        send_cmd(RC_CMD_POWER_VL53, c->laser ? 1 : 0);
        ESP_LOGI(TAG, "激光测距 %s", c->laser ? "开启" : "关闭");
    }

    if (c->cmd != FC_CMD_NONE) {
        fc_bridge_on_command(c->cmd);
    }
}

void fc_bridge_on_command(uint8_t cmd)
{
    uint32_t now = uptime_ms();

    /* 遥控器对一次性命令连发 5 帧，这里按 cmd 去重（500ms 窗口内只认一次） */
    if (cmd == s_last_cmd && (now - s_last_cmd_ms) < 500) {
        return;
    }
    s_last_cmd = cmd;
    s_last_cmd_ms = now;

    switch (cmd) {
    case FC_CMD_TAKEOFF:
        /* 飞控只有"一键起飞/降落"切换命令，按本地状态决定是否真的要切 */
        if (!s_auto_flight) {
            send_cmd(RC_CMD_FLIGHT_LAND, 0);
            s_auto_flight = true;
            ESP_LOGI(TAG, "一键起飞 -> CMD_FLIGHT_LAND");
        }
        break;

    case FC_CMD_LAND:
        if (s_auto_flight) {
            send_cmd(RC_CMD_FLIGHT_LAND, 0);
            s_auto_flight = false;
            ESP_LOGI(TAG, "一键降落 -> CMD_FLIGHT_LAND");
        }
        break;

    case FC_CMD_ESTOP:
        send_cmd(RC_CMD_EMER_STOP, 0);
        s_auto_flight = false;
        ESP_LOGW(TAG, "紧急停机 -> CMD_EMER_STOP");
        break;

    default:
        break;
    }
}

void fc_bridge_failsafe_tick(void)
{
    uint32_t now = uptime_ms();

    /* 电机已经全停一段时间：自动起飞/悬停流程已结束（降落/上锁/急停），
     * 把本地状态清掉，下次按键才是"起飞"而不是"降落" */
    if (s_auto_flight && !s_motors_active &&
        (now - s_motor_run_ms) > MOTOR_IDLE_CLEAR_MS) {
        s_auto_flight = false;
        ESP_LOGI(TAG, "电机已停转，自动起飞状态复位");
    }

    uint32_t last = s_last_ctrl_ms;
    if (last == 0) {
        return;                     /* 还没收到过遥控包，交给飞控自身超时 */
    }

    uint32_t age = now - last;
    if (age < LINK_TIMEOUT_MS) {
        return;
    }

    if (!s_fs_active) {
        s_fs_active = true;
        s_land_sent = false;
        ESP_LOGW(TAG, "遥控链路丢失(%ums)，进入失控保护", (unsigned)age);
    }

    /* 丢链 1s 仍未恢复且飞机处于自动起飞/悬停状态：直接让飞控自动降落，
     * 比等飞控自身超时更安全 */
    if (!s_land_sent && age >= FAILDROP_DELAY_MS && s_auto_flight) {
        s_land_sent = true;
        s_auto_flight = false;
        send_cmd(RC_CMD_FLIGHT_LAND, 0);
        ESP_LOGW(TAG, "失控保护：触发飞控自动降落");
    }

    if (age > NEUTRAL_HOLD_MS) {
        return;                     /* 之后停发，交给飞控自身超时逻辑 */
    }

    static uint32_t s_next_ms;
    if ((int32_t)(now - s_next_ms) < 0) {
        return;
    }
    s_next_ms = now + NEUTRAL_PERIOD_MS;

    fc_send_neutral();              /* 零油门 + 水平姿态，保持原模式 */
}
