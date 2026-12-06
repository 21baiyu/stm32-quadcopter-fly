#include "fc_link.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "wifi.h"
#include "led.h"
#include "ui.h"
#include "video.h"

static const char *TAG = "fc_link";

/* 链路判定超时：500ms 内收到过飞控数据即视为在线 */
#define FC_LINK_TIMEOUT_MS   500
/* 心跳发送周期 */
#define HEARTBEAT_PERIOD_MS  20

/* 应用层帧类型（放在数据域第 1 字节） */
#define FC_TYPE_HEARTBEAT    0x00    /* 遥控器 -> 飞控 */
#define FC_TYPE_ACK          0x80    /* 飞控 -> 遥控器 */
#define FC_TYPE_CONTROL      0x01    /* 遥控器 -> 飞控：控制帧 */
#define FC_TYPE_TELEMETRY    0x81    /* 飞控 -> 遥控器：遥测帧 */

/* 配对编号：必须与飞机端 01_fc_bridge/main/fc_bridge.c 的 FC_PAIR_ID 一致。
 * 控制帧末尾带这个字节，飞机校验不通过就丢弃，避免多台设备同场时互相串控。
 * 每套设备烧不同的值（1~255）即可实现一对一。 */
#define FC_PAIR_ID           1

/* STM32 传感器遥测帧（遥测帧数据域内）：
 *   [0xA5][0x5A][type][6 字节数据][sum]
 *   type: 0x01 陀螺仪 / 0x03 气压计 / 0x04 激光测距 / 0x05 光流
 *   sum = 前 9 字节累加 & 0xFF */
#define STM_TELEM_SYNC0      0xA5
#define STM_TELEM_SYNC1      0x5A
#define STM_TELEM_TYPE_GYRO  0x01
#define STM_TELEM_TYPE_BARO  0x03
#define STM_TELEM_TYPE_LASER 0x04
#define STM_TELEM_TYPE_FLOW  0x05
#define STM_TELEM_TYPE_BAT   0x06
#define STM_TELEM_TYPE_MOTOR 0x07
#define STM_TELEM_PAYLOAD    6

/* 控制帧重发次数（20ms/帧 -> 100ms 内发 5 次） */
#define CTRL_CMD_RETRY       5

static volatile bool s_link_up = false;
static int64_t       s_last_rx_us = 0;

/* 最近一帧陀螺仪原始值与接收时刻（链路断开时由 GetGyro 输出 0） */
static volatile int16_t s_gyro_x = 0;
static volatile int16_t s_gyro_y = 0;
static volatile int16_t s_gyro_z = 0;
static volatile int64_t s_gyro_us = 0;
static volatile uint32_t s_gyro_frames = 0;      /* 累计有效陀螺仪帧数 */
static volatile uint32_t s_gyro_rate = 0;        /* 最近统计的帧率（帧/s） */

/* 最近一帧气压计数据（SPL06：气压 Pa + 温度 0.1℃）与接收时刻 */
static volatile int32_t s_baro_pa = 0;
static volatile int16_t s_baro_temp = 0;
static volatile int64_t s_baro_us = 0;

/* 最近一帧激光测距数据（VL53L1X：距离 mm + 测距状态 + 模块有效标志） */
static volatile uint16_t s_laser_mm = 0;
static volatile uint8_t  s_laser_status = 0;
static volatile uint8_t  s_laser_valid = 0;
static volatile int64_t  s_laser_us = 0;

/* 最近一帧光流数据（PMW3901：ΔX/ΔY 像素 + 表面质量 + 标志） */
static volatile int16_t s_flow_dx = 0;
static volatile int16_t s_flow_dy = 0;
static volatile uint8_t s_flow_squal = 0;
static volatile uint8_t s_flow_flags = 0;
static volatile int64_t s_flow_us = 0;

/* 最近一帧电机油门（M1~M4，百分比 0~100） */
static volatile uint8_t s_motor[4] = {0, 0, 0, 0};
static volatile int64_t s_motor_us = 0;

/* 最近一帧姿态角（随电机帧下发，单位 °） */
static volatile int8_t s_att_roll = 0;
static volatile int8_t s_att_pitch = 0;

/* 遥测字节流解析状态机（ESP-NOW 包可能把一帧拆开/合并） */
static uint8_t s_parse_state = 0;
static uint8_t s_parse_type = 0;
static uint8_t s_parse_len = 0;
static uint8_t s_parse_sum = 0;
static uint8_t s_parse_buf[STM_TELEM_PAYLOAD];

/* 最近一帧飞行器电池遥测（mV / 百分比 / 有效标志） */
static volatile uint16_t s_bat_mv = 0;
static volatile uint8_t  s_bat_pct = 0;
static volatile uint8_t  s_bat_valid = 0;
static volatile int64_t  s_bat_us = 0;

/* 控制状态（UI 写入，链路任务发送） */
static portMUX_TYPE s_ctrl_mux = portMUX_INITIALIZER_UNLOCKED;
static fc_control_t s_ctrl;
static volatile uint8_t s_ctrl_seq = 0;
static volatile uint8_t s_cmd_pending = FC_CMD_NONE;

bool FC_Link_IsUp(void)
{
    return s_link_up;
}

void FC_Link_GetGyro(int16_t *x, int16_t *y, int16_t *z)
{
    int16_t vx = 0, vy = 0, vz = 0;
    int64_t now = esp_timer_get_time();

    if (s_gyro_us != 0 && (now - s_gyro_us) < FC_LINK_TIMEOUT_MS * 1000LL) {
        vx = s_gyro_x;
        vy = s_gyro_y;
        vz = s_gyro_z;
    }
    if (x) *x = vx;
    if (y) *y = vy;
    if (z) *z = vz;
}

uint32_t FC_Link_GetGyroRate(void)
{
    return s_gyro_rate;
}

void FC_Link_GetBaro(int32_t *pa, int16_t *temp_d01)
{
    int32_t p = 0;
    int16_t t = 0;
    int64_t now = esp_timer_get_time();

    if (s_baro_us != 0 && (now - s_baro_us) < FC_LINK_TIMEOUT_MS * 1000LL) {
        p = s_baro_pa;
        t = s_baro_temp;
    }
    if (pa) *pa = p;
    if (temp_d01) *temp_d01 = t;
}

void FC_Link_GetLaser(uint16_t *mm, uint8_t *status, bool *valid)
{
    uint16_t m = 0;
    uint8_t st = 0;
    bool ok = false;
    int64_t now = esp_timer_get_time();

    if (s_laser_us != 0 && (now - s_laser_us) < FC_LINK_TIMEOUT_MS * 1000LL) {
        m = s_laser_mm;
        st = s_laser_status;
        ok = (s_laser_valid != 0);
    }
    if (mm) *mm = m;
    if (status) *status = st;
    if (valid) *valid = ok;
}

void FC_Link_GetFlow(int16_t *dx, int16_t *dy, uint8_t *squal, uint8_t *flags){
    int16_t x = 0;
    int16_t y = 0;
    uint8_t q = 0;
    uint8_t f = 0;
    int64_t now = esp_timer_get_time();

    if (s_flow_us != 0 && (now - s_flow_us) < FC_LINK_TIMEOUT_MS * 1000LL) {
        x = s_flow_dx;
        y = s_flow_dy;
        q = s_flow_squal;
        f = s_flow_flags;
    }
    if (dx) *dx = x;
    if (dy) *dy = y;
    if (squal) *squal = q;
    if (flags) *flags = f;
}

void FC_Link_GetLaserHold(uint16_t *mm, bool *fresh)
{
    int64_t now = esp_timer_get_time();
    if (mm) {
        *mm = s_laser_mm;
    }
    if (fresh) {
        *fresh = (s_laser_us != 0) && ((now - s_laser_us) < FC_LINK_TIMEOUT_MS * 1000LL);
    }
}

void FC_Link_GetBaroHold(int32_t *pa, bool *fresh)
{
    int64_t now = esp_timer_get_time();
    if (pa) {
        *pa = s_baro_pa;
    }
    if (fresh) {
        *fresh = (s_baro_us != 0) && ((now - s_baro_us) < FC_LINK_TIMEOUT_MS * 1000LL);
    }
}

void FC_Link_GetMotors(uint8_t m[4], bool *valid)
{
    int64_t now = esp_timer_get_time();
    bool ok = (s_motor_us != 0) && ((now - s_motor_us) < FC_LINK_TIMEOUT_MS * 1000LL);

    if (m) {
        m[0] = s_motor[0];
        m[1] = s_motor[1];
        m[2] = s_motor[2];
        m[3] = s_motor[3];
    }
    if (valid) {
        *valid = ok;
    }
}

void FC_Link_GetAttitude(int8_t *roll, int8_t *pitch, bool *valid)
{
    int64_t now = esp_timer_get_time();

    if (roll) {
        *roll = s_att_roll;
    }
    if (pitch) {
        *pitch = s_att_pitch;
    }
    if (valid) {
        *valid = (s_motor_us != 0) && ((now - s_motor_us) < FC_LINK_TIMEOUT_MS * 1000LL);
    }
}

void FC_Link_SetControl(const fc_control_t *ctrl)
{
    if (ctrl == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_ctrl_mux);
    s_ctrl = *ctrl;
    portEXIT_CRITICAL(&s_ctrl_mux);
}

void FC_Link_SendCommand(uint8_t cmd)
{
    if (cmd == FC_CMD_NONE) {
        return;
    }
    /*** 起飞命令必须和 arm=1 同一帧发出 ***/
    /* 命令是"待发标志"，真正组帧在 fc_link_task 里，用的是 s_ctrl 快照。
     * 而 s_ctrl 由 UI 的 20ms 定时器（control_tx）刷新，两个任务周期都是 20ms
     * 且不同步：按键后如果 fc_link_task 先跑，就会发出 cmd=起飞 但 arm=0 的帧。
     * 飞控执行完起飞命令后，下一帧读回 arm=0，立刻打回 LOCKED 停机 —— 表现为
     * "按了一键起飞没反应"。这里在置命令的同时把 arm 位一起改掉。 */
    if (cmd == FC_CMD_TAKEOFF) {
        portENTER_CRITICAL(&s_ctrl_mux);
        s_ctrl.arm = 1;
        portEXIT_CRITICAL(&s_ctrl_mux);
    }
    s_cmd_pending = cmd;
}

void FC_Link_GetBattery(uint16_t *mv, uint8_t *pct, bool *valid)
{
    uint16_t m = 0;
    uint8_t p = 0;
    bool ok = false;
    int64_t now = esp_timer_get_time();

    if (s_bat_us != 0 && (now - s_bat_us) < 3000 * 1000LL) {
        m = s_bat_mv;
        p = s_bat_pct;
        ok = (s_bat_valid != 0);
    }
    if (mv) *mv = m;
    if (pct) *pct = p;
    if (valid) *valid = ok;
}

static void telemetry_reset(void)
{
    s_parse_state = 0;
    s_parse_len = 0;
}

/* 一帧校验通过后，按类型分发到对应传感器 */
static void telemetry_dispatch(void)
{
    int64_t now = esp_timer_get_time();

    switch (s_parse_type) {
    case STM_TELEM_TYPE_GYRO:
        s_gyro_x = (int16_t)(s_parse_buf[0] | (s_parse_buf[1] << 8));
        s_gyro_y = (int16_t)(s_parse_buf[2] | (s_parse_buf[3] << 8));
        s_gyro_z = (int16_t)(s_parse_buf[4] | (s_parse_buf[5] << 8));
        s_gyro_us = now;
        s_gyro_frames++;
        break;
    case STM_TELEM_TYPE_BARO:
        s_baro_pa = (int32_t)((uint32_t)s_parse_buf[0] |
                              ((uint32_t)s_parse_buf[1] << 8) |
                              ((uint32_t)s_parse_buf[2] << 16) |
                              ((uint32_t)s_parse_buf[3] << 24));
        s_baro_temp = (int16_t)(s_parse_buf[4] | (s_parse_buf[5] << 8));
        s_baro_us = now;
        break;
    case STM_TELEM_TYPE_LASER:
        s_laser_mm = (uint16_t)(s_parse_buf[0] | (s_parse_buf[1] << 8));
        s_laser_status = s_parse_buf[2];
        s_laser_valid = s_parse_buf[3];
        s_laser_us = now;
        break;
    case STM_TELEM_TYPE_FLOW:
        s_flow_dx = (int16_t)(s_parse_buf[0] | (s_parse_buf[1] << 8));
        s_flow_dy = (int16_t)(s_parse_buf[2] | (s_parse_buf[3] << 8));
        s_flow_squal = s_parse_buf[4];
        s_flow_flags = s_parse_buf[5];
        s_flow_us = now;
        break;
    case STM_TELEM_TYPE_MOTOR:
        s_motor[0] = s_parse_buf[0];
        s_motor[1] = s_parse_buf[1];
        s_motor[2] = s_parse_buf[2];
        s_motor[3] = s_parse_buf[3];
        s_att_roll = (int8_t)s_parse_buf[4];
        s_att_pitch = (int8_t)s_parse_buf[5];
        s_motor_us = now;
        break;
    case STM_TELEM_TYPE_BAT:
        s_bat_mv = (uint16_t)(s_parse_buf[0] | (s_parse_buf[1] << 8));
        s_bat_pct = s_parse_buf[2];
        s_bat_valid = s_parse_buf[3];
        s_bat_us = now;
        break;
    default:
        break;
    }
}

/* 逐字节解析 STM32 遥测：A5 5A type + 6 字节数据 + 校验 */
static void telemetry_parse(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        uint8_t b = data[i];

        switch (s_parse_state) {
        case 0:                                     /* 等同步头 0xA5 */
            if (b == STM_TELEM_SYNC0) {
                s_parse_state = 1;
            }
            break;
        case 1:                                     /* 等 0x5A */
            if (b == STM_TELEM_SYNC1) {
                s_parse_state = 2;
                s_parse_sum = STM_TELEM_SYNC0 + STM_TELEM_SYNC1;
            } else if (b != STM_TELEM_SYNC0) {
                s_parse_state = 0;
            }
            break;
        case 2:                                     /* 等类型 */
            if (b == STM_TELEM_TYPE_GYRO ||
                b == STM_TELEM_TYPE_BARO ||
                b == STM_TELEM_TYPE_LASER ||
                b == STM_TELEM_TYPE_FLOW ||
                b == STM_TELEM_TYPE_BAT ||
                b == STM_TELEM_TYPE_MOTOR) {
                s_parse_type = b;
                s_parse_state = 3;
                s_parse_len = 0;
                s_parse_sum += b;
            } else if (b == STM_TELEM_SYNC0) {
                s_parse_state = 1;
            } else {
                s_parse_state = 0;
            }
            break;
        default:                                    /* 收 6 字节数据 + 校验 */
            if (s_parse_len < STM_TELEM_PAYLOAD) {
                s_parse_buf[s_parse_len++] = b;
                s_parse_sum += b;
            } else {
                if (b == (uint8_t)s_parse_sum) {
                    telemetry_dispatch();
                }
                s_parse_state = 0;
            }
            break;
        }
    }
}

static void fc_link_task(void *arg)
{
    (void)arg;

    uint8_t seq = 0;
    uint8_t tx[16];
    uint8_t rx[WIFI_FRAME_MAX_DATA];
    uint8_t last_cmd = FC_CMD_NONE;
    uint8_t cmd_retry = 0;

    while (1) {
        /* 关机/待机状态下暂停心跳发送，并熄灭链路指示灯 */
        if (!UI_IsPoweredOn()) {
            s_link_up = false;
            s_last_rx_us = 0;
            s_gyro_us = 0;
            s_baro_us = 0;
            s_laser_us = 0;
            s_flow_us = 0;
            s_bat_us = 0;
            s_gyro_rate = 0;
            telemetry_reset();
            LED1_OFF();
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* 1. 发心跳帧（数据域：type + seq） */
        tx[0] = FC_TYPE_HEARTBEAT;
        tx[1] = seq++;
        WIFI_SendPacket(tx, 2);

        /* 1.1 发控制帧（数据域：type + len + 载荷 + 校验） */
        fc_control_t ctrl;
        portENTER_CRITICAL(&s_ctrl_mux);
        ctrl = s_ctrl;
        portEXIT_CRITICAL(&s_ctrl_mux);

        if (s_cmd_pending != FC_CMD_NONE) {
            last_cmd = s_cmd_pending;
            cmd_retry = CTRL_CMD_RETRY;
            s_cmd_pending = FC_CMD_NONE;
        }
        ctrl.cmd = (cmd_retry > 0) ? last_cmd : FC_CMD_NONE;
        if (cmd_retry > 0) {
            cmd_retry--;
        }
        ctrl.seq = s_ctrl_seq++;

        uint8_t cf[4 + sizeof(fc_control_t)];
        uint8_t sum = 0;
        cf[0] = FC_TYPE_CONTROL;
        cf[1] = (uint8_t)(sizeof(fc_control_t) + 1);   /* 载荷 + 配对编号 */
        memcpy(&cf[2], &ctrl, sizeof(ctrl));
        cf[2 + sizeof(ctrl)] = FC_PAIR_ID;             /* 末尾追加配对编号 */
        for (int i = 0; i < 3 + (int)sizeof(ctrl); i++) {
            sum += cf[i];
        }
        cf[3 + sizeof(ctrl)] = sum;
        WIFI_SendPacket(cf, sizeof(cf));

        /* 2. 收飞控数据：必须一次抽空队列，否则 50Hz ACK 会把 20Hz 遥测帧挤掉 */
        static bool s_first_telem_logged = false;
        for (int i = 0; i < 16; i++) {
            uint16_t len = 0;
            int ret = WIFI_RecvPacket(rx, sizeof(rx), &len, i == 0 ? 5 : 0);
            if (ret <= 0) {
                break;
            }
            s_last_rx_us = esp_timer_get_time();
            if (len >= 2 && rx[0] == FC_TYPE_ACK) {
                ESP_LOGD(TAG, "收到飞控 ACK, seq=%u", rx[1]);
            } else if (len >= 2 && rx[0] == FC_TYPE_TELEMETRY) {
                /* 遥测帧格式：[0x81][pair][STM32 原始字节流...]
                 * 编号不匹配说明是别人的飞机，整包丢弃，避免界面显示别人的数据 */
                if (rx[1] != FC_PAIR_ID) {
                    continue;
                }
                if (!s_first_telem_logged) {
                    s_first_telem_logged = true;
                    ESP_LOGW(TAG, "收到遥测帧 %d 字节: %02X %02X %02X %02X %02X",
                             len, rx[0], len > 1 ? rx[1] : 0,
                             len > 2 ? rx[2] : 0, len > 3 ? rx[3] : 0,
                             len > 4 ? rx[4] : 0);
                }
                telemetry_parse(&rx[2], (uint16_t)(len - 2));
            }
        }

        /* 每秒统计一次陀螺仪帧率，便于排查链路 */
        static int64_t s_stat_us = 0;
        static uint32_t s_stat_frames = 0;
        int64_t now_us = esp_timer_get_time();
        if (s_stat_us == 0) {
            s_stat_us = now_us;
        } else if (now_us - s_stat_us >= 1000000) {
            uint32_t total = s_gyro_frames;
            s_gyro_rate = (uint32_t)((uint64_t)(total - s_stat_frames) * 1000000ULL /
                                     (uint64_t)(now_us - s_stat_us));
            s_stat_frames = total;
            s_stat_us = now_us;
            ESP_LOGI(TAG, "陀螺仪遥测 %lu 帧/s, GYRO %d %d %d, BARO %ldPa %s%d.%dC, LASER %umm s%u, FLOW %d %d q%u",
                     (unsigned long)s_gyro_rate,
                     s_gyro_x, s_gyro_y, s_gyro_z,
                     (long)s_baro_pa, s_baro_temp < 0 ? "-" : "",
                     (s_baro_temp < 0 ? -s_baro_temp : s_baro_temp) / 10,
                     (s_baro_temp < 0 ? -s_baro_temp : s_baro_temp) % 10,
                     (unsigned)s_laser_mm, (unsigned)s_laser_status,
                     (int)s_flow_dx, (int)s_flow_dy, (unsigned)s_flow_squal);
        }

        /* 摄像头页打开期间每 500ms 补发一次 CAM_START：
         * 飞控 5s 收不到摄像头请求才自动停流，避免图传/任务抖动导致画面停住。 */
        static int64_t s_cam_keep_us = 0;
        if (Video_IsActive()) {
            int64_t now_keep = esp_timer_get_time();
            if (s_cam_keep_us == 0 || now_keep - s_cam_keep_us >= 500000LL) {
                s_cam_keep_us = now_keep;
                FC_Link_CameraStart();
            }
        } else {
            s_cam_keep_us = 0;
        }

        /* 3. 更新链路状态与蓝灯 */
        bool up = (s_last_rx_us != 0) &&
                  ((esp_timer_get_time() - s_last_rx_us) < FC_LINK_TIMEOUT_MS * 1000LL);
        if (up != s_link_up) {
            s_link_up = up;
            if (up) {
                LED1_ON();                      /* 蓝灯常亮：已连上飞控 */
                ESP_LOGI(TAG, "飞控链路已连接");
                if (Video_IsActive()) {
                    FC_Link_CameraStart();      /* 链路恢复后重新请求推流 */
                }
            } else {
                LED1_OFF();                     /* 蓝灯熄灭：链路断开 */
                ESP_LOGW(TAG, "飞控链路断开");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(HEARTBEAT_PERIOD_MS));
    }
}

esp_err_t FC_Link_Init(void)
{
    LED1_OFF();                                  /* 初始熄灭 */

    esp_err_t ret = WIFI_Init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi 初始化失败(0x%x)，蓝灯保持熄灭", ret);
        return ret;
    }

    BaseType_t ok = xTaskCreate(fc_link_task, "fc_link", 4096, NULL, 5, NULL);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

int FC_Link_CameraStart(void)
{
    uint8_t type = WIFI_TYPE_CAM_START;
    return WIFI_SendPacket(&type, 1);
}

int FC_Link_CameraStop(void)
{
    uint8_t type = WIFI_TYPE_CAM_STOP;
    return WIFI_SendPacket(&type, 1);
}
