#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* 配对编号：必须与遥控器端 00_start/main/fc_link.c 的 FC_PAIR_ID 一致。
 * 两端不匹配的控制帧会被丢弃，避免多台设备同场时互相串控。 */
#define FC_PAIR_ID   1

/* 遥控器控制帧：与 00_start/main/fc_link.h 的 fc_control_t 逐字节一致。
 * 00_start 的 fc_link_task 每 20ms 发一帧：[0x01][len=18][本结构 17B][pair][sum] */
typedef struct __attribute__((packed)) {
    uint16_t throttle;      /* 0..1000；定高/悬停模式 500 = 保持高度 */
    int16_t  yaw;           /* -500..500，右为正，映射为偏航角速度 */
    int16_t  pitch;         /* -500..500，前为正 */
    int16_t  roll;          /* -500..500，右为正 */
    int8_t   trim_pitch;    /* -20..20，每格 0.5° */
    int8_t   trim_roll;     /* -20..20，每格 0.5° */
    uint8_t  arm;           /* 1 解锁 / 0 上锁 */
    uint8_t  mode;          /* 0 悬停 / 1 定高 / 2 手动 */
    uint8_t  headless;      /* 1 无头模式 */
    uint8_t  speed;         /* 0 低速 / 1 中速 / 2 高速 */
    uint8_t  laser;         /* 1 激光测距开启 */
    uint8_t  cmd;           /* FC_CMD_* */
    uint8_t  seq;           /* 控制帧序号 */
} fc_control_t;

_Static_assert(sizeof(fc_control_t) == 17, "fc_control_t 必须为 17 字节");

/* 遥控器一次性命令（与 00_start/main/fc_link.h 的 fc_cmd_t 一致） */
#define FC_CMD_NONE     0
#define FC_CMD_TAKEOFF  1
#define FC_CMD_LAND     2
#define FC_CMD_ESTOP    3

/**
 * @brief 初始化与 STM32 的 UART1 链路（1Mbps，GPIO2/45），并创建接收任务
 */
void fc_bridge_init(void);

/**
 * @brief 收到遥控器控制帧：换算成 ATKP DOWN_REMOTER 发给 STM32
 */
void fc_bridge_on_control(const fc_control_t *c);

/**
 * @brief 遥控器一次性命令：映射到 STM32 的 CMD_FLIGHT_LAND / CMD_EMER_STOP
 */
void fc_bridge_on_command(uint8_t cmd);

/**
 * @brief 失控保护节拍（20ms 调一次）：遥控链路丢失时先发中立帧，再触发自动降落
 */
void fc_bridge_failsafe_tick(void);
