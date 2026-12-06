#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/**
 * @brief 启动与飞控的链路：连接飞控热点、周期发心跳、检测在线状态
 * @note  链路建立成功时蓝灯(LED1)常亮，断开时熄灭
 */
esp_err_t FC_Link_Init(void);

/**
 * @brief 飞控链路是否在线（500ms 内收到过有效数据）
 */
bool FC_Link_IsUp(void);

/**
 * @brief 取最近一帧陀螺仪原始值（ICM20602：±2000°/s，16.4 LSB/(°/s)）
 * @note  链路断开或 500ms 内未收到遥测时，输出全部为 0
 */
void FC_Link_GetGyro(int16_t *x, int16_t *y, int16_t *z);

/**
 * @brief 当前陀螺仪遥测帧率（帧/s），0 表示没有收到遥测
 */
uint32_t FC_Link_GetGyroRate(void);

/**
 * @brief 取最近一帧气压计数据（SPL06 补偿后）
 * @param pa       气压，单位 Pa
 * @param temp_d01 温度，单位 0.1℃
 * @note  链路断开或 500ms 内未收到气压计遥测时，输出全部为 0
 */
void FC_Link_GetBaro(int32_t *pa, int16_t *temp_d01);

/**
 * @brief 遥控器 -> 飞控 控制帧（TYPE_CONTROL = 0x01）载荷
 * @note  帧格式: [0x01][len=17][payload][sum]
 */
typedef struct __attribute__((packed)) {
    uint16_t throttle;      /* 0..1000 */
    int16_t  yaw;           /* -500..500，右为正 */
    int16_t  pitch;         /* -500..500，前为正 */
    int16_t  roll;          /* -500..500，右为正 */
    int8_t   trim_pitch;    /* -20..20，前为正 */
    int8_t   trim_roll;     /* -20..20，右为正 */
    uint8_t  arm;           /* 0 上锁 / 1 解锁 */
    uint8_t  mode;          /* 0 悬停 / 1 定高 / 2 手动 */
    uint8_t  headless;      /* 1 无头模式 */
    uint8_t  speed;         /* 0 低速 / 1 中速 / 2 高速 */
    uint8_t  laser;         /* 1 激光测距开启 */
    uint8_t  cmd;           /* FC_CMD_* */
    uint8_t  seq;           /* 控制帧序号 */
} fc_control_t;

typedef enum {
    FC_CMD_NONE    = 0,
    FC_CMD_TAKEOFF = 1,     /* 一键起飞（目标高度 200mm，由飞控执行） */
    FC_CMD_LAND    = 2,     /* 一键缓慢降落 */
    FC_CMD_ESTOP   = 3,     /* 紧急停机：四电机停转 */
} fc_cmd_t;

/**
 * @brief 更新控制状态（UI 每 20ms 调用一次，内部加临界区保护）
 */
void FC_Link_SetControl(const fc_control_t *ctrl);

/**
 * @brief 下发一次性命令（自动重发 5 帧，避免丢包）
 */
void FC_Link_SendCommand(uint8_t cmd);

/**
 * @brief 取最近一帧飞行器电池遥测（STM 遥测 type 0x06）
 * @param mv    电池电压，单位 mV
 * @param pct   电量百分比 0..100
 * @param valid 飞控是否上报了有效电池数据
 * @note  3 秒内未收到电池遥测时 valid 输出 false
 */
void FC_Link_GetBattery(uint16_t *mv, uint8_t *pct, bool *valid);

/**
 * @brief 取最近一帧激光测距数据（VL53L1X）
 * @param mm     距离，单位 mm
 * @param status VL53L1X RangeStatus（0 表示测量有效）
 * @param valid  飞控是否已识别并初始化激光模块
 * @note  链路断开或 500ms 内未收到激光遥测时，输出 0/0/false
 */
void FC_Link_GetLaser(uint16_t *mm, uint8_t *status, bool *valid);

/**
 * @brief 取最近一帧激光测距，断流时保持最后一次有效值（不清零）
 * @param mm    距离，单位 mm；从未收到过为 0
 * @param fresh 500ms 内是否收到过新的激光帧
 * @note  用于手机蓝牙上报，避免链路短暂断流时把 0 当成高度画到曲线上
 */
void FC_Link_GetLaserHold(uint16_t *mm, bool *fresh);

/**
 * @brief 取最近一帧气压计数据，断流时保持最后一次有效值（不清零）
 * @param pa    气压，单位 Pa；从未收到过为 0
 * @param fresh 500ms 内是否收到过新的气压计帧
 */
void FC_Link_GetBaroHold(int32_t *pa, bool *fresh);

/**
 * @brief 取最近一帧光流数据（PMW3901）
 * @param dx    ΔX，单位像素（s16）
 * @param dy    ΔY，单位像素（s16）
 * @param squal 表面质量
 * @param flags bit0=本次有运动，bit1=光流模块已初始化
 * @note  链路断开或 500ms 内未收到光流遥测时，输出 0/0/0/0
 */
void FC_Link_GetFlow(int16_t *dx, int16_t *dy, uint8_t *squal, uint8_t *flags);

/**
 * @brief 取最近一帧四路电机油门（STM 遥测 type 0x07）
 * @param m     m[0..3] 对应 M1~M4，单位 %（0~100）
 * @param valid 500ms 内是否收到过该帧
 */
void FC_Link_GetMotors(uint8_t m[4], bool *valid);

/**
 * @brief 最近一帧姿态角（随电机帧一起下发，单位 °，int8）
 * @param roll  横滚角
 * @param pitch 俯仰角
 * @param valid 500ms 内是否收到过该帧
 */
void FC_Link_GetAttitude(int8_t *roll, int8_t *pitch, bool *valid);

/**
 * @brief 请求飞控开始/停止摄像头推流（CAM_START / CAM_STOP）
 * @retval >0 已发送字节数；<0 失败
 */
int FC_Link_CameraStart(void);
int FC_Link_CameraStop(void);
