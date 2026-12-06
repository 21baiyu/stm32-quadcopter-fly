// ATKP 下行协议（ESP32-S3 -> STM32F411 飞控 xydFlyerV1.3）
// 帧结构：帧头2 + msgID1 + dataLen1 + data[dataLen] + cksum1
// cksum = 帧头起至 data 末尾所有字节的累加和（uint8 溢出）
// 下行帧头 0xAA 0xAF
// 上行遥测已改为 STM32 直接发 A5 5A 帧（见 fc_bridge.c），本文件不再解析上行
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define ATKP_DOWN_H1   0xAAu
#define ATKP_DOWN_H2   0xAFu
#define ATKP_MAX_DATA  30

// 下行 msgID（与 STM32 atkp.h 的 DOWN_xxx 一致）
#define ATKP_DOWN_COMMAND  0x01
#define ATKP_DOWN_ACK      0x02
#define ATKP_DOWN_RCDATA   0x03
#define ATKP_DOWN_REMOTER  0x50

// DOWN_REMOTER 载荷首字节（remoterType_e）
#define ATKP_REMOTER_CMD   0
#define ATKP_REMOTER_DATA  1

// 遥控命令码（remoter_ctrl.h）
#define RC_CMD_GET_MSG      0x01
#define RC_CMD_GET_CANFLY   0x02
#define RC_CMD_FLIGHT_LAND  0x03
#define RC_CMD_EMER_STOP    0x04
#define RC_CMD_FLIP         0x05
#define RC_CMD_POWER_MODULE 0x06
#define RC_CMD_LEDRING      0x07
#define RC_CMD_POWER_VL53   0x08

// 与飞控 remoterData_t 逐字节一致（__packed，27 字节）
// 单位：roll/pitch/yaw/trim 为度，thrust 为百分数 0~100
typedef struct __attribute__((packed)) {
    float roll;
    float pitch;
    float yaw;
    float thrust;
    float trim_pitch;
    float trim_roll;
    uint8_t ctrl_mode;    // bit0=定高 bit1=光流定点
    uint8_t flight_mode;  // 1=无头模式
    uint8_t rc_lock;      // 1=遥控器未解锁
} atkp_remoter_data_t;

// 与飞控 remoterData_t 严格同构，编译期强制校验
_Static_assert(sizeof(atkp_remoter_data_t) == 27, "atkp_remoter_data_t 必须为 27 字节");

// 组下行帧，返回帧总长度；缓冲不足返回 0
size_t atkp_build_remoter_data(uint8_t *out, size_t out_size, const atkp_remoter_data_t *d);
size_t atkp_build_remoter_cmd(uint8_t *out, size_t out_size, uint8_t cmd, uint8_t param);
