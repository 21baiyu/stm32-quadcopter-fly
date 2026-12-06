#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* ------------------------- ESP-NOW 参数 ------------------------- */
/* 点对点直连，不使用热点/UDP。两端信道必须一致 */
#define ESPNOW_CHANNEL   6

/* ------------------------- 数据帧参数 ------------------------- */
/* [len_lo][len_hi][data...][checksum]
 * checksum = (len_lo + len_hi + data 所有字节) & 0xFF
 * ESP-NOW 单包上限 250 字节，故数据域最大 240 */
#define FRAME_MAX_DATA   240
#define FRAME_HEADER_LEN 2
#define FRAME_TAIL_LEN   1

/* 应用层帧类型 */
#define TYPE_HEARTBEAT   0x00
#define TYPE_CONTROL     0x01
#define TYPE_CAM_START   0x02
#define TYPE_CAM_STOP    0x03
#define TYPE_ACK         0x80
#define TYPE_TELEMETRY   0x81
#define TYPE_CAM_FRAME   0x82
#define TYPE_CAM_STATUS  0x83

/**
 * @brief 初始化 ESP-NOW（固定信道、注册接收回调）
 */
esp_err_t FC_WiFi_Init(void);

/**
 * @brief 是否已经收到过遥控器的数据
 */
bool FC_WiFi_HasPeer(void);

/**
 * @brief 组帧并发送到最近一次通信的遥控器
 * @param data 数据域
 * @param len  数据域长度（≤ FRAME_MAX_DATA）
 * @retval >=0 发送结果；<0 失败
 */
int FC_WiFi_Send(const void *data, uint16_t len);

/**
 * @brief 发送一包并等待 ESP-NOW 发送完成回调（用于图传背压）
 * @note  不等待会瞬间塞满 TX 队列，导致 NO_MEM 丢包和遥测被饿死
 * @retval >=0 成功；<0 失败或超时
 */
int FC_WiFi_SendWait(const void *data, uint16_t len, uint32_t timeout_ms);

/**
 * @brief 取出一帧已校验的数据（阻塞等待）
 * @param buf        输出数据域
 * @param max_len    缓冲区大小
 * @param out_len    输出数据域长度（可为 NULL）
 * @param timeout_ms 等待超时
 * @retval >0 数据域长度；0 超时；<0 错误
 */
int FC_WiFi_Recv(void *buf, uint16_t max_len, uint16_t *out_len, int timeout_ms);

/**
 * @brief 计算校验和
 */
uint8_t FC_WiFi_Checksum(const uint8_t *frame, uint16_t data_len);
