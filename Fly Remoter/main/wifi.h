#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* ===================== 链路参数 =====================
 * 遥控器与飞控 ESP32 点对点 ESP-NOW 直连，不连热点、不走 UDP。
 * 两端信道必须一致。
 */
#define ESPNOW_CHANNEL     6

/* 数据帧：[len_lo][len_hi][data...][checksum]
 * checksum = (len_lo + len_hi + data 所有字节) & 0xFF
 * ESP-NOW 单包上限 250 字节，故数据域最大 240 */
#define WIFI_FRAME_MAX_DATA    240
#define WIFI_FRAME_HEADER_LEN  2
#define WIFI_FRAME_TAIL_LEN    1

/* 应用层帧类型 */
#define WIFI_TYPE_CAM_START    0x02
#define WIFI_TYPE_CAM_STOP     0x03
#define WIFI_TYPE_CAM_FRAME    0x82
#define WIFI_TYPE_CAM_STATUS   0x83

/* ===================== 接口 ===================== */

/**
 * @brief 初始化 ESP-NOW（固定信道、注册接收回调），立即返回
 */
esp_err_t WIFI_Init(void);

/**
 * @brief 是否已收到过飞控的数据（即链路是否已建立）
 */
bool WIFI_IsConnected(void);

/**
 * @brief 信号强度（ESP-NOW 模式下无 AP 信息，固定返回 0）
 */
int WIFI_GetRssi(void);

/**
 * @brief 发送一包数据（内部自动加长度和校验和）
 * @param data 有效数据
 * @param len  有效数据长度（≤ WIFI_FRAME_MAX_DATA）
 * @retval >=0 实际发送的字节数；<0 失败
 */
int WIFI_SendPacket(const void *data, uint16_t len);

/**
 * @brief 接收一包数据（内部自动校验，校验失败直接丢弃）
 * @param buf        接收缓冲区
 * @param max_len    缓冲区大小
 * @param out_len    输出：有效数据长度（可为 NULL）
 * @param timeout_ms 等待超时（毫秒）
 * @retval >0 收到的有效数据长度；0 超时无数据；<0 错误
 */
int WIFI_RecvPacket(void *buf, uint16_t max_len, uint16_t *out_len, int timeout_ms);

/**
 * @brief 计算校验和（长度两字节 + 数据域）
 */
uint8_t WIFI_Checksum(const uint8_t *frame, uint16_t data_len);
