#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "lvgl.h"

/* 摄像头画面页（遥控器端）
 * Video_Init() 必须在 LVGL 持锁时调用；
 * Video_Start()/Video_Stop() 由 UI 在持锁状态下调用。 */
void Video_Init(void);

lv_obj_t *Video_GetScreen(void);

void Video_Start(void);
void Video_Stop(void);
bool Video_IsActive(void);

/* ESP-NOW 回调中调用：数据域为 [0x82][frame_id][off..][total..][chunk...] */
void Video_OnPacket(const uint8_t *data, uint16_t len);

/* ESP-NOW 回调中调用：飞控摄像头状态 [0x83][state][code_lo][code_hi] */
void Video_OnStatus(uint8_t state, uint16_t code);
