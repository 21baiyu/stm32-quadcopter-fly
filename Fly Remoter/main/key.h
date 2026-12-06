#ifndef __KEY_H
#define __KEY_H

#include <stdbool.h>
#include "driver/gpio.h"

/*
 * 按键映射（全部为上拉输入、按下为低电平）
 *   IO0  : 短按切速度 / 解锁时长按2秒开关激光
 *   IO8  : 短按切飞行模式(上锁) / 长按2秒切换有头无头
 *   IO17 : 短按紧急停机；菜单中作为“上”
 *   IO18 : 菜单中作为“下”
 *   IO15 : 短按一键起飞/降落；菜单中作为“确定”
 *   IO16 : 短按微调页 / 长按2秒菜单；菜单中作为“返回”
 *   IO45 : 短按传感器数据页
 *   IO9  : 短按进入/退出摄像头画面
 *   IO42 : 电源键（长按1秒关机 / 长按2秒开机）
 *   IO42 + IO15 同时长按2秒：恢复出厂设置
 */

#define KEY_SPEED_GPIO   GPIO_NUM_0
#define KEY_MODE_GPIO    GPIO_NUM_8
#define KEY_STOP_GPIO    GPIO_NUM_17
#define KEY_DOWN_GPIO    GPIO_NUM_18
#define KEY_OK_GPIO      GPIO_NUM_15
#define KEY_BACK_GPIO    GPIO_NUM_16
#define KEY_SENSOR_GPIO  GPIO_NUM_45
#define KEY_VIDEO_GPIO   GPIO_NUM_9
#define KEY_POWER_GPIO   GPIO_NUM_42

typedef enum {
    KEY_EVENT_NONE = 0,

    KEY_EVENT_SPEED,        /* IO0 短按：切换低速/中速/高速 */
    KEY_EVENT_LASER,        /* IO0 长按2秒：开关激光测距 */
    KEY_EVENT_FMODE,        /* IO8 短按：切换悬停/定高/手动 */
    KEY_EVENT_HEAD_TOGGLE,  /* IO8 长按2秒：无头/有头 */
    KEY_EVENT_OK,           /* IO15 短按：起飞/降落；菜单确定 */
    KEY_EVENT_BACK,         /* IO16 短按：微调页；菜单返回 */
    KEY_EVENT_MENU,         /* IO16 长按2秒：进入菜单 */
    KEY_EVENT_UP,           /* IO17 短按：急停；菜单上 */
    KEY_EVENT_DOWN,         /* IO18 短按：菜单下 */
    KEY_EVENT_SENSOR,       /* IO45 短按：传感器数据页 */
    KEY_EVENT_VIDEO,        /* IO9 短按：进入/退出摄像头画面 */

    KEY_EVENT_POWER_HOLD_1S, /* IO42 长按1秒（开机状态下关机） */
    KEY_EVENT_POWER_HOLD_2S, /* IO42 长按2秒（关机状态下开机） */
    KEY_EVENT_RESET,         /* IO42 + IO15 同时长按2秒：恢复出厂设置 */
} key_event_t;

/* 初始化按键 GPIO，并把当前电平作为初始状态（避免上电瞬间误触发） */
void KEY_Init(void);

/* 非阻塞扫描，需要周期性调用（10ms 一次），返回“刚发生”的事件 */
key_event_t KEY_Scan(void);

#endif
