#ifndef __UI_H
#define __UI_H

#include <stdbool.h>
#include "lvgl.h"

/* 初始化 LVGL、创建界面（待机/开机/菜单/校准/提示），并启动按键扫描任务。
 * 上电后默认处于关机（待机）状态，需长按电源键 2 秒开机。 */
void UI_Init(void);

/* 最近一次校准保存的中点值（12bit ADC），供飞控/摇杆模块使用 */
typedef struct {
    int left_x;
    int left_y;
    int right_x;
    int right_y;
} ui_stick_center_t;

const ui_stick_center_t *UI_GetStickCenter(void);

/* 是否处于开机状态（含开机启动过程）；待机/关机时返回 false */
bool UI_IsPoweredOn(void);

#endif
