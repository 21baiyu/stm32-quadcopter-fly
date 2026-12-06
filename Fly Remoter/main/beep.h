#ifndef __BEEP_H
#define __BEEP_H

#include <stdint.h>

/*
 * 蜂鸣器：IO38_BEEP -> Q3(SI2302) 栅极，高电平导通，蜂鸣器两端 3V3/GND。
 * 采用 LEDC 2.7kHz 方波驱动（有源/无源蜂鸣器均可发声），非阻塞。
 */

void BEEP_Init(void);

/* 响 ms 毫秒 */
void BEEP_Beep(uint16_t ms);

/* 播放节奏：pattern 依次为 响/停/响/停... 的毫秒数，n <= 8 */
void BEEP_Play(const uint16_t *pattern, int n);

#endif
