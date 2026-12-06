#ifndef __LED_H
#define __LED_H

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/*
 *   LED2（红色) LED0 -> IO40
 *   LED3（蓝色）LED1 -> IO39
 * 电路：3V3 --- 510R --- LED --- IO，IO 输出低电平点亮。
 */
#define LED0_GPIO      GPIO_NUM_40
#define LED1_GPIO      GPIO_NUM_39

#define LED_ON_LEVEL   0
#define LED_OFF_LEVEL  1

#define LED0_ON()      gpio_set_level(LED0_GPIO, LED_ON_LEVEL)
#define LED0_OFF()     gpio_set_level(LED0_GPIO, LED_OFF_LEVEL)
#define LED1_ON()      gpio_set_level(LED1_GPIO, LED_ON_LEVEL)
#define LED1_OFF()     gpio_set_level(LED1_GPIO, LED_OFF_LEVEL)

void LED_Init(void);

#endif
