#ifndef __LED_H
#define __LED_H
#include "sys.h"
#include <stdbool.h>

/********************************************************************************	 
 
 * LED驱动代码	
 
********************************************************************************/

#define LED_NUM 7

typedef enum 
{
	LED_BLUE_L = 0, 
	LED_GREEN_L, 
	LED_RED_L, 
	LED_GREEN_R, 
	LED_RED_R,
	LED_BLUE_F,
	LED_BLUE_B	
} led_e;


#define DATA_RX_LED		LED_GREEN_L	/*无线数据接收指示灯*/
#define DATA_TX_LED		LED_RED_L	/*无线数据发送指示灯*/
#define CHG_LED 			LED_BLUE_L	/*充电指示灯*/
#define LOWBAT_LED		LED_BLUE_B	/*电池低电量指示灯*/
//#define LOWBAT_LED		LED_RED_R	/*电池低电量指示灯*/
#define SYS_LED   		LED_GREEN_R	/*系统心跳指示灯*/
#define ERR_LED1     	LED_RED_L	/*出错指示灯1*/
#define ERR_LED2   		LED_RED_R	/*出错指示灯2*/


#define LED_BACK_PIN	GPIO_Pin_9
#define LED_FRONT_PIN	GPIO_Pin_10  
#define LED_BACK(x) 	do { x ?                                      \
                             GPIO_SetBits(GPIOA, LED_BACK_PIN) :  \
                             GPIO_ResetBits(GPIOA, LED_BACK_PIN); \
                        } while(0)  /*LED_BACK输出 */

#define LED_FRONT(x) 	do { x ?                                      \
                             GPIO_SetBits(GPIOA, LED_FRONT_PIN) :  \
                             GPIO_ResetBits(GPIOA, LED_FRONT_PIN); \
                        } while(0)  /*LED_FRONT输出 */


void ledInit(void);		/* LED初始化 */
bool ledTest(void);		/* LED测试 */
void ledSetAll(void);	/* 开启所有LED */
void ledClearAll(void);	/* 关闭所有LED */
void ledSet(led_e led, bool value);	/* 设置某个LED的状态 */
void ledFlashOne(led_e led, u32 onTime, u32 offTime);	/*LED闪烁1次*/


#endif
