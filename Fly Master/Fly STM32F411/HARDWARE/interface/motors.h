#ifndef __MOTORS_H
#define __MOTORS_H
#include "sys.h"
#include <stdint.h>
#include <stdbool.h>
#include "config.h"

/********************************************************************************	 
 
 * 电机驱动代码	
  
********************************************************************************/


/* 96M主频下 8位精度输出375K PWM */
#define TIM_CLOCK_HZ 				96000000
#define MOTORS_PWM_BITS           	8
#define MOTORS_PWM_PERIOD         	((1<<MOTORS_PWM_BITS) - 1)
  
#define NBR_OF_MOTORS 	4
#define MOTOR_M1  			0
#define MOTOR_M2  			1
#define MOTOR_M3  			2
#define MOTOR_M4  			3


#define ESC_PWM_CTR_EN 1 

#if ESC_PWM_CTR_EN
#define MOTORS_PWM_PRESCALE       	949 //949（输出~396Hz），电调控制频率应该在400Hz左右
#define MOTORS_ESC_PWM_MIN 0.41//电调关闭电压，小于启动电压；电调启动百分比43% 
#define MOTORS_ESC_PWM_MAX 1//最大值100%
#define MOTORS_TEST_RATIO         (u16)(0.1  * (1 << 16))//10%
#define MOTORS_TEST_ON_TIME_MS    500
#define MOTORS_TEST_DELAY_TIME_MS 300
#define MOTORS_PWM_SCALE 0.7//降低输出值，增加动力余量，减少超过100%值的比例(否则出现抖动)

void escInit(void);//电调PWM初始化

#else
#define MOTORS_PWM_PRESCALE       	0
#define MOTORS_TEST_RATIO         (u16)(0.2f*(1<<16))	//20%
#define MOTORS_TEST_ON_TIME_MS    50
#define MOTORS_TEST_DELAY_TIME_MS 150
#define MOTORS_PWM_SCALE 1.0f//降低输出值，增加动力余量，减少超过100%值的比例
#endif
 
void motorsInit(void);		/*电机初始化*/ 
bool motorsTest(void);		/*电机测试*/
void motorsSetRatio(u32 id, u16 ithrust);	/*设置电机占空比*/

#endif /* __MOTORS_H */

