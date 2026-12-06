#ifndef __PM_H
#define __PM_H
#include <stdbool.h>
#include "atkp.h"
/********************************************************************************	 
 
 * 电源管理驱动代码	
  
********************************************************************************/
#include "motors.h"
#if ESC_PWM_CTR_EN
#define PM_BAT_LOW_VOLTAGE   			3.5f 
#define PM_BAT_LOW_TIMEOUT   			(3000 * 1) 	/* 3s */
#else
#define PM_BAT_LOW_VOLTAGE   			3.55f 
#define PM_BAT_LOW_TIMEOUT   			(1000 * 3) 	/* 3s */
#endif

typedef enum
{
	battery,
	charging,
	charged,
	lowPower,
	shutDown,
	
} PMStates;


void pmInit(void);
bool pmTest(void);
void pmTask(void *param);
void pmSyslinkUpdate(atkp_t *slp);
float pmGetBatteryVoltage(void);
bool getIsLowpower(void);


#endif /* __PM_H */
