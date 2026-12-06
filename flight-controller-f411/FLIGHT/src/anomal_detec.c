#include <math.h>
#include "maths.h"
#include "commander.h"
#include "anomal_detec.h"
#include "remoter_ctrl.h"
#include "stabilizer.h"
#include "module_mgt.h"

/********************************************************************************	 
 
 * 异常检测驱动代码	
 
********************************************************************************/

#if defined(DETEC_ENABLED)

static u16 outFlipCnt = 0;		


static bool detecFreeFall(float accZ, float accMAG)	/*自由落体检测*/
{
	static u16 cnt;

	/*自由落体*/
	if(fabs(accMAG) < DETEC_FF_THRESHOLD && fabs(accZ + 1.f) < DETEC_FF_THRESHOLD)	
	{	
		if(++cnt >= (DETEC_FF_COUNT))
		{
			return true;
		}		
	}
	else
	{
		cnt=0;
	}
	
	return false;
}

static bool detecTumbled(const state_t *state)	/*碰撞检测*/
{
	static u16 cnt;
	
	float fAbsRoll  = fabs(state->attitude.roll);
	float fAbsPitch = fabs(state->attitude.pitch);
	float fMax = (fAbsRoll >= fAbsPitch) ? fAbsRoll : fAbsPitch;
	
	if(fMax > DETEC_TU_THRESHOLD)
	{
		if(++cnt >= DETEC_TU_COUNT)
		{
			return true;
		}
	}else 
	{
		cnt=0;
	}
	
	return false;
}
#endif

#include "led.h"
#include "delay.h"
/*异常检测*/
extern bool isExitFlip;	
void anomalDetec(const sensorData_t *sensorData, const state_t *state, const control_t *control)
{
#if defined(DETEC_ENABLED)
	
	if(sensorData->acc.z < -0.5 && isExitFlip == true && getCommanderKeyFlight())//非空翻，飞行状态；出现突然快速翻转掉落(电压不够掉电)在地上，后续代码没检测到这种情况，电机没停转，关掉定时器输出强制停机
	{ 
		TIM_Cmd(TIM4, DISABLE);  //失能TIM4
		TIM_Cmd(TIM2, DISABLE);  //失能TIM2	
	}	
//	else
//	{
//		TIM_Cmd(TIM4, ENABLE);  //使能TIM4
//		TIM_Cmd(TIM2, ENABLE);  //使能TIM2		
//	}
	
	if(control->flipDir != CENTER) 
	{
		outFlipCnt = 1000;
		return;
	}	

	if(state->isRCLocked == false && 		//遥控器解锁状态
	getCommanderKeyFlight() == false &&		//未飞行状态
	(getCommanderCtrlMode() & 0x01) == 0x01)//定高模式
	{
		float accMAG = (sensorData->acc.x*sensorData->acc.x) +
						(sensorData->acc.y*sensorData->acc.y) +
						(sensorData->acc.z*sensorData->acc.z);

		if(detecFreeFall(state->acc.z/980.f, accMAG) == true)/*自由落体检测*/
		{				
			setCommanderKeyFlight(true);
			setFastAdjustPosParam(35, 10, 0.f);	/*设置快速调整位置参数*/
		}
	}
	
	if(outFlipCnt > 0)	
	{
		outFlipCnt--;
	}
	if(outFlipCnt == 0 && detecTumbled(state)==true)/*碰撞检测*/
	{
		setCommanderKeyFlight(false);
		setCommanderKeyland(false);
	}			
  

#endif
}


