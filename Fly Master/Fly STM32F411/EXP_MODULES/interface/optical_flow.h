#ifndef __OPTICAL_FLOW_H
#define __OPTICAL_FLOW_H
#include "sys.h"
#include <stdbool.h>
#include "spi1.h"
#include "stabilizer_types.h"
#include "module_mgt.h"
#include "vl53lxx.h"

/********************************************************************************	 
 
 * 光流模块驱动代码	
 
 
 * 版本V1.3 增加光流数据结构体opFlow_t，用于存放光流各项数据，方便用户调试。
********************************************************************************/

typedef struct opFlow_s 
{
	float pixSum[2];		/*累积像素*/
	float pixComp[2];		/*像素补偿*/
	float pixValid[2];		/*有效像素*/
	float pixValidLast[2];	/*上一次有效像素*/
	
	float deltaPos[2];		/*2帧之间的位移 单位cm*/
	float deltaVel[2];		/*速度 单位cm/s*/
	float posSum[2];		/*累积位移 单位cm*/
	float velLpf[2];		/*速度低通 单位cm/s*/
	
	bool isOpFlowOk;		/*光流状态*/
	bool isDataValid;		/*数据有效*/

} opFlow_t;

extern opFlow_t opFlow;

//XYD移植
#define NCS_PIN				PAout(15)
#define NCS_GPIO_Pin	GPIO_Pin_15
#define NCS_GPIOx			GPIOA
 
bool getOpFlowData(state_t *state, float dt);	//读取光流数据
void opticalFlowInit(void);		/*初始化光流模块*/
bool getOpDataState(void);		/*光流数据状态*/
void opticalFlowProcess(void);

/* 取最近一次 PMW3901 原始运动数据，供 USART2 遥测上报使用 */
void getFlowRaw(s16 *dx, s16 *dy, u8 *squal, u8 *flags);
#endif
