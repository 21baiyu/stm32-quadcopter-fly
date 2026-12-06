#include "module_mgt.h"
#include "module_detect.h"
#include "ledring12.h"
#include "wifi_ctrl.h"
#include "optical_flow.h"

/*FreeRTOS相关头文件*/
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"

/********************************************************************************	 
 
 * 扩展模块管理驱动代码	
 
********************************************************************************/

static xTimerHandle timer;
static enum expModuleID moduleID = NO_MODULE;

//获取扩展模块ID
enum expModuleID getModuleID(void)
{
	return moduleID;
}

 

//软件定时器中断检测扩展模块
static void expModuleDetect(xTimerHandle xTimer)//
{
	static u8 cnt = 0;
	enum expModuleID id = getModuleDriverID();

	if(id != moduleID && ++cnt > 3)
	{
		cnt = 0;
		moduleID = id;	/*更新模块ID*/
		
 
		
		if(id == LED_RING)
		{
			ledring12Init();
		}
		else if(id == WIFI_CAMERA)
		{
			wifiModuleInit();
		}		
		else if(id == OPTICAL_FLOW)
		{
			opticalFlowInit();
		}
		else if(id == MODULE1)
		{
		}	
	}
}

//扩展模块管理任务
void expModuleMgtTask(void* param)
{
	timer = xTimerCreate( "expModuleTimer", 500, pdTRUE, NULL, expModuleDetect);
	xTimerStart(timer, portMAX_DELAY);
	while(1)
	{	
		vTaskDelay(1000);
	}
}

