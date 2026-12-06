#include "string.h"
#include <math.h>
#include "sensfusion6.h"
#include "remoter_ctrl.h"
#include "config_param.h"
#include "commander.h"
#include "flip.h"
#include "radiolink.h"
#include "sensors.h"
#include "pm.h"
#include "stabilizer.h"
#include "module_mgt.h"
#include "ledring12.h"
#include "vl53lxx.h"

/*FreeRTOSï¿½ï¿½ï¿½Í·ï¿½Ä¼ï¿?/
#include "FreeRTOS.h"
#include "task.h"

/********************************************************************************	 
 
 * Ò£ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½	
 
 * ï¿½æ±¾V1.3 ï¿½ï¿½ï¿½ï¿½ï¿½Ïµï¿½Ð£×¼Í¨ï¿½ï¿½ï¿½ï¿½ï¿½Ï´ï¿½Î¢ï¿½ï¿½ï¿½ï¿½Ï¢ï¿½ï¿½
********************************************************************************/

static ctrlVal_t remoterCtrl;/*ï¿½ï¿½ï¿½Íµï¿½commanderï¿½ï¿½Ì¬ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½*/
static MiniFlyMsg_t msg;
static u8 reSendTimes = 3;	/*Î¢ï¿½ï¿½ï¿½Ø·ï¿½ï¿½ï¿½ï¿½ï¿½*/
static volatile bool remoterArmed = true;	/* é¥æŽ§å™¨æ˜¯å¦å¤„äºŽè§£é”çŠ¶æ€ï¼ŒRCLock å–å */

/*ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½ï¿½Ï¢*/
bool getRemoterArmed(void)
{
	return remoterArmed;
}

void sendMsgACK(void)
{
	msg.version = configParam.version;
	msg.mpu_selfTest = getIsMPU9250Present();
	msg.baro_slfTest = getIsBaroPresent();
	msg.isCanFly = getIsCalibrated();
	if(msg.isCanFly == true)	/*Ð£×¼Í¨ï¿½ï¿½Ö®ï¿½ï¿½ï¿½ï¿½Î¢ï¿½ï¿½Öµ*/
	{
		if(reSendTimes > 0) /*Î¢ï¿½ï¿½ï¿½Ø·ï¿½ï¿½ï¿½ï¿½ï¿½*/
		{
			reSendTimes--;
			msg.trimPitch = configParam.trimP;
			msg.trimRoll = configParam.trimR;
		}
	}
	msg.isLowpower = getIsLowpower();
//	msg.moduleID = getModuleID();//XYDï¿½ï¿½Ö²
	msg.moduleID = OPTICAL_FLOW;//XYDï¿½ï¿½Ö²	
	
	atkp_t p;
	p.msgID = UP_REMOTER;
	p.dataLen = sizeof(msg)+1;
	p.data[0] = ACK_MSG;
	memcpy(p.data+1, &msg, sizeof(msg));
	radiolinkSendPacketBlocking(&p);	
}

/*Ò£ï¿½ï¿½ï¿½ï¿½ï¿½Ý½ï¿½ï¿½Õ´ï¿½ï¿½ï¿½*/
void remoterCtrlProcess(atkp_t* pk)
{	
	if(pk->data[0] == REMOTER_CMD)
	{
		switch(pk->data[1])
		{
			case CMD_FLIGHT_LAND:
				if(getCommanderKeyFlight() != true)
				{
					setCommanderKeyFlight(true);
					setCommanderKeyland(false);
				}
				else
				{
					setCommanderKeyFlight(false);
					setCommanderKeyland(true);
				}
				break;

			case CMD_EMER_STOP:
				setCommanderKeyFlight(false);
				setCommanderKeyland(false);
				break;
			
			case CMD_FLIP:
				setFlipDir(pk->data[2]);
				break;
			
			case CMD_GET_MSG:
				sendMsgACK();
				break;
			
			case CMD_POWER_MODULE:
//				expModulePower(pk->data[2]);//XYDï¿½ï¿½Ö²
				break;
			
			case CMD_LEDRING_EFFECT:
				/* ²ÎÊý 1=µãÁÁ 0=Ï¨Ãð£ºÖ±½Ó¿ØÖÆ»ú±ÛÇ°ºóÕÕÃ÷µÆÌõ PA10 / PA9 */
				if (pk->data[2] != 0)
				{
					GPIO_SetBits(GPIOA, GPIO_Pin_9 | GPIO_Pin_10);
				}
				else
				{
					GPIO_ResetBits(GPIOA, GPIO_Pin_9 | GPIO_Pin_10);
				}
				break;
			
			case CMD_POWER_VL53LXX:
				setVl53lxxState(pk->data[2]);
				break;
		}
	}
	else if(pk->data[0] == REMOTER_DATA)
	{
		remoterData_t remoterData = *(remoterData_t*)(pk->data+1);
		
		remoterCtrl.roll = remoterData.roll;
		remoterCtrl.pitch = remoterData.pitch;
		remoterCtrl.yaw = remoterData.yaw;
		remoterCtrl.thrust = remoterData.thrust * 655.35f;
		remoterCtrl.trimPitch = remoterData.trimPitch;
		remoterCtrl.trimRoll = remoterData.trimRoll;
		remoterArmed = !remoterData.RCLock;
		
		setCommanderCtrlMode(remoterData.ctrlMode);
		setCommanderFlightmode(remoterData.flightMode);
		flightCtrldataCache(ATK_REMOTER, remoterCtrl);
	}
}

