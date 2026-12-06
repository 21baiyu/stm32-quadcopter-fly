#include <string.h>
#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include "atkp.h"
#include "radiolink.h"
#include "uart_syslink.h"
#include "usblink.h"
#include "usbd_usr.h"
#include "stabilizer.h"
#include "motors.h"
#include "commander.h"
#include "flip.h"
#include "pm.h"
#include "pid.h"
#include "attitude_pid.h"
#include "sensors.h"
#include "position_pid.h"
#include "config_param.h"
#include "power_control.h"
#include "remoter_ctrl.h"
#include "optical_flow.h"
#include "state_estimator.h"

/*FreeRTOS相关头文件*/
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"

/********************************************************************************	 
 
 * 无线通信驱动代码	
 
 * 说明：此文件程序基于于匿名科创地面站V4.34通信协议下位机,示例代码修改。
 *
 * 修改说明:
 * 版本V1.3 增加用户数据(USERDATA)上传功能，方便用户上传需要调试的数据到上位机，
 * 上位机实时打印波形，方便用户调试。
********************************************************************************/

//数据拆分宏定义
#define  BYTE0(dwTemp)       ( *( (u8 *)(&dwTemp)	)  )
#define  BYTE1(dwTemp)       ( *( (u8 *)(&dwTemp) + 1) )
#define  BYTE2(dwTemp)       ( *( (u8 *)(&dwTemp) + 2) )
#define  BYTE3(dwTemp)       ( *( (u8 *)(&dwTemp) + 3) )

//数据返回周期时间（单位ms）
#define  PERIOD_STATUS		30
#define  PERIOD_SENSOR 		10
#define  PERIOD_RCDATA 		40
#define  PERIOD_POWER 		100
#define  PERIOD_MOTOR		40
#define  PERIOD_SENSOR2 	40
#define  PERIOD_SPEED   	50
#define  PERIOD_USERDATA   	20

#define ATKP_RX_QUEUE_SIZE 	10 /*ATKP包接收队列消息个数*/


bool isConnect = false;
bool isInit = false;
bool flyable = false;
static xQueueHandle rxQueue;

extern PidObject pidAngleRoll;
extern PidObject pidAnglePitch;
extern PidObject pidAngleYaw;
extern PidObject pidRateRoll;
extern PidObject pidRatePitch;
extern PidObject pidRateYaw;
 
extern bool isEnableVl53lxx;

/* 调试计数：确认飞机端下发的遥控数据帧到底有没有被飞控解析 */
volatile u32 dbgDownTotal = 0;
volatile u32 dbgDownOther = 0;
volatile u32 dbgDownRemoter = 0;
volatile u32 dbgDownRemoterData = 0;
volatile u32 dbgDownRemoterCmd = 0;

static void atkpSendPacket(atkp_t *p)
{
	radiolinkSendPacket(p);
	
	if(getusbConnectState())
	{
		usblinkSendPacket(p);
	}	
}
/***************************发送至匿名上位机指令******************************/

static void sendPid(u8 group,float p1_p,float p1_i,float p1_d,float p2_p,float p2_i,float p2_d,float p3_p,float p3_i,float p3_d)
{
	u8 _cnt=0;
	atkp_t p;
	vs16 _temp;
	
	p.msgID = 0x10+group-1;

	_temp = p1_p * 10 ;
	p.data[_cnt++]=BYTE1(_temp);
	p.data[_cnt++]=BYTE0(_temp);
	_temp = p1_i * 10 ;
	p.data[_cnt++]=BYTE1(_temp);
	p.data[_cnt++]=BYTE0(_temp);
	_temp = p1_d * 10 ;
	p.data[_cnt++]=BYTE1(_temp);
	p.data[_cnt++]=BYTE0(_temp);
	_temp = p2_p * 10 ;
	p.data[_cnt++]=BYTE1(_temp);
	p.data[_cnt++]=BYTE0(_temp);
	_temp = p2_i * 10 ;
	p.data[_cnt++]=BYTE1(_temp);
	p.data[_cnt++]=BYTE0(_temp);
	_temp = p2_d * 10 ;
	p.data[_cnt++]=BYTE1(_temp);
	p.data[_cnt++]=BYTE0(_temp);
	_temp = p3_p * 10 ;
	p.data[_cnt++]=BYTE1(_temp);
	p.data[_cnt++]=BYTE0(_temp);
	_temp = p3_i * 10 ;
	p.data[_cnt++]=BYTE1(_temp);
	p.data[_cnt++]=BYTE0(_temp);
	_temp = p3_d * 10 ;
	p.data[_cnt++]=BYTE1(_temp);
	p.data[_cnt++]=BYTE0(_temp);
	
	p.dataLen = _cnt;
	atkpSendPacket(&p);
}

static void sendCheck(u8 head, u8 check_sum)
{
	atkp_t p;
	
	p.msgID = UP_CHECK;
	p.dataLen = 2;
	p.data[0] = head;
	p.data[1] = check_sum;
	atkpSendPacket(&p);
}

/* ==================== 传感器上报（A5 5A 帧，与「四轴飞行器」工程一致） ====================
 * USART2 -> 飞控 ESP32 -> ESP-NOW -> 遥控器；ESP32 端原样透传，不再做协议翻译：
 *   陀螺: [A5][5A][01][gxL][gxH][gyL][gyH][gzL][gzH][sum]
 *   气压: [A5][5A][03][paL][paM][paH][pa3][tL][tH][sum]     气压 Pa + 温度 0.1℃
 *   激光: [A5][5A][04][mmL][mmH][status][valid][0][0][sum]  距离 mm
 *   光流: [A5][5A][05][dxL][dxH][dyL][dyH][squal][flags][sum]
 *   电机: [A5][5A][07][m1][m2][m3][m4][roll][pitch][sum]   油门百分比 + 姿态角 int8
 *   sum = 前 9 字节累加 & 0xFF，数据小端在前；上报周期 50ms（20Hz）
 */
#define TELEM_SYNC0       0xA5
#define TELEM_SYNC1       0x5A
#define TELEM_TYPE_GYRO   0x01
#define TELEM_TYPE_BARO   0x03
#define TELEM_TYPE_LASER  0x04
#define TELEM_TYPE_FLOW   0x05
#define TELEM_TYPE_MOTOR  0x07

/* spi_spl06.c 内的全局量：最近一次气压（Pa）与温度（℃） */
extern float baro_pressure;
extern float temperature;

static void telemSendFrame(u8 type, const u8 *d)
{
	u8 f[10];
	u8 i;
	u8 sum = 0;

	f[0] = TELEM_SYNC0;
	f[1] = TELEM_SYNC1;
	f[2] = type;
	for (i = 0; i < 6; i++)
	{
		f[3 + i] = d[i];
	}
	for (i = 0; i < 9; i++)
	{
		sum += f[i];
	}
	f[9] = sum;

	uartslkSendDataDmaBlocking(10, f);
}

/* 每 1ms 调一次，50ms 组一包，即 20Hz 上报 */
static void telemSendPeriod(void)
{
	static u16 count_ms = 0;
	u8 d[6];

	if (++count_ms < 50)
	{
		return;
	}
	count_ms = 0;

	/* 陀螺仪原始值（ICM20602，遥控器直接显示原始计数） */
	{
		Axis3i16 acc, gyro, mag;

		getSensorRawData(&acc, &gyro, &mag);
		d[0] = (u8)(gyro.x & 0xFF); d[1] = (u8)((gyro.x >> 8) & 0xFF);
		d[2] = (u8)(gyro.y & 0xFF); d[3] = (u8)((gyro.y >> 8) & 0xFF);
		d[4] = (u8)(gyro.z & 0xFF); d[5] = (u8)((gyro.z >> 8) & 0xFF);
		telemSendFrame(TELEM_TYPE_GYRO, d);
	}

	/* 气压（Pa）+ 温度（0.1℃）：取 SPL06 驱动每次测量后更新的全局量 */
	{
		s32 pa = (s32)baro_pressure;
		s16 t10 = (s16)(temperature * 10.0f);

		/* 上电初期气压计还没出有效值时按 0 上报，避免遥控器显示离谱气压 */
		if (pa < 30000 || pa > 120000)
		{
			pa = 0;
			t10 = 0;
		}
		d[0] = (u8)(pa & 0xFF); d[1] = (u8)((pa >> 8) & 0xFF);
		d[2] = (u8)((pa >> 16) & 0xFF); d[3] = (u8)((pa >> 24) & 0xFF);
		d[4] = (u8)(t10 & 0xFF); d[5] = (u8)((t10 >> 8) & 0xFF);
		telemSendFrame(TELEM_TYPE_BARO, d);
	}

	/* 激光测距（mm）：vl53lxx.distance 单位是 cm，×10 换成 mm 再上报；
	 * 模块未启用/读数无效时 status=1、valid=0 */
	{
		u16 mm = 0;
		u8 status = 1;
		u8 valid = 0;

		if (isEnableVl53lxx && vl53lxx.distance > 0.1f && vl53lxx.distance < 500.0f)
		{
			mm = (u16)(vl53lxx.distance * 10.0f + 0.5f);
			status = 0;
			valid = 1;
		}
		d[0] = (u8)(mm & 0xFF); d[1] = (u8)((mm >> 8) & 0xFF);
		d[2] = status; d[3] = valid; d[4] = 0; d[5] = 0;
		telemSendFrame(TELEM_TYPE_LASER, d);
	}

	/* 光流：像素位移 + 表面质量 + 标志 */
	{
		s16 dx, dy;
		u8 squal, flags;

		getFlowRaw(&dx, &dy, &squal, &flags);
		d[0] = (u8)((u16)dx & 0xFF); d[1] = (u8)(((u16)dx >> 8) & 0xFF);
		d[2] = (u8)((u16)dy & 0xFF); d[3] = (u8)(((u16)dy >> 8) & 0xFF);
		d[4] = squal; d[5] = flags;
		telemSendFrame(TELEM_TYPE_FLOW, d);
	}

	/* 四路电机油门百分比 + 姿态角（int8，单位度） */
	{
		motorPWM_t pwm;
		attitude_t att;
		u32 m[4];
		u8 i;

		getMotorPWM(&pwm);
		getAttitudeData(&att);
		m[0] = pwm.m1; m[1] = pwm.m2; m[2] = pwm.m3; m[3] = pwm.m4;
		for (i = 0; i < 4; i++)
		{
			u32 pct = m[i] * 100 / 65535;
			d[i] = (u8)(pct > 100 ? 100 : pct);
		}
		d[4] = (u8)(s8)att.roll;
		d[5] = (u8)(s8)att.pitch;
		telemSendFrame(TELEM_TYPE_MOTOR, d);
	}
}

static u8 atkpCheckSum(atkp_t *packet)
{
	u8 sum;
	sum = DOWN_BYTE1;
	sum += DOWN_BYTE2;
	sum += packet->msgID;
	sum += packet->dataLen;
	for(int i=0; i<packet->dataLen; i++)
	{
		sum += packet->data[i];
	}
	return sum;
}

static void atkpReceiveAnl(atkp_t *anlPacket)
{
	if(anlPacket->msgID	== DOWN_COMMAND)
	{
		switch(anlPacket->data[0])
		{
			case D_COMMAND_ACC_CALIB:
				break;
			
			case D_COMMAND_GYRO_CALIB:
				break;
			
			case D_COMMAND_MAG_CALIB:				
				break;
			
			case D_COMMAND_BARO_CALIB:
				break;
			
			case D_COMMAND_ACC_CALIB_STEP1:
				break;
			case D_COMMAND_ACC_CALIB_STEP2:
				break;
			case D_COMMAND_ACC_CALIB_STEP3:
				break;
			case D_COMMAND_ACC_CALIB_STEP4:
				break;
			case D_COMMAND_ACC_CALIB_STEP5:
				break;
			case D_COMMAND_ACC_CALIB_STEP6:
				break;
			
			case D_COMMAND_FLIGHT_LOCK:
				flyable = false;
				break;
			
			case D_COMMAND_FLIGHT_ULOCK:
				flyable = true;
		}
	}			
	else if(anlPacket->msgID == DOWN_ACK)
	{
		if(anlPacket->data[0] == D_ACK_READ_PID)/*读取PID参数*/
		{
			sendPid(1, pidRateRoll.kp, pidRateRoll.ki, pidRateRoll.kd,
					   pidRatePitch.kp, pidRatePitch.ki, pidRatePitch.kd,
					   pidRateYaw.kp, pidRateYaw.ki, pidRateYaw.kd 
				   );
			sendPid(2, pidAngleRoll.kp, pidAngleRoll.ki, pidAngleRoll.kd,
					   pidAnglePitch.kp, pidAnglePitch.ki, pidAnglePitch.kd,
					   pidAngleYaw.kp, pidAngleYaw.ki, pidAngleYaw.kd 
				   );
			sendPid(3, pidVZ.kp, pidVZ.ki, pidVZ.kd,
					   pidZ.kp, pidZ.ki, pidZ.kd,
					   pidVX.kp, pidVX.ki, pidVX.kd
				   );
			sendPid(4, pidX.kp, pidX.ki, pidX.kd,
					   0, 0, 0,
					   0, 0, 0
				   );
		}
		if(anlPacket->data[0] == D_ACK_RESET_PARAM)/*恢复默认参数*/
		{
			resetConfigParamPID();
			
			attitudeControlInit(RATE_PID_DT, ANGEL_PID_DT); /*初始化姿态PID*/	
			positionControlInit(VELOCITY_PID_DT, POSITION_PID_DT); /*初始化位置PID*/
			
			sendPid(1, pidRateRoll.kp, pidRateRoll.ki, pidRateRoll.kd,
					   pidRatePitch.kp, pidRatePitch.ki, pidRatePitch.kd,
					   pidRateYaw.kp, pidRateYaw.ki, pidRateYaw.kd 
				   );
			sendPid(2, pidAngleRoll.kp, pidAngleRoll.ki, pidAngleRoll.kd,
					   pidAnglePitch.kp, pidAnglePitch.ki, pidAnglePitch.kd,
					   pidAngleYaw.kp, pidAngleYaw.ki, pidAngleYaw.kd 
				   );
			sendPid(3, pidVZ.kp, pidVZ.ki, pidVZ.kd,
					   pidZ.kp, pidZ.ki, pidZ.kd,
					   pidVX.kp, pidVX.ki, pidVX.kd
				   );
			sendPid(4, pidX.kp, pidX.ki, pidX.kd,
					   0, 0, 0,
					   0, 0, 0
				   );
		}
	}
//	else if(anlPacket->msgID == DOWN_POWER)/*nrf51822*/ //待XYD移植
//	{
// 		pmSyslinkUpdate(anlPacket);
//	}
	else if(anlPacket->msgID == DOWN_REMOTER)/*遥控器*/	
	{
		remoterCtrlProcess(anlPacket);
	}
	else if(anlPacket->msgID == DOWN_PID1)
	{
		pidRateRoll.kp  = 0.1*((s16)(*(anlPacket->data+0)<<8)|*(anlPacket->data+1));
		pidRateRoll.ki  = 0.1*((s16)(*(anlPacket->data+2)<<8)|*(anlPacket->data+3));
		pidRateRoll.kd  = 0.1*((s16)(*(anlPacket->data+4)<<8)|*(anlPacket->data+5));
		pidRatePitch.kp = 0.1*((s16)(*(anlPacket->data+6)<<8)|*(anlPacket->data+7));
		pidRatePitch.ki = 0.1*((s16)(*(anlPacket->data+8)<<8)|*(anlPacket->data+9));
		pidRatePitch.kd = 0.1*((s16)(*(anlPacket->data+10)<<8)|*(anlPacket->data+11));
		pidRateYaw.kp   = 0.1*((s16)(*(anlPacket->data+12)<<8)|*(anlPacket->data+13));
		pidRateYaw.ki   = 0.1*((s16)(*(anlPacket->data+14)<<8)|*(anlPacket->data+15));
		pidRateYaw.kd   = 0.1*((s16)(*(anlPacket->data+16)<<8)|*(anlPacket->data+17));
		u8 cksum = atkpCheckSum(anlPacket);
		sendCheck(anlPacket->msgID,cksum);
	}
	else if(anlPacket->msgID == DOWN_PID2)
	{
		pidAngleRoll.kp  = 0.1*((s16)(*(anlPacket->data+0)<<8)|*(anlPacket->data+1));
		pidAngleRoll.ki  = 0.1*((s16)(*(anlPacket->data+2)<<8)|*(anlPacket->data+3));
		pidAngleRoll.kd  = 0.1*((s16)(*(anlPacket->data+4)<<8)|*(anlPacket->data+5));
		pidAnglePitch.kp = 0.1*((s16)(*(anlPacket->data+6)<<8)|*(anlPacket->data+7));
		pidAnglePitch.ki = 0.1*((s16)(*(anlPacket->data+8)<<8)|*(anlPacket->data+9));
		pidAnglePitch.kd = 0.1*((s16)(*(anlPacket->data+10)<<8)|*(anlPacket->data+11));
		pidAngleYaw.kp   = 0.1*((s16)(*(anlPacket->data+12)<<8)|*(anlPacket->data+13));
		pidAngleYaw.ki   = 0.1*((s16)(*(anlPacket->data+14)<<8)|*(anlPacket->data+15));
		pidAngleYaw.kd   = 0.1*((s16)(*(anlPacket->data+16)<<8)|*(anlPacket->data+17));
		u8 cksum = atkpCheckSum(anlPacket);
		sendCheck(anlPacket->msgID,cksum);
	}		
	else if(anlPacket->msgID == DOWN_PID3)
	{
		pidVZ.kp = 0.1*((s16)(*(anlPacket->data+0)<<8)|*(anlPacket->data+1));
		pidVZ.ki = 0.1*((s16)(*(anlPacket->data+2)<<8)|*(anlPacket->data+3));
		pidVZ.kd = 0.1*((s16)(*(anlPacket->data+4)<<8)|*(anlPacket->data+5));
		
		pidZ.kp = 0.1*((s16)(*(anlPacket->data+6)<<8)|*(anlPacket->data+7));
		pidZ.ki = 0.1*((s16)(*(anlPacket->data+8)<<8)|*(anlPacket->data+9));
		pidZ.kd = 0.1*((s16)(*(anlPacket->data+10)<<8)|*(anlPacket->data+11));
		
		pidVX.kp = 0.1*((s16)(*(anlPacket->data+12)<<8)|*(anlPacket->data+13));
		pidVX.ki = 0.1*((s16)(*(anlPacket->data+14)<<8)|*(anlPacket->data+15));
		pidVX.kd = 0.1*((s16)(*(anlPacket->data+16)<<8)|*(anlPacket->data+17));
		
		pidVY = pidVX;	//位置速率PID，X\Y方向是一样的
		
		u8 cksum = atkpCheckSum(anlPacket);
		sendCheck(anlPacket->msgID,cksum);
	}
	else if(anlPacket->msgID == DOWN_PID4)
	{
		pidX.kp = 0.1*((s16)(*(anlPacket->data+0)<<8)|*(anlPacket->data+1));
		pidX.ki = 0.1*((s16)(*(anlPacket->data+2)<<8)|*(anlPacket->data+3));
		pidX.kd = 0.1*((s16)(*(anlPacket->data+4)<<8)|*(anlPacket->data+5));
		
		pidY = pidX;	//位置保持PID，X\Y方向是一样的
		
		u8 cksum = atkpCheckSum(anlPacket);
		sendCheck(anlPacket->msgID,cksum);
	}
	else if(anlPacket->msgID == DOWN_PID5)
	{
		u8 cksum = atkpCheckSum(anlPacket);
		sendCheck(anlPacket->msgID,cksum);
	}
	else if(anlPacket->msgID == DOWN_PID6)
	{
//		s16 temp1  = ((s16)(*(anlPacket->data+0)<<8)|*(anlPacket->data+1));
//		s16 temp2  = ((s16)(*(anlPacket->data+2)<<8)|*(anlPacket->data+3));
//		s16 temp3  = ((s16)(*(anlPacket->data+4)<<8)|*(anlPacket->data+5));
		s16 enable = ((s16)(*(anlPacket->data+6)<<8)|*(anlPacket->data+7));
		s16 m1_set = ((s16)(*(anlPacket->data+8)<<8)|*(anlPacket->data+9));
		s16 m2_set = ((s16)(*(anlPacket->data+10)<<8)|*(anlPacket->data+11));
		s16 m3_set = ((s16)(*(anlPacket->data+12)<<8)|*(anlPacket->data+13));
		s16 m4_set = ((s16)(*(anlPacket->data+14)<<8)|*(anlPacket->data+15));
		setMotorPWM(enable,m1_set,m2_set,m3_set,m4_set);
		attitudePIDwriteToConfigParam();
		positionPIDwriteToConfigParam();
		u8 cksum = atkpCheckSum(anlPacket);
		sendCheck(anlPacket->msgID,cksum);
	}
} 

void atkpTxTask(void *param)
{
	static u16 ackPeriod = 0;
	sendMsgACK();
	while(1)
	{
		/* 周期重发 ACK：遥控器只靠 CMD_GET_MSG 时，ACK 可能停在开机时的 can_fly=0 */
		if (++ackPeriod >= 1000)
		{
			ackPeriod = 0;
			sendMsgACK();
		}
		telemSendPeriod();
		vTaskDelay(1);//vTaskDelay(1);减小传输频率
	}
}

void atkpRxAnlTask(void *param)
{
	atkp_t p;
	while(1)
	{
		xQueueReceive(rxQueue, &p, portMAX_DELAY);
		dbgDownTotal++;
		if (p.msgID == DOWN_REMOTER)
		{
			dbgDownRemoter++;
			if (p.dataLen > 0 && p.data[0] == REMOTER_DATA)
				dbgDownRemoterData++;
			else
				dbgDownRemoterCmd++;
		}
		else
		{
			dbgDownOther++;
		}
		atkpReceiveAnl(&p);
	}
}

void atkpInit(void)
{
	if(isInit) return;
	rxQueue = xQueueCreate(ATKP_RX_QUEUE_SIZE, sizeof(atkp_t));
	ASSERT(rxQueue);
	isInit = true;
}

bool atkpReceivePacketBlocking(atkp_t *p)
{
	ASSERT(p);
	ASSERT(p->dataLen <= ATKP_MAX_DATA_SIZE);
	return xQueueSend(rxQueue, p, portMAX_DELAY);	
}
