#include <math.h>
#include "maths.h"
#include "commander.h"
#include "atkp.h"
#include "config_param.h"
#include "radiolink.h"
#include "remoter_ctrl.h"
#include "stabilizer.h"
#include "state_estimator.h"
#include "position_pid.h"
#include "module_mgt.h"
#include "optical_flow.h"

/* FreeRTOS 相关头文件 */
#include "FreeRTOS.h"
#include "task.h"

/********************************************************************************
 * 遥控数据处理
********************************************************************************/

#define CLIMB_RATE			100.f
#define MAX_CLIMB_UP		100.f
#define MAX_CLIMB_DOWN		60.f

#define MIN_THRUST  	5000
#define MAX_THRUST  	60000

static bool isRCLocked;				/* 遥控器锁定状态 */
static ctrlValCache_t remoteCache;	/* 遥控器控制数据缓存 */
static ctrlValCache_t wifiCache;	/* WiFi 控制数据缓存 */
static ctrlValCache_t* nowCache = &remoteCache;/* 默认使用遥控器 */
static ctrlVal_t ctrlValLpf = {0.f};/* 控制数据低通滤波 */

static float minAccZ = 0.f; 
static float maxAccZ = 0.f; 

static YawModeType yawMode = XMODE;	/* 默认 X 模式 */
static commanderBits_t commander;

static float yawZero = 0.f;			/* 起飞/解锁瞬间的机头朝向，无头模式基准 */
static bool yawZeroValid = false;	/* 无头基准是否已锁存 */
static bool keyFlightLast = false;	/* 上一拍的一键起飞状态，用于检测上升沿 */
static bool armedLast = false;		/* 上一拍的解锁状态，用于检测上升沿 */

/* 调试计数：定位“悬停一会儿自动下降”到底走了哪条路径 */
volatile u32 dbgDropToGround = 0;
volatile u32 dbgKeyFlightSet = 0;
volatile u32 dbgKeyLandSet = 0;
volatile u32 dbgFailsafeRecover = 0;
static bool keyLandByFailsafe = false;

static void commanderLevelRPY(void)
{
	ctrlValLpf.roll = 0;
	ctrlValLpf.pitch = 0;
	ctrlValLpf.yaw = 0;
}

void commanderDropToGround(void)
{
	dbgDropToGround++;
	commanderLevelRPY();
	ctrlValLpf.thrust = 0;
	if(commander.keyFlight)	/* 飞行过程中，遥控信号断开保护 */
	{
		commander.keyLand = true;
		commander.keyFlight = false;
		keyLandByFailsafe = true;	/* 标记：这次降落是失控保护触发的，链路恢复可回到悬停 */
	}
}
u32 timestamp = 0;
/********************************************************
 * ctrlDataUpdate() 更新控制数据
 * 遥控器优先，WiFi 作为备用
*********************************************************/
static void ctrlDataUpdate(void)	
{
	static float lpfVal = 0.35f;
	u32 tickNow = getSysTickCnt();	

	timestamp = tickNow - wifiCache.timestamp;
	
	if ((tickNow - remoteCache.timestamp) < COMMANDER_WDT_TIMEOUT_STABILIZE) 
	{
		isRCLocked = false;			/* 未锁定 */
		nowCache = &remoteCache;	/* 遥控器控制数据 */
	}else 
	if ((tickNow - wifiCache.timestamp) < COMMANDER_WDT_TIMEOUT_STABILIZE) 
	{
		isRCLocked = false;			/* 未锁定 */
		nowCache = &wifiCache;		/* WiFi 控制数据 */
	}else 
	if ((tickNow - remoteCache.timestamp) < COMMANDER_WDT_TIMEOUT_SHUTDOWN) 
	{
		nowCache = &remoteCache;	/* 遥控器控制数据 */
		commanderLevelRPY();
	}else 
	if ((tickNow - wifiCache.timestamp) < COMMANDER_WDT_TIMEOUT_SHUTDOWN) 
	{
		nowCache = &wifiCache;		/* WiFi 控制数据 */
		commanderLevelRPY();
	} else 
	{
		isRCLocked = true;			/* 锁定 */
		nowCache = &remoteCache;
		commanderDropToGround();
	}
	
	if(isRCLocked == false)	/* 未锁定状态 */
	{
		ctrlVal_t ctrlVal =  nowCache->tarVal[nowCache->activeSide];	/* 读取控制数据 */
		
//		ctrlValLpf.thrust = ctrlVal.thrust;
//		ctrlValLpf.pitch = ctrlVal.pitch;
//		ctrlValLpf.roll = ctrlVal.roll;
//		ctrlValLpf.yaw = ctrlVal.yaw;
		
		ctrlValLpf.thrust += (ctrlVal.thrust - ctrlValLpf.thrust) * lpfVal;
		ctrlValLpf.pitch += (ctrlVal.pitch - ctrlValLpf.pitch) * lpfVal;
		ctrlValLpf.roll += (ctrlVal.roll - ctrlValLpf.roll) * lpfVal;
		ctrlValLpf.yaw += (ctrlVal.yaw - ctrlValLpf.yaw) * lpfVal;
		
		configParam.trimP = ctrlVal.trimPitch;	/* 更新微调值 */
		configParam.trimR = ctrlVal.trimRoll;
		
		if (ctrlValLpf.thrust < MIN_THRUST)
			ctrlValLpf.thrust = 0;	
		else 		
			ctrlValLpf.thrust = (ctrlValLpf.thrust>=MAX_THRUST) ? MAX_THRUST:ctrlValLpf.thrust;
	}
}

/************************************************************************
* 无头模式：把摇杆指令按偏航角旋转到机头参考系
* 无论机头朝向哪里，前后左右都按起飞时的方向感控制
************************************************************************/
static void rotateYawCarefree(setpoint_t *setpoint, const state_t *state)
{
	float yawRef = yawZeroValid ? yawZero : state->attitude.yaw;
	float yawNow = state->attitude.yaw - yawRef;	/* 相对起飞/解锁瞬间机头朝向的转角 */
	float yawRad;
	float cosy;
	float siny;
	
	/* 归一到 -180~180，避免 yaw 过 ±180 时旋转角跳变 360° */
	while (yawNow > 180.f)	yawNow -= 360.f;
	while (yawNow < -180.f)	yawNow += 360.f;
	
	yawRad = yawNow * DEG2RAD;
	cosy = cosf(yawRad);
	siny = sinf(yawRad);
	
	if(setpoint->mode.x ==  modeDisable || setpoint->mode.y ==  modeDisable)	/* 手动和定高模式 */
	{
		float originalRoll = setpoint->attitude.roll;
		float originalPitch = setpoint->attitude.pitch;

		/* 世界系（起飞朝向）-> 机体系：R(-psi)
		 * 机头右转 psi 后，原来的“前”在机体系里要往左转 psi 才能找回来 */
		setpoint->attitude.pitch = originalPitch * cosy + originalRoll * siny;
		setpoint->attitude.roll  = originalRoll * cosy - originalPitch * siny;
	}
	else if(setpoint->mode.x ==  modeVelocity || setpoint->mode.y ==  modeVelocity)	/* 速度模式 */
	{
		float originalVx = setpoint->velocity.x;
		float originalVy = setpoint->velocity.y;

		/* 速度与姿态用同一套世界系 -> 机体系旋转 */
		setpoint->velocity.x = originalVx * cosy + originalVy * siny;
		setpoint->velocity.y = originalVy * cosy - originalVx * siny;
	}
}

/* 控制数据缓存 */
void flightCtrldataCache(ctrlSrc_e ctrlSrc, ctrlVal_t pk)
{
	switch(ctrlSrc)
	{
		case ATK_REMOTER:
			remoteCache.tarVal[!remoteCache.activeSide] = pk;
			remoteCache.activeSide = !remoteCache.activeSide;
			remoteCache.timestamp = getSysTickCnt();
			break;
		
		case WIFI:
			wifiCache.tarVal[!wifiCache.activeSide] = pk;
			wifiCache.activeSide = !wifiCache.activeSide;
			wifiCache.timestamp = getSysTickCnt();
			break;
		default :
			break;
	}
}

extern bool isExitFlip;			/* 是否退出翻转 */
/********************************************************
* flyerAutoLand()
* 自动降落
*********************************************************/
void flyerAutoLand(setpoint_t *setpoint,const state_t *state)
{	
	static u8 lowThrustCnt = 0;
	static float stateVelLpf  = -30.f;
	
	setpoint->mode.z = modeVelocity;
	stateVelLpf += (state->velocity.z -  stateVelLpf) * 0.1f;	/* 垂直速度低通 */
	setpoint->velocity.z = -70.f - stateVelLpf;	/* 设定下降速度，单位 cm/s */

	if(getAltholdThrust() < 20000.f)	/* 推力低于阈值 */
	{
		lowThrustCnt++;
		if(lowThrustCnt > 10)
		{
			lowThrustCnt = 0;
			commander.keyLand = false;
			commander.keyFlight = false;
			keyLandByFailsafe = false;
			estRstAll();	/* 复位位置 */
		}	
	}else
	{
		lowThrustCnt = 0;
	}
	
	if(isExitFlip == true)	/* 退出翻转后检测加速度 */
	{
		float accZ = state->acc.z;
		if(minAccZ > accZ)
			minAccZ = accZ;
		if(maxAccZ < accZ)
			maxAccZ = accZ;
	}
	
	if (minAccZ < -80.f && maxAccZ > 320.f)
	{
		commander.keyLand = false;
		commander.keyFlight = false;
		estRstAll();	/* 复位位置 */
	}	
}

static bool initHigh = false;
static bool isAdjustingPosZ = false;/* 调整 Z 位置 */
static bool isAdjustingPosXY = true;/* 调整 XY 位置 */
static u8 adjustPosXYTime = 0;		/* XY 位置调整计时 */
static float errorPosX = 0.f;		/* X 位置误差 */
static float errorPosY = 0.f;		/* Y 位置误差 */
static float errorPosZ = 0.f;		/* Z 位置误差 */


void commanderGetSetpoint(setpoint_t *setpoint, state_t *state)
{	
	static float maxAccZ = 0.f;
	
	ctrlDataUpdate();	/* 更新控制数据 */
	
	state->isRCLocked = isRCLocked;

	/* 无头基准：一键起飞或解锁瞬间锁存，之后机头转动不再改变“前后左右”的参考方向 */
	{
		bool armedNow = (isRCLocked == false) && getRemoterArmed();
		bool nearGround = (state->position.z < 40.f);	/* 只在地面附近允许按解锁锁存，避免空中丢链恢复后重置基准 */
		
		if ((commander.keyFlight && !keyFlightLast && !initHigh) ||
		    (armedNow && !armedLast && nearGround))
		{
			yawZero = state->attitude.yaw;
			yawZeroValid = true;
		}
		if (!armedNow && !commander.keyFlight)
		{
			yawZeroValid = false;
		}
		
		keyFlightLast = commander.keyFlight;
		armedLast = armedNow;
	}

	/* 失控保护触发降落后，如果链路很快恢复且飞机还在空中，回到悬停；
	   只有“失控保护”触发的降落才允许恢复，手动第二下按降落绝不恢复。 */
	if (keyLandByFailsafe && isRCLocked == false)
	{
		if (state->position.z > 40.f)
		{
			keyLandByFailsafe = false;
			commander.keyLand = false;
			commander.keyFlight = true;
			initHigh = true;
			isAdjustingPosZ = false;
			dbgFailsafeRecover++;
		}
		else
		{
			keyLandByFailsafe = false;
		}
	}	/* 更新遥控器锁定状态 */
	
	if(commander.ctrlMode & 0x01)/* 定高/悬停模式 */
	{
		if(commander.keyLand)/* 一键降落 */
		{
			flyerAutoLand(setpoint, state);
		}
		else if(commander.keyFlight)/* 一键起飞 */ 
		{	
			setpoint->thrust = 0;
			setpoint->mode.z = modeAbs;		
			
			if (initHigh == false)
			{
				initHigh = true;	
				isAdjustingPosXY = true;
				errorPosX = 0.f;
				errorPosY = 0.f;
				errorPosZ = 0.f;

				setFastAdjustPosParam(0, 1, 80.f);	/* 一键起飞高度 80cm */															
			}		
				
			float climb = ((ctrlValLpf.thrust - 32767.f) / 32767.f);
			if(climb > 0.f) 
				climb *= MAX_CLIMB_UP;
			else
				climb *= MAX_CLIMB_DOWN;

			/* 遥控器未解锁（例如遥控器重启后 s_armed 复位）时，发送的油门是 0；
			   不能把这种 0 油门当成“全速下降”，否则飞机就会自己慢慢掉高度。 */
			if (getRemoterArmed() == false)
			{
				climb = 0.f;
			}
			
			if (fabsf(climb) > 2.f)
			{
				isAdjustingPosZ = true;												
				setpoint->mode.z = modeVelocity;
				setpoint->velocity.z = climb;

				if(climb < -(CLIMB_RATE/5.f))	/* 下降速度过大 */
				{
					if(isExitFlip == true)		/* 退出翻转后检测加速度 */
					{
						if(maxAccZ < state->acc.z)
							maxAccZ = state->acc.z;
						if(maxAccZ > 250.f)		/* 下降加速度过大，飞机紧急停桨 */
						{
							commander.keyFlight = false;
							estRstAll();	/* 复位位置 */
						}
					}
				}else
				{
					maxAccZ = 0.f;
				}
			}
			else if (isAdjustingPosZ == true)
			{
				isAdjustingPosZ = false;
			
				setpoint->mode.z = modeAbs;
				setpoint->position.z = state->position.z + errorPosZ;	/* 更新目标位置 */									
			}
			else if(isAdjustingPosZ == false)	/* Z 位置调整 */
			{
				errorPosZ = setpoint->position.z - state->position.z;
				errorPosZ = constrainf(errorPosZ, -10.f, 10.f);	/* 位置限幅，单位 cm */
			}			
		}
		else/* 降落状态 */
		{
			setpoint->mode.z = modeDisable;
			setpoint->thrust = 0;
			setpoint->velocity.z = 0;
			setpoint->position.z = 0;
			initHigh = false;
			isAdjustingPosZ = false;
		}
	}
	else /* 手动模式 */
	{
		setpoint->mode.z = modeDisable;
		setpoint->thrust = ctrlValLpf.thrust;
	}	
 	
	setpoint->attitude.roll = ctrlValLpf.roll;
	setpoint->attitude.pitch = ctrlValLpf.pitch;
	setpoint->attitude.yaw  = -ctrlValLpf.yaw;	/* 摇杆方向与 yaw 舵面相反 */

	/* 定高模式：右杆仍直接控制姿态；仅在松杆且光流有效时叠加小角度抗漂修正 */
	if (getCommanderCtrlMode() == 0x01 && commander.keyFlight && getOpDataState())
	{
		if (fabsf(setpoint->attitude.roll) <= 1.5f && fabsf(setpoint->attitude.pitch) <= 1.5f)
		{
			setpoint->attitude.pitch += constrainf(-state->velocity.x * 0.08f, -4.f, 4.f);
			setpoint->attitude.roll  += constrainf(-state->velocity.y * 0.08f, -4.f, 4.f);
		}
	}
	
	if(getOpDataState() && commander.ctrlMode == 0x03)	/* 光流数据可用，悬停模式 */ 
	{
		setpoint->attitude.yaw *= 0.5f;	/* 悬停模式限制 yaw 舵量 */

		bool yawActive = (fabsf(setpoint->attitude.yaw) > 3.0f);
		bool stickActive = (fabsf(setpoint->attitude.roll) > 1.5f ||
		                    fabsf(setpoint->attitude.pitch) > 1.5f);
		
		if (yawActive || stickActive)
		{
			/* 自转或打杆期间暂停定点，松杆后以当前位置重新作为锚点；
			   注意自转时仍保留右摇杆的平移速度，否则悬停模式下左右转机头就把前后左右屏蔽了 */
			isAdjustingPosXY = true;
			adjustPosXYTime = 0;
			errorPosX = 0.f;
			errorPosY = 0.f;
			setpoint->mode.x = modeVelocity;
			setpoint->mode.y = modeVelocity;
			if (stickActive)
			{
				setpoint->velocity.x = setpoint->attitude.pitch * 4.0f;
				setpoint->velocity.y = setpoint->attitude.roll * 4.0f;
			}
			else
			{
				setpoint->velocity.x = 0.f;
				setpoint->velocity.y = 0.f;
			}
		}
		else if(isAdjustingPosXY == true)
		{
			if(adjustPosXYTime++ > 100)
			{
				adjustPosXYTime = 0;
				isAdjustingPosXY = false;
			}		
			setpoint->mode.x = modeAbs;
			setpoint->mode.y = modeAbs;
			setpoint->position.x = state->position.x + errorPosX;	// 更新目标位置
			setpoint->position.y = state->position.y + errorPosY;	// 更新目标位置
		}
		else if(isAdjustingPosXY == false)	/* 位置误差 */
		{	
			errorPosX = setpoint->position.x - state->position.x;
			errorPosY = setpoint->position.y - state->position.y;
			errorPosX = constrainf(errorPosX, -30.0f, 30.0f);	/* 误差限幅，单位 cm */
			errorPosY = constrainf(errorPosY, -30.0f, 30.0f);	/* 误差限幅，单位 cm */
		}
	}
	else	/* 手动模式 */
	{
		setpoint->mode.x = modeDisable;
		setpoint->mode.y = modeDisable;		
	}
	
	setpoint->mode.roll = modeDisable;	
	setpoint->mode.pitch = modeDisable;	
	
	if(commander.flightMode)/* 无头模式 */
	{
		yawMode = CAREFREE;		
		rotateYawCarefree(setpoint, state);
	}		
	else	/* X 模式 */
	{
		yawMode = XMODE;
	}		
}

/* 获取并更新微调值 */
void getAndUpdateTrim(float* pitch, float* roll)
{
	*pitch = nowCache->tarVal[nowCache->activeSide].trimPitch;
	*roll = nowCache->tarVal[nowCache->activeSide].trimRoll;
}

void setCommanderCtrlMode(u8 set)
{
	commander.ctrlMode = (set & 0x03);
}
u8 getCommanderCtrlMode(void)
{
	return (commander.ctrlMode & 0x03);
}

u8 getCommanderFlightMode(void)
{
	return (yawMode & 0x01);
}

void setCommanderKeyFlight(bool set)
{
	commander.keyFlight = set;
	if(set == true)	/* 一键起飞，重置加速度极值 */
	{
		dbgKeyFlightSet++;
		keyLandByFailsafe = false;
		minAccZ = 0.f;
		maxAccZ = 0.f;
	}
}
bool getCommanderKeyFlight(void)
{
	return commander.keyFlight;
}

void setCommanderKeyland(bool set)
{
	if (set == true)
	{
		dbgKeyLandSet++;
		keyLandByFailsafe = false;	/* 手动按第二下：这是正常降落，不做链路恢复 */
	}
	commander.keyLand = set;
}
bool getCommanderKeyland(void)
{
	return commander.keyLand;
}

void setCommanderFlightmode(bool set)
{
	commander.flightMode = set;
}

void setCommanderEmerStop(bool set)
{
	commander.emerStop = set;
}


