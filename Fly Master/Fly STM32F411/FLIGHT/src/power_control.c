#include "power_control.h"
#include "motors.h"

/********************************************************************************	 
 
 * 功率输出控制代码	
 * 
 
********************************************************************************/

static bool motorSetEnable = false;
static motorPWM_t motorPWM;
static motorPWM_t motorPWMSet={0, 0, 0, 0};

/* 低油门混控保护：
  总油门低于 5000（约 7.6%）时四电机一起停，避免落地后个别电机还在转；
  总油门高于 5000 时，如果姿态修正把某个电机压到 0 以下，就按比例缩小
  roll/pitch/yaw 修正量，保持总油门不变，避免出现“两停两转”。*/
#define MOTOR_STOP_THRUST   5000.0f
#define MOTOR_MIN_RUN       1000.0f


void powerControlInit(void)
{
	motorsInit();
}

bool powerControlTest(void)
{
	bool pass = true;

	pass &= motorsTest();

	return pass;
}

u16 limitThrust(int value)
{
	if(value > UINT16_MAX)
	{
		value = UINT16_MAX;
	}
	else if(value < 0)
	{
		value = 0;
	}

	return (u16)value;
}

void powerControl(control_t *control)	/*功率输出控制*/
{
	/* 用 float 做混控，先判断是否会压到 0，再决定是否缩小姿态修正 */
	float r = control->roll / 2.0f;
	float p = control->pitch / 2.0f;
	float y = control->yaw;
	float t = control->thrust;
	float m1, m2, m3, m4;
	float minv, maxv, k, k2;

	m1 = t - r - p - y;
	m2 = t - r + p + y;
	m3 = t + r + p - y;
	m4 = t + r - p + y;

	minv = m1;
	if (m2 < minv) minv = m2;
	if (m3 < minv) minv = m3;
	if (m4 < minv) minv = m4;
	maxv = m1;
	if (m2 > maxv) maxv = m2;
	if (m3 > maxv) maxv = m3;
	if (m4 > maxv) maxv = m4;

	k = 1.0f;
	if (minv < 0.0f && t > 0.0f)
	{
		k = t / (t - minv);		/* 把最低电机抬到 0 */
	}
	if (maxv > 65535.0f && t < 65535.0f)
	{
		k2 = (65535.0f - t) / (maxv - t);	/* 同时防止最高电机超上限 */
		if (k2 < k) k = k2;
	}
	if (k < 0.0f) k = 0.0f;

	if (k < 1.0f)
	{
		r *= k;
		p *= k;
		y *= k;
		m1 = t - r - p - y;
		m2 = t - r + p + y;
		m3 = t + r + p - y;
		m4 = t + r - p + y;
	}

	if (t < MOTOR_STOP_THRUST)
	{
		/* 总油门很低：四电机一起停，避免只剩两个电机转 */
		m1 = m2 = m3 = m4 = 0.0f;
	}
	else
	{
		/* 低油门时给一个最小运转值，避免混控后仍有电机刚好为 0 */
		minv = m1;
		if (m2 < minv) minv = m2;
		if (m3 < minv) minv = m3;
		if (m4 < minv) minv = m4;
		if (minv < MOTOR_MIN_RUN)
		{
			float shift = MOTOR_MIN_RUN - minv;
			maxv = m1;
			if (m2 > maxv) maxv = m2;
			if (m3 > maxv) maxv = m3;
			if (m4 > maxv) maxv = m4;
			if (maxv + shift > 65535.0f) shift = 65535.0f - maxv;
			if (shift > 0.0f)
			{
				m1 += shift;
				m2 += shift;
				m3 += shift;
				m4 += shift;
			}
		}
	}

	if (motorSetEnable)
	{
		motorPWM = motorPWMSet;
	}
	else
	{
		motorPWM.m1 = limitThrust((int)m1);
		motorPWM.m2 = limitThrust((int)m2);
		motorPWM.m3 = limitThrust((int)m3);
		motorPWM.m4 = limitThrust((int)m4);
	}

	motorsSetRatio(MOTOR_M1, motorPWM.m1);	/*控制电机输出百分比*/
	motorsSetRatio(MOTOR_M2, motorPWM.m2);
	motorsSetRatio(MOTOR_M3, motorPWM.m3);
	motorsSetRatio(MOTOR_M4, motorPWM.m4);
}

void getMotorPWM(motorPWM_t* get)
{
	*get = motorPWM;
}

void setMotorPWM(bool enable, u32 m1_set, u32 m2_set, u32 m3_set, u32 m4_set)
{
	motorSetEnable = enable;
	motorPWMSet.m1 = m1_set;
	motorPWMSet.m2 = m2_set;
	motorPWMSet.m3 = m3_set;	
	motorPWMSet.m4 = m4_set;
}
