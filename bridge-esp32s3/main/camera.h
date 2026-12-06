#pragma once

#include <stdbool.h>

/* OV5640 摄像头推流控制（飞控端）
 * 由遥控器的 CAM_START/CAM_STOP 命令控制，JPEG 帧通过 wifi.c 发送。 */
void Camera_Init(void);
void Camera_Start(void);
void Camera_Stop(void);
bool Camera_IsActive(void);
