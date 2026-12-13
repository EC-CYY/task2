#ifndef _REMOTE_CONTROL_H_
#define _REMOTE_CONTROL_H_

#include "main.h"

typedef struct
{
    int16_t rocker_l_; // 左水平
    int16_t rocker_l1; // 左竖直
    int16_t rocker_r_; // 右水平
    int16_t rocker_r1; // 右竖直

    int16_t SWA;       // 开关A
    int16_t SWB;       // 开关B
    int16_t SWC;       // 开关C
    int16_t SWD;       // 开关D

    int16_t VRA;       // 旋钮A
    int16_t VRB;       // 旋钮B

    uint8_t error_protect; //故障保护激活位
    uint8_t byte_lose;     //真丢失标志位
} RC_ctrl_t;

extern RC_ctrl_t rc_data;                  // 遥控器数据,初始化时返回

void RemoteControlInit(void);

#endif // _REMOTE_CONTROL_H_