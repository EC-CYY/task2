#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "main.h"

void MotorControlInit(void);
void MotorControlTask(void);

// 急停状态查询：1 = 急停中，0 = 正常运行
uint8_t ChassisIsStopped(void);

#endif // MOTOR_CONTROL_H