#include "remote_control.h"
#include "dji.h"
#include "pid.h"
#include "main.h"
#include "tim.h"
#include "motor_control.h"

#define CHASSIS_VX_MAX      2000.0f   /* 前进/后退最大速度，度/秒 */
#define CHASSIS_VY_MAX      2000.0f   /* 左移/右移最大速度，度/秒 */
#define CHASSIS_WZ_MAX      2000.0f   /* 旋转最大角速度，度/秒 */
#define CHASSIS_WHEEL_MAX   3000.0f   /* 单个轮速目标限幅，度/秒 */
#define CHASSIS_CURRENT_MAX 8000      /* 单个电机电流限幅（< 10000） */

/* 轮子方向修正：物理方向与公式不一致时在此取反
 * 顺序固定为 FL / FR / BL / BR，与 dji.c 中的 ChassisCurrentSend 保持一致
 */
static const int8_t wheel_dir[4] = { 1, 1, 1, 1 };

/* 4 个轮速环 PID */
static PIDInstance wheel_speed_pid[4];

/* 急停状态：便于外部调试观察 */
static uint8_t chassis_is_stopped = 1;

void MotorControlInit(void)
{
    PID_Init_Config_s wheel_pid_config = {
        .Kp            = 1.4f,
        .Ki            = 10.0f,
        .Kd            = 0.0f,
        .MaxOut        = 8000.0f,
        .IntegralLimit = 3000.0f,
    };

    for (int i = 0; i < 4; i++) {
        PIDInit(&wheel_speed_pid[i], &wheel_pid_config, 0.001f);  /* 1 ms */
    }

    HAL_TIM_Base_Start_IT(&htim6);  /* 1 ms 控制周期 */
}

/* 底盘控制任务，TIM6 每 1 ms 调用一次 */
void MotorControlTask(void)
{
    /* ===== 1. 急停优先：SWA <= 0 时立刻停电机并清 PID ===== */
    if (rc_data.SWA <= 0) {
        int16_t zero[4] = { 0, 0, 0, 0 };
        ChassisCurrentSend(zero);
        for (int i = 0; i < 4; i++) {
            PIDClear(&wheel_speed_pid[i]);
        }
        chassis_is_stopped = 1;
        return;
    }
    chassis_is_stopped = 0;

    //遥控器 —>车体速度指令 
    //rocker_l1 : 左竖直    → Vx（前进/后退）
    //rocker_l_ : 左水平    → Vy（左移/右移）
    //rocker_r_ : 右水平    → ωz（旋转）
    float vx_ref = (float)rc_data.rocker_l1 / 784.0f * CHASSIS_VX_MAX;
    float vy_ref = (float)rc_data.rocker_l_ / 784.0f * CHASSIS_VY_MAX;
    float wz_ref = (float)rc_data.rocker_r_ / 784.0f * CHASSIS_WZ_MAX;

  
    float wheel_ref[4];
    wheel_ref[0] = vx_ref - vy_ref - wz_ref;   //FL 
    wheel_ref[1] = vx_ref + vy_ref + wz_ref;   //FR 
    wheel_ref[2] = vx_ref + vy_ref - wz_ref;   // BL 
    wheel_ref[3] = vx_ref - vy_ref + wz_ref;   // BR 

    //方向修正 + 目标限幅 
    for (int i = 0; i < 4; i++) {
        wheel_ref[i] *= wheel_dir[i];
        if (wheel_ref[i] >  CHASSIS_WHEEL_MAX) wheel_ref[i] =  CHASSIS_WHEEL_MAX;
        if (wheel_ref[i] < -CHASSIS_WHEEL_MAX) wheel_ref[i] = -CHASSIS_WHEEL_MAX;
    }

    //个轮速环 -> 4 路电流指令
    float wheel_measure[4];
    wheel_measure[0] = motor_fl_measure.speed_aps;
    wheel_measure[1] = motor_fr_measure.speed_aps;
    wheel_measure[2] = motor_bl_measure.speed_aps;
    wheel_measure[3] = motor_br_measure.speed_aps;

    int16_t current_cmd[4];
    for (int i = 0; i < 4; i++) {
        float out = PIDCalculate(&wheel_speed_pid[i], wheel_measure[i], wheel_ref[i]);
        if (out >  CHASSIS_CURRENT_MAX) out =  CHASSIS_CURRENT_MAX;
        if (out < -CHASSIS_CURRENT_MAX) out = -CHASSIS_CURRENT_MAX;
        current_cmd[i] = (int16_t)out;
    }

    //一帧 0x200 同时下发 4 个电机
    ChassisCurrentSend(current_cmd);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        MotorControlTask();
    }
}

// 供外部调试查询急停状态 
uint8_t ChassisIsStopped(void)
{
    return chassis_is_stopped;
}