#include "dji.h"
#include "can.h"
#include "memory.h"
#include "stdlib.h"
#include <string.h>

//4个底盘电机实例
CANinstance motor_fl, motor_fr, motor_bl, motor_br;
DJI_Motor_Measure_s motor_fl_measure, motor_fr_measure,
                    motor_bl_measure, motor_br_measure;

float current_fitter = 0.9f;

//按 CAN 句柄 + 接收 ID 找到对应的测量值结构体
static DJI_Motor_Measure_s *GetMeasureByRxId(CAN_HandleTypeDef *hcan, uint32_t rx_id)
{
    if (hcan == motor_fl.can_handle && rx_id == motor_fl.rx_id) return &motor_fl_measure;
    if (hcan == motor_fr.can_handle && rx_id == motor_fr.rx_id) return &motor_fr_measure;
    if (hcan == motor_bl.can_handle && rx_id == motor_bl.rx_id) return &motor_bl_measure;
    if (hcan == motor_br.can_handle && rx_id == motor_br.rx_id) return &motor_br_measure;
    return NULL;
}

//按 CAN 句柄 + 接收 ID 找到对应的实例（用于保存原始帧，便于调试）
static CANinstance *GetInstanceByRxId(CAN_HandleTypeDef *hcan, uint32_t rx_id)
{
    if (hcan == motor_fl.can_handle && rx_id == motor_fl.rx_id) return &motor_fl;
    if (hcan == motor_fr.can_handle && rx_id == motor_fr.rx_id) return &motor_fr;
    if (hcan == motor_bl.can_handle && rx_id == motor_bl.rx_id) return &motor_bl;
    if (hcan == motor_br.can_handle && rx_id == motor_br.rx_id) return &motor_br;
    return NULL;
}

//解析一帧电机反馈数据，更新到测量值结构体 
static void MotorMeasureUpdate(DJI_Motor_Measure_s *m, const uint8_t *buff)
{
    m->last_ecd = m->ecd;

    /* 原始数据解析 */
    m->ecd          = (uint16_t)(buff[0] << 8 | buff[1]);
    m->speed_rpm    = (int16_t) (buff[2] << 8 | buff[3]);
    m->real_current = (int16_t) (buff[4] << 8 | buff[5]);
    m->temperature  = (uint8_t) buff[6];

    /* 单圈角度 */
    m->angle_single_round = (360.0f / 8192.0f) * (float)m->ecd;

    /* 角速度（一阶低通，单位：度/秒） */
    m->speed_aps = (1.0f - 0.85f) * m->speed_aps
                 + 0.85f * (360.0f / 60.0f) * (float)m->speed_rpm;

    /* 实际电流（一阶低通） */
    m->real_current_handle = (1.0f - current_fitter) * m->real_current_handle
                 + current_fitter * (float)m->real_current;

    /* 多圈角度：假设两次采样间转角 < 180° */
    if (m->ecd - m->last_ecd > 4096) {
        m->total_round--;
    } else if (m->ecd - m->last_ecd < -4096) {
        m->total_round++;
    }
    m->total_angle = m->total_round * 360 + m->angle_single_round;
}

static void CANFIFOxCallback(CAN_HandleTypeDef *_hcan, uint32_t fifox)
{
    static CAN_RxHeaderTypeDef rxconf;
    uint8_t can_rx_buff[8];

    while (HAL_CAN_GetRxFifoFillLevel(_hcan, fifox))
    {
        HAL_CAN_GetRxMessage(_hcan, fifox, &rxconf, can_rx_buff);

        DJI_Motor_Measure_s *m = GetMeasureByRxId(_hcan, rxconf.StdId);
        if (m == NULL) {
            continue;   /* 不是底盘电机的帧，跳过 */
        }

        CANinstance *inst = GetInstanceByRxId(_hcan, rxconf.StdId);
        if (inst != NULL) {
            inst->rx_len = rxconf.DLC;
            memcpy(inst->rx_buff, can_rx_buff, rxconf.DLC);
        }

        MotorMeasureUpdate(m, can_rx_buff);

        /* 用 continue 而非 return：同一 FIFO 中可能同时有 4 个电机帧 */
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO1);
}

/* 为单个电机配置过滤器（每个电机占一个 FilterBank） */
static void MotorFilterInit(CANinstance *motor)
{
    static uint8_t can1_filter_idx = 0, can2_filter_idx = 14;

    CAN_FilterTypeDef f = {0};
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.SlaveStartFilterBank = 14;
    f.FilterIdHigh         = (motor->rx_id << 5) & 0xFFFF;
    f.FilterIdLow          = 0;
    f.FilterMaskIdHigh     = (0x7FF << 5) & 0xFFFF;
    f.FilterMaskIdLow      = 0;
    f.FilterBank           = (motor->can_handle == &hcan1)
                             ? (can1_filter_idx++)
                             : (can2_filter_idx++);
    f.FilterActivation     = CAN_FILTER_ENABLE;

    if (HAL_CAN_ConfigFilter(motor->can_handle, &f) != HAL_OK) {
        Error_Handler();
    }
}

/* 初始化单个电机实例的基本参数 */
static void MotorInstanceInit(CANinstance *motor, CAN_HandleTypeDef *hcan,
                              uint32_t tx_id, uint32_t rx_id)
{
    motor->can_handle  = hcan;
    motor->tx_id       = tx_id;
    motor->rx_id       = rx_id;
  
    motor->txconf.StdId = tx_id;
    motor->txconf.IDE   = CAN_ID_STD; 
    motor->txconf.RTR   = CAN_RTR_DATA;
    motor->txconf.DLC   = 8;
}

void MotorInit(void)
{
    /* 4 个底盘电机共用 CAN1、共用发送帧 0x200，反馈 ID 分别为 0x201~0x204 */
    MotorInstanceInit(&motor_fl, &hcan1, 0x200, 0x201);
    MotorInstanceInit(&motor_fr, &hcan1, 0x200, 0x202);
    MotorInstanceInit(&motor_bl, &hcan1, 0x200, 0x203);
    MotorInstanceInit(&motor_br, &hcan1, 0x200, 0x204); 

    /* 每个电机占一个过滤器 Bank */
    MotorFilterInit(&motor_fl);
    MotorFilterInit(&motor_fr);
    MotorFilterInit(&motor_bl);
    MotorFilterInit(&motor_br);

    /* 启动 CAN1 并开启接收中断 */
    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        Error_Handler();
    }
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);

    /* CAN2 也启动接收（若没有挂设备不影响；与原工程保持一致） */
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
}

/* 底盘电流下发：current[0..3] 顺序 FL / FR / BL / BR，对应 0x200 帧中 1~4 号电调 */
void ChassisCurrentSend(const int16_t current[4])
{
    /* 邮箱满时放弃本周期发送，1 ms 后下一周期会继续尝试 */
    if (HAL_CAN_GetTxMailboxesFreeLevel(motor_fl.can_handle) == 0) {
        return;
    }

    motor_fl.tx_buff[0] = (uint8_t)(current[0] >> 8);
    motor_fl.tx_buff[1] = (uint8_t)(current[0] & 0xFF);
    motor_fl.tx_buff[2] = (uint8_t)(current[1] >> 8);
    motor_fl.tx_buff[3] = (uint8_t)(current[1] & 0xFF);
    motor_fl.tx_buff[4] = (uint8_t)(current[2] >> 8);
    motor_fl.tx_buff[5] = (uint8_t)(current[2] & 0xFF);
    motor_fl.tx_buff[6] = (uint8_t)(current[3] >> 8);
    motor_fl.tx_buff[7] = (uint8_t)(current[3] & 0xFF);

    HAL_CAN_AddTxMessage(motor_fl.can_handle, &motor_fl.txconf,
                         motor_fl.tx_buff, &motor_fl.tx_mailbox);
}

/* 单电机调试接口：只驱动 FL，其余为 0 */
void MotorCurrentSend(int16_t current)
{
    int16_t cmd[4] = { current, 0, 0, 0 };
    ChassisCurrentSend(cmd);
}