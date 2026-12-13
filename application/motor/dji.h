#ifndef DJI_H
#define DJI_H

#include "main.h"

/* 电机的信息 */
typedef struct _
{
    CAN_HandleTypeDef *can_handle; // can句柄
    CAN_TxHeaderTypeDef txconf;    // CAN报文发送配置
    uint32_t tx_id;                // 发送id
    uint32_t tx_mailbox;           // CAN消息填入的邮箱号
    uint8_t tx_buff[8];            // 发送缓存,发送消息长度可以通过CANSetDLC()设定,最大为8
    uint8_t rx_buff[8];            // 接收缓存,最大消息长度为8
    uint32_t rx_id;                // 接收id
    uint8_t rx_len;                // 接收长度,可能为0-8
} CANinstance;

/* DJI电机CAN反馈信息 */
typedef struct
{
    // 原始数据
    uint16_t ecd;                  // 0-8191,刻度总共有8192格
    int16_t speed_rpm;             // 转速,单位为rpm
    int16_t real_current;          // 实际电流
    uint8_t temperature;           // 温度 Celsius

    // 处理后的数据
    int16_t real_current_handle;   // 处理后的电流
    float speed_aps;               // 角速度,单位为:度/秒
    uint16_t last_ecd;             // 上一次读取的编码器值
    float angle_single_round;      // 单圈角度
    float total_angle;             // 总角度,注意方向
    int32_t total_round;           // 总圈数,注意方向

} DJI_Motor_Measure_s;

/* 底盘 4 个电机：FL(左前) / FR(右前) / BL(左后) / BR(右后) */
extern CANinstance motor_fl, motor_fr, motor_bl, motor_br;
extern DJI_Motor_Measure_s motor_fl_measure, motor_fr_measure,
                            motor_bl_measure, motor_br_measure;

void MotorInit(void);

/* 底盘电流下发：current[0..3] 顺序 FL / FR / BL / BR，对应 0x200 帧中 1~4 号电调 */
void ChassisCurrentSend(const int16_t current[4]);

/* 单电机调试接口：只驱动 FL，其余置 0 */
void MotorCurrentSend(int16_t current);

#endif // DJI_H