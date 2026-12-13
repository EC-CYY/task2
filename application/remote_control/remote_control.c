#include "remote_control.h"
#include "usart.h"

RC_ctrl_t rc_data;                  // 遥控器数据,初始化时返回

uint8_t buf[256];
int16_t CH[16];
uint8_t start_byte;
uint8_t flag_byte;
uint8_t stop_byte;

void RemoteControlInit(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, buf, 25);
    __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart == &huart3)
    {
        start_byte = buf[0];

        CH[ 0] = (((int16_t)buf[ 1] >> 0 | ((int16_t)buf[ 2] << 8 )) & 0x07FF)  - 1024;
        CH[ 1] = (((int16_t)buf[ 2] >> 3 | ((int16_t)buf[ 3] << 5 )) & 0x07FF)  - 1024;
        CH[ 2] = (((int16_t)buf[ 3] >> 6 | ((int16_t)buf[ 4] << 2 ) | (int16_t)buf[ 5] << 10 ) & 0x07FF) - 1024;
        CH[ 3] = (((int16_t)buf[ 5] >> 1 | ((int16_t)buf[ 6] << 7 )) & 0x07FF)  - 1024;
        CH[ 4] = (((int16_t)buf[ 6] >> 4 | ((int16_t)buf[ 7] << 4 )) & 0x07FF)  - 1024;
        CH[ 5] = (((int16_t)buf[ 7] >> 7 | ((int16_t)buf[ 8] << 1 ) | (int16_t)buf[ 9] <<  9 ) & 0x07FF) - 1024;
        CH[ 6] = (((int16_t)buf[ 9] >> 2 | ((int16_t)buf[10] << 6 )) & 0x07FF)  - 1024;
        CH[ 7] = (((int16_t)buf[10] >> 5 | ((int16_t)buf[11] << 3 )) & 0x07FF)  - 1024;

        CH[ 8] = (((int16_t)buf[12] << 0 | ((int16_t)buf[13] << 8 )) & 0x07FF)  - 1024;
        CH[ 9] = (((int16_t)buf[13] >> 3 | ((int16_t)buf[14] << 5 )) & 0x07FF)  - 1024;
        CH[10] = (((int16_t)buf[14] >> 6 | ((int16_t)buf[15] << 2 ) | (int16_t)buf[16] << 10 ) & 0x07FF) - 1024;
        CH[11] = (((int16_t)buf[16] >> 1 | ((int16_t)buf[17] << 7 )) & 0x07FF)  - 1024;
        CH[12] = (((int16_t)buf[17] >> 4 | ((int16_t)buf[18] << 4 )) & 0x07FF)  - 1024;
        CH[13] = (((int16_t)buf[18] >> 7 | ((int16_t)buf[19] << 1 ) | (int16_t)buf[20] <<  9 ) & 0x07FF) - 1024;
        CH[14] = (((int16_t)buf[20] >> 2 | ((int16_t)buf[21] << 6 )) & 0x07FF)  - 1024;
        CH[15] = (((int16_t)buf[21] >> 5 | ((int16_t)buf[22] << 3 )) & 0x07FF)  - 1024;

        flag_byte = buf[23];
        stop_byte = buf[24];

        rc_data.rocker_r_  = CH[0];                 // 右水平
        rc_data.rocker_r1  = CH[1];                 // 右竖直
        rc_data.rocker_l1  = CH[2];                 // 左竖直
        rc_data.rocker_l_  = CH[3];                 // 左水平
        rc_data.SWA        = CH[4];                 // 开关A
        rc_data.SWB        = CH[5];                 // 开关B
        rc_data.SWC        = CH[6];                 // 开关C
        rc_data.SWD        = CH[7];                 // 开关D
        rc_data.VRA        = CH[8];                 // 旋钮A
        rc_data.VRB        = CH[9];                 // 旋钮B
        rc_data.error_protect = (flag_byte >> 3) & 0x01; // 故障保护激活位
        rc_data.byte_lose     = (flag_byte >> 2) & 0x01; // 真丢失标志位

        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, buf, 25);
        __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if(huart == &huart3)
    {
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, buf, 25);
        __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    }
}