/**
  ******************************************************************************
  * @file    vofa.c
  * @brief   VOFA+ JustFloat 数据发送实现。
  ******************************************************************************
  */

#include "vofa.h"

#include "usart.h"

#include <string.h>

Vofa_Send_Typedef VofaSend;

void Vofa_Data_Write(int data_ch, float data)
{
    if ((data_ch >= 0) && (data_ch < DATA_NUM))
    {
        VofaSend.Row_float_Data[data_ch] = data;
    }
}

HAL_StatusTypeDef Vofa_Data_Send(void)
{
    /* 小端机器上 float 数组可以直接按字节发送 */
    memcpy(VofaSend.Send_Data, VofaSend.Row_float_Data, DATA_NUM * 4U);

    /* JustFloat 帧尾 */
    VofaSend.Send_Data[DATA_LEN - 4] = 0x00U;
    VofaSend.Send_Data[DATA_LEN - 3] = 0x00U;
    VofaSend.Send_Data[DATA_LEN - 2] = 0x80U;
    VofaSend.Send_Data[DATA_LEN - 1] = 0x7FU;

    /* 上一帧还没发完就丢弃本帧，避免 HAL_BUSY 刷屏 */
    if (huart1.gState != HAL_UART_STATE_READY)
    {
        return HAL_BUSY;
    }

    return HAL_UART_Transmit_IT(&huart1, VofaSend.Send_Data, DATA_LEN);
}

void Vofa_Test(void)
{
    for (int i = 0; i < DATA_NUM; i++)
    {
        VofaSend.Row_float_Data[i] = 1.0f + (float)i + (float)i * 0.1f;
    }
    (void)Vofa_Data_Send();
}
