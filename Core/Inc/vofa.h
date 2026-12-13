/**
  ******************************************************************************
  * @file    vofa.h
  * @brief   VOFA+ JustFloat 数据发送（移植自 NJOSENS_MORTOR_C8T6 工程）。
  *
  * 上位机设置：VOFA+ -> 数据格式选 “JustFloat”，波特率 460800。
  * 帧格式：N 个 float（小端） + 0x00 0x00 0x80 0x7F 帧尾。
  ******************************************************************************
  */

#ifndef __VOFA_H
#define __VOFA_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* 发送通道数：按需要修改（本工程用到 15 路） */
#ifndef DATA_NUM
#define DATA_NUM  15
#endif

#define DATA_LEN  (DATA_NUM * 4 + 4)

typedef struct
{
    float   Row_float_Data[DATA_NUM];
    uint8_t Send_Data[DATA_LEN];
} Vofa_Send_Typedef;

extern Vofa_Send_Typedef VofaSend;

/** 写一个通道的数据（通道号 0 ~ DATA_NUM-1） */
void Vofa_Data_Write(int data_ch, float data);

/** 启动一次中断发送，成功返回 HAL_OK；串口忙时返回 HAL_BUSY（本帧丢弃） */
HAL_StatusTypeDef Vofa_Data_Send(void);

/** 填充一组测试数据，用于确认上位机链路是否正常 */
void Vofa_Test(void);

#ifdef __cplusplus
}
#endif

#endif /* __VOFA_H */

