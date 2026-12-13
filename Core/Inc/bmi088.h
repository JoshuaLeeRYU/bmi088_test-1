/**
  ******************************************************************************
  * @file    bmi088.h
  * @brief   Bosch BMI088 六轴 IMU 驱动（SPI，轮询读取，与 MCU 无关）。
  *
  * 组成：
  *   1. 加速度计（BMI088 内部 ACC 部分，独立片选）
  *   2. 陀螺仪  （BMI088 内部 GYRO 部分，独立片选）
  *
  * 读时序要点（已在驱动内部处理）：
  *   - 加速度计 SPI 读：地址字节之后有 1 个 dummy 字节，真正的数据从第 3 个
  *     字节开始；陀螺仪读没有 dummy 字节。
  *   - 上电后加速度计处于 I2C 模式，必须先做一次“空读”让它切到 SPI 模式。
  *
  * 输出单位（已换算为国际单位制）：
  *   - 加速度：m/s^2，静止水平放置时 Z 轴约 +9.80665
  *   - 角速度：rad/s
  *   - 温度  ：摄氏度
  *
  * 移植：只需要提供 bmi088_port_t 的 4 个回调（见 bmi088_port.h）。
  ******************************************************************************
  */

#ifndef __BMI088_H
#define __BMI088_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "bmi088_port.h"

/* ============================ 芯片 ID ============================ */
#define BMI088_ACC_CHIP_ID_VALUE     0x1EU
#define BMI088_GYRO_CHIP_ID_VALUE    0x0FU

/* ========================= 加速度计寄存器 ======================== */
#define BMI088_ACC_CHIP_ID           0x00U
#define BMI088_ACC_X_LSB             0x12U
#define BMI088_ACC_TEMP_MSB          0x22U
#define BMI088_ACC_TEMP_LSB          0x23U
#define BMI088_ACC_CONF              0x40U
#define BMI088_ACC_RANGE             0x41U
#define BMI088_ACC_PWR_CONF          0x7CU
#define BMI088_ACC_PWR_CTRL          0x7DU
#define BMI088_ACC_SOFTRESET         0x7EU

/* ========================== 陀螺仪寄存器 ========================= */
#define BMI088_GYRO_CHIP_ID          0x00U
#define BMI088_GYRO_X_LSB            0x02U
#define BMI088_GYRO_RANGE            0x0FU
#define BMI088_GYRO_BANDWIDTH        0x10U
#define BMI088_GYRO_LPM1             0x11U
#define BMI088_GYRO_SOFTRESET        0x14U

/* ============================ 配置常量 =========================== */
#define BMI088_SOFT_RESET_CMD        0xB6U

/* 加速度计量程（写 ACC_RANGE） */
#define BMI088_ACC_RANGE_3G          0x00U
#define BMI088_ACC_RANGE_6G          0x01U
#define BMI088_ACC_RANGE_12G         0x02U
#define BMI088_ACC_RANGE_24G         0x03U

/* 加速度计输出数据率（ACC_CONF 低 4 位） */
#define BMI088_ACC_ODR_12P5HZ        0x05U
#define BMI088_ACC_ODR_25HZ          0x06U
#define BMI088_ACC_ODR_50HZ          0x07U
#define BMI088_ACC_ODR_100HZ         0x08U
#define BMI088_ACC_ODR_200HZ         0x09U
#define BMI088_ACC_ODR_400HZ         0x0AU
#define BMI088_ACC_ODR_800HZ         0x0BU
#define BMI088_ACC_ODR_1600HZ        0x0CU

/* 加速度计带宽（ACC_CONF 高 4 位） */
#define BMI088_ACC_BW_OSR4           0x08U   /* 4 倍过采样，噪声最低 */
#define BMI088_ACC_BW_OSR2           0x09U   /* 2 倍过采样 */
#define BMI088_ACC_BW_NORMAL         0x0AU   /* 正常带宽 = ODR/2 */

/* 由 ODR 与带宽拼出 ACC_CONF 寄存器值，例如 800Hz + 正常带宽 = 0xAB */
#define BMI088_ACC_CONF_VALUE(odr, bw) \
    ((uint8_t)((((uint8_t)(bw) & 0x0FU) << 4) | ((uint8_t)(odr) & 0x0FU)))

/* 陀螺仪量程（写 GYRO_RANGE） */
#define BMI088_GYRO_RANGE_2000DPS    0x00U
#define BMI088_GYRO_RANGE_1000DPS    0x01U
#define BMI088_GYRO_RANGE_500DPS     0x02U
#define BMI088_GYRO_RANGE_250DPS     0x03U
#define BMI088_GYRO_RANGE_125DPS     0x04U

/* 陀螺仪带宽/输出数据率（写 GYRO_BANDWIDTH），名字为 “带宽_ODR” */
#define BMI088_GYRO_BW_532_2000      0x00U
#define BMI088_GYRO_BW_230_2000      0x01U
#define BMI088_GYRO_BW_116_1000      0x02U
#define BMI088_GYRO_BW_47_400        0x03U
#define BMI088_GYRO_BW_23_200        0x04U
#define BMI088_GYRO_BW_12_100        0x05U
#define BMI088_GYRO_BW_64_200        0x06U
#define BMI088_GYRO_BW_32_100        0x07U

/* ============================ 返回码 ============================= */
typedef enum
{
    BMI088_OK           =  0,   /* 成功 */
    BMI088_ERR_PARAM    = -1,   /* 入参为空 / 配置非法 */
    BMI088_ERR_ACC_ID   = -2,   /* 加速度计 ID 不正确（接线/供电/SPI 模式） */
    BMI088_ERR_GYRO_ID  = -3,   /* 陀螺仪 ID 不正确 */
    BMI088_ERR_SPI      = -4    /* SPI 传输失败 */
} bmi088_status_t;

/* ============================ 数据结构 =========================== */

/** 安装方向：传感器轴 mount_axis[i] 的读数（乘 mount_sign[i]）作为机体轴 i。
  * 默认 {0,1,2} / {+1,+1,+1}。若 IMU 在车上旋转安装，改这里即可补偿，
  * 不需要在应用层再转一次。注意 mount_axis 必须是右手系的合法置换。 */
typedef struct
{
    uint8_t acc_range;      /* BMI088_ACC_RANGE_xxx */
    uint8_t acc_odr;        /* BMI088_ACC_ODR_xxx */
    uint8_t acc_bw;         /* BMI088_ACC_BW_xxx */
    uint8_t gyro_range;     /* BMI088_GYRO_RANGE_xxx */
    uint8_t gyro_bw;        /* BMI088_GYRO_BW_xxx */
    uint8_t mount_axis[3];
    int8_t  mount_sign[3];
} bmi088_config_t;

/** 默认配置：±6g / 800Hz，±1000dps / 116Hz@1000Hz，正向安装。
  * 这些都是“够用且通用”的值，智能车可直接使用。 */
#define BMI088_CONFIG_DEFAULT                                                   \
    {                                                                           \
        BMI088_ACC_RANGE_6G, BMI088_ACC_ODR_800HZ, BMI088_ACC_BW_NORMAL,        \
        BMI088_GYRO_RANGE_1000DPS, BMI088_GYRO_BW_116_1000,                     \
        { 0U, 1U, 2U }, { 1, 1, 1 }                                             \
    }

/** 一次采样结果（物理量已按安装方向转换到机体坐标系） */
typedef struct
{
    int16_t acc_raw[3];     /* 加速度计原始 LSB（传感器坐标系，未旋转） */
    int16_t gyro_raw[3];    /* 陀螺仪原始 LSB（传感器坐标系，未旋转） */
    float   acc[3];         /* m/s^2，机体系 */
    float   gyro[3];        /* rad/s，机体系 */
    float   temp;           /* 摄氏度 */
} bmi088_data_t;

/** 驱动对象，由调用者静态分配，避免动态内存 */
typedef struct
{
    const bmi088_port_t *port;
    bmi088_config_t      cfg;
    float acc_lsb_per_g;    /* 每 g 对应的 LSB 数 */
    float gyro_lsb_per_dps; /* 每 dps 对应的 LSB 数 */
    float acc_scale;        /* m/s^2 / LSB */
    float gyro_scale;       /* rad/s / LSB */
    int32_t status;         /* 最近一次操作的返回码 */
} bmi088_t;

/* ============================ 对外接口 =========================== */

/**
  * @brief  初始化 BMI088（软复位 + 量程/带宽/ODR 配置 + 自检 ID）。
  * @param  dev  驱动对象
  * @param  port 平台回调，例如 &bmi088_port_stm32
  * @param  cfg  配置，传 NULL 使用 BMI088_CONFIG_DEFAULT
  * @retval BMI088_OK 成功，其它见 bmi088_status_t
  * @note   内部有约 150ms 的阻塞延时（传感器上电/复位/配置等待）。
  */
int32_t BMI088_Init(bmi088_t *dev, const bmi088_port_t *port, const bmi088_config_t *cfg);

/**
  * @brief  读取一帧数据并换算成物理量（阻塞，约 20us @ 9MHz SPI）。
  * @param  dev  驱动对象
  * @param  data 输出
  * @retval BMI088_OK / BMI088_ERR_SPI
  */
int32_t BMI088_Read(bmi088_t *dev, bmi088_data_t *data);

/**
  * @brief  读两颗芯片的 ID，用于排查接线（正常为 0x1E / 0x0F）。
  */
int32_t BMI088_GetChipId(bmi088_t *dev, uint8_t *acc_id, uint8_t *gyro_id);

#ifdef __cplusplus
}
#endif

#endif /* __BMI088_H */
