/**
  ******************************************************************************
  * @file    bmi088_port.h
  * @brief   BMI088 驱动与具体平台之间的接口（移植层）。
  *
  * 驱动本身（bmi088.c）不包含任何 HAL / 芯片头文件，只依赖本文件给出的 4 个
  * 回调。换 MCU、换 SPI、换引脚时，只需要重新实现一个 bmi088_port_t。
  * 本工程已经在 bmi088_port_stm32.c 中给出 STM32 HAL 实现，可直接参考。
  ******************************************************************************
  */

#ifndef __BMI088_PORT_H
#define __BMI088_PORT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
  * @brief 底层平台操作集合。
  *
  * 回调约定：
  *  - cs_acc / cs_gyro : level = 1 释放片选（高电平），level = 0 选中片选（低电平）。
  *  - spi_transfer     : 阻塞式全双工收发 len 字节，成功返回 0，失败返回负数。
  *                       调用前后片选由驱动控制，本回调内部不要再操作片选。
  *  - delay_ms         : 毫秒级延时（初始化阶段的复位/配置等待）。
  *  - init             : 可选，可为 NULL。在第一次访问传感器前调用，用于把
  *                       CS 引脚配置成推挽输出并置高（CubeMX 已配置时可留空）。
  */
typedef struct bmi088_port
{
    void    (*cs_acc)(uint8_t level);
    void    (*cs_gyro)(uint8_t level);
    int32_t (*spi_transfer)(uint8_t *tx, uint8_t *rx, uint16_t len);
    void    (*delay_ms)(uint32_t ms);
    void    (*init)(void);
} bmi088_port_t;

/** 本工程提供的 STM32 HAL 实现（SPI1 + PA4/PB0 片选） */
extern const bmi088_port_t bmi088_port_stm32;

#ifdef __cplusplus
}
#endif

#endif /* __BMI088_PORT_H */
