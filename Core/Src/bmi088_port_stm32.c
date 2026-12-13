/**
  ******************************************************************************
  * @file    bmi088_port_stm32.c
  * @brief   BMI088 移植层：STM32F1 HAL + SPI1 + PA4/PB0 片选。
  *
  * 换板子/换 MCU 时只改本文件：
  *   - 修改下面的 SPI 句柄与片选引脚（或直接改成别的总线实现）
  *   - 保持 bmi088_port.h 中的回调语义不变
  ******************************************************************************
  */

#include "bmi088_port.h"

#include "main.h"
#include "spi.h"

#define BMI088_SPI_TIMEOUT_MS   10U

/* 片选：1 = 释放（高），0 = 选中（低） */
static void bmi088_cs_acc(uint8_t level)
{
    HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin,
                      (level != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void bmi088_cs_gyro(uint8_t level)
{
    HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin,
                      (level != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* 阻塞式全双工传输，成功返回 0 */
static int32_t bmi088_spi_transfer(uint8_t *tx, uint8_t *rx, uint16_t len)
{
    HAL_StatusTypeDef st;

    if ((tx == NULL) || (rx == NULL) || (len == 0U))
    {
        return -1;
    }

    /* 上一帧还没结束时直接报错，避免在中断里死等 HAL 的 Tick 超时
     * （定时器中断优先级高于 SysTick，HAL_GetTick 在中断里不会前进） */
    if (hspi1.State != HAL_SPI_STATE_READY)
    {
        return -1;
    }

    st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, len, BMI088_SPI_TIMEOUT_MS);
    return (st == HAL_OK) ? 0 : -1;
}

/* 把两个片选引脚配置成推挽输出并置高。
 * CubeMX 已经配置过，这里再配置一次是为了让驱动脱离 .ioc 也能工作。 */
static void bmi088_port_init(void)
{
    GPIO_InitTypeDef gpio = { 0 };

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_SET);

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;

    gpio.Pin = ACC_CS_Pin;
    HAL_GPIO_Init(ACC_CS_GPIO_Port, &gpio);

    gpio.Pin = GYRO_CS_Pin;
    HAL_GPIO_Init(GYRO_CS_GPIO_Port, &gpio);
}

const bmi088_port_t bmi088_port_stm32 =
{
    .cs_acc       = bmi088_cs_acc,
    .cs_gyro      = bmi088_cs_gyro,
    .spi_transfer = bmi088_spi_transfer,
    .delay_ms     = HAL_Delay,
    .init         = bmi088_port_init,
};
