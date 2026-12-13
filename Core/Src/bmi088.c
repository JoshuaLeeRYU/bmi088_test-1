/**
  ******************************************************************************
  * @file    bmi088.c
  * @brief   BMI088 驱动实现（纯 C，不含任何 HAL 头文件）。
  ******************************************************************************
  */

#include "bmi088.h"

#include <stddef.h>
#include <string.h>

#define BMI088_ACC_DUMMY_BYTE   1U      /* 加速度计 SPI 读的 dummy 字节数 */
#define BMI088_MAX_BURST        6U      /* 一次连续读最多的数据字节数 */

static const float BMI088_PI_F = 3.14159265358979f;
static const float BMI088_GRAVITY = 9.80665f;

/* -------------------------------------------------------------------------- */
/* 底层寄存器访问                                                              */
/* -------------------------------------------------------------------------- */

static int32_t bmi088_acc_write(bmi088_t *dev, uint8_t reg, uint8_t val)
{
    uint8_t tx[2];
    uint8_t rx[2];
    int32_t rc;

    tx[0] = (uint8_t)(reg & 0x7FU);     /* 写操作：最高位为 0 */
    tx[1] = val;

    dev->port->cs_acc(0U);
    rc = dev->port->spi_transfer(tx, rx, 2U);
    dev->port->cs_acc(1U);

    return (rc == 0) ? BMI088_OK : BMI088_ERR_SPI;
}

static int32_t bmi088_acc_read(bmi088_t *dev, uint8_t reg, uint8_t *dst, uint16_t len)
{
    uint8_t tx[BMI088_MAX_BURST + 2U];
    uint8_t rx[BMI088_MAX_BURST + 2U];
    uint16_t i;
    int32_t rc;

    if ((dst == NULL) || (len == 0U) || (len > BMI088_MAX_BURST))
    {
        return BMI088_ERR_PARAM;
    }

    memset(tx, 0, sizeof(tx));
    tx[0] = (uint8_t)(reg | 0x80U);     /* 读操作：最高位为 1 */

    dev->port->cs_acc(0U);
    rc = dev->port->spi_transfer(tx, rx, (uint16_t)(len + 1U + BMI088_ACC_DUMMY_BYTE));
    dev->port->cs_acc(1U);

    if (rc != 0)
    {
        return BMI088_ERR_SPI;
    }

    /* rx[0] 是地址字节期间的回读，rx[1] 是 dummy，数据从 rx[2] 开始 */
    for (i = 0U; i < len; i++)
    {
        dst[i] = rx[i + 1U + BMI088_ACC_DUMMY_BYTE];
    }

    return BMI088_OK;
}

static int32_t bmi088_gyro_write(bmi088_t *dev, uint8_t reg, uint8_t val)
{
    uint8_t tx[2];
    uint8_t rx[2];
    int32_t rc;

    tx[0] = (uint8_t)(reg & 0x7FU);
    tx[1] = val;

    dev->port->cs_gyro(0U);
    rc = dev->port->spi_transfer(tx, rx, 2U);
    dev->port->cs_gyro(1U);

    return (rc == 0) ? BMI088_OK : BMI088_ERR_SPI;
}

static int32_t bmi088_gyro_read(bmi088_t *dev, uint8_t reg, uint8_t *dst, uint16_t len)
{
    uint8_t tx[BMI088_MAX_BURST + 1U];
    uint8_t rx[BMI088_MAX_BURST + 1U];
    uint16_t i;
    int32_t rc;

    if ((dst == NULL) || (len == 0U) || (len > BMI088_MAX_BURST))
    {
        return BMI088_ERR_PARAM;
    }

    memset(tx, 0, sizeof(tx));
    tx[0] = (uint8_t)(reg | 0x80U);

    dev->port->cs_gyro(0U);
    rc = dev->port->spi_transfer(tx, rx, (uint16_t)(len + 1U));
    dev->port->cs_gyro(1U);

    if (rc != 0)
    {
        return BMI088_ERR_SPI;
    }

    /* 陀螺仪读没有 dummy 字节，数据从 rx[1] 开始 */
    for (i = 0U; i < len; i++)
    {
        dst[i] = rx[i + 1U];
    }

    return BMI088_OK;
}

/* -------------------------------------------------------------------------- */
/* 量程换算                                                                    */
/* -------------------------------------------------------------------------- */

static void bmi088_update_scale(bmi088_t *dev)
{
    float acc_g;
    float gyro_dps;

    switch (dev->cfg.acc_range)
    {
        case BMI088_ACC_RANGE_6G:  acc_g = 6.0f;  break;
        case BMI088_ACC_RANGE_12G: acc_g = 12.0f; break;
        case BMI088_ACC_RANGE_24G: acc_g = 24.0f; break;
        case BMI088_ACC_RANGE_3G:
        default:
            dev->cfg.acc_range = BMI088_ACC_RANGE_3G;
            acc_g = 3.0f;
            break;
    }

    switch (dev->cfg.gyro_range)
    {
        case BMI088_GYRO_RANGE_1000DPS: gyro_dps = 1000.0f; break;
        case BMI088_GYRO_RANGE_500DPS:  gyro_dps = 500.0f;  break;
        case BMI088_GYRO_RANGE_250DPS:  gyro_dps = 250.0f;  break;
        case BMI088_GYRO_RANGE_125DPS:  gyro_dps = 125.0f;  break;
        case BMI088_GYRO_RANGE_2000DPS:
        default:
            dev->cfg.gyro_range = BMI088_GYRO_RANGE_2000DPS;
            gyro_dps = 2000.0f;
            break;
    }

    /* 16 位有符号数据：+满量程对应 +32768 LSB */
    dev->acc_lsb_per_g = 32768.0f / acc_g;
    dev->gyro_lsb_per_dps = 32768.0f / gyro_dps;
    dev->acc_scale = BMI088_GRAVITY / dev->acc_lsb_per_g;
    dev->gyro_scale = (BMI088_PI_F / 180.0f) / dev->gyro_lsb_per_dps;
}

/* -------------------------------------------------------------------------- */
/* 对外接口                                                                    */
/* -------------------------------------------------------------------------- */

int32_t BMI088_Init(bmi088_t *dev, const bmi088_port_t *port, const bmi088_config_t *cfg)
{
    const bmi088_config_t default_cfg = BMI088_CONFIG_DEFAULT;
    uint8_t id = 0U;
    int32_t rc;

    if ((dev == NULL) || (port == NULL) ||
        (port->cs_acc == NULL) || (port->cs_gyro == NULL) ||
        (port->spi_transfer == NULL) || (port->delay_ms == NULL))
    {
        return BMI088_ERR_PARAM;
    }

    memset(dev, 0, sizeof(*dev));
    dev->port = port;
    dev->cfg = (cfg != NULL) ? *cfg : default_cfg;
    bmi088_update_scale(dev);

    /* 保证片选空闲为高，然后等待传感器上电稳定（陀螺仪上电启动约 30ms） */
    port->cs_acc(1U);
    port->cs_gyro(1U);
    if (port->init != NULL)
    {
        port->init();
    }
    port->delay_ms(50U);

    /* 上电后加速度计默认在 I2C 模式：第一次 SPI 读只是把它切换到 SPI 模式，
     * 返回的数据无效，必须丢弃后重新读一次。 */
    (void)bmi088_acc_read(dev, BMI088_ACC_CHIP_ID, &id, 1U);
    rc = bmi088_acc_read(dev, BMI088_ACC_CHIP_ID, &id, 1U);
    if ((rc != BMI088_OK) || (id != BMI088_ACC_CHIP_ID_VALUE))
    {
        dev->status = BMI088_ERR_ACC_ID;
        return dev->status;
    }

    rc = bmi088_gyro_read(dev, BMI088_GYRO_CHIP_ID, &id, 1U);
    if ((rc != BMI088_OK) || (id != BMI088_GYRO_CHIP_ID_VALUE))
    {
        dev->status = BMI088_ERR_GYRO_ID;
        return dev->status;
    }

    /* ---------------- 加速度计 ---------------- */
    (void)bmi088_acc_write(dev, BMI088_ACC_SOFTRESET, BMI088_SOFT_RESET_CMD);
    port->delay_ms(2U);
    /* 软复位等价于重新上电，同样要空读一次切回 SPI 模式 */
    (void)bmi088_acc_read(dev, BMI088_ACC_CHIP_ID, &id, 1U);

    (void)bmi088_acc_write(dev, BMI088_ACC_PWR_CTRL, 0x04U);  /* 打开加速度计电源 */
    port->delay_ms(5U);
    (void)bmi088_acc_write(dev, BMI088_ACC_PWR_CONF, 0x00U);  /* 退出 suspend，进入 active */

    rc = bmi088_acc_write(dev, BMI088_ACC_CONF,
                          BMI088_ACC_CONF_VALUE(dev->cfg.acc_odr, dev->cfg.acc_bw));
    rc |= bmi088_acc_write(dev, BMI088_ACC_RANGE, (uint8_t)(dev->cfg.acc_range & 0x03U));
    port->delay_ms(40U);    /* 新 ODR 生效需要等待 */

    /* ---------------- 陀螺仪 ---------------- */
    (void)bmi088_gyro_write(dev, BMI088_GYRO_SOFTRESET, BMI088_SOFT_RESET_CMD);
    port->delay_ms(30U);
    (void)bmi088_gyro_write(dev, BMI088_GYRO_RANGE, (uint8_t)(dev->cfg.gyro_range & 0x07U));
    (void)bmi088_gyro_write(dev, BMI088_GYRO_BANDWIDTH, (uint8_t)(dev->cfg.gyro_bw & 0x0FU));
    (void)bmi088_gyro_write(dev, BMI088_GYRO_LPM1, 0x00U);    /* 正常模式（非 suspend） */
    port->delay_ms(30U);

    /* ---------------- 配置后复核 ---------------- */
    rc |= bmi088_acc_read(dev, BMI088_ACC_CHIP_ID, &id, 1U);
    if ((rc != BMI088_OK) || (id != BMI088_ACC_CHIP_ID_VALUE))
    {
        dev->status = BMI088_ERR_ACC_ID;
        return dev->status;
    }

    rc = bmi088_gyro_read(dev, BMI088_GYRO_CHIP_ID, &id, 1U);
    if ((rc != BMI088_OK) || (id != BMI088_GYRO_CHIP_ID_VALUE))
    {
        dev->status = BMI088_ERR_GYRO_ID;
        return dev->status;
    }

    dev->status = BMI088_OK;
    return dev->status;
}

int32_t BMI088_Read(bmi088_t *dev, bmi088_data_t *data)
{
    uint8_t buf[6];
    uint8_t temp_raw[2];
    int16_t temp11;
    int16_t raw_acc[3];
    int16_t raw_gyro[3];
    int32_t rc;

    if ((dev == NULL) || (data == NULL) || (dev->port == NULL))
    {
        return BMI088_ERR_PARAM;
    }

    /* 加速度 X/Y/Z 连续 6 字节 */
    rc = bmi088_acc_read(dev, BMI088_ACC_X_LSB, buf, 6U);
    if (rc != BMI088_OK)
    {
        dev->status = rc;
        return rc;
    }
    raw_acc[0] = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    raw_acc[1] = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    raw_acc[2] = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);

    /* 温度：0x22/0x23，11 位有效，0.125°C/LSB，偏移 23°C */
    rc = bmi088_acc_read(dev, BMI088_ACC_TEMP_MSB, temp_raw, 2U);
    if (rc != BMI088_OK)
    {
        dev->status = rc;
        return rc;
    }
    temp11 = (int16_t)(((uint16_t)temp_raw[0] << 3) | ((uint16_t)temp_raw[1] >> 5));
    if (temp11 > 1023)
    {
        temp11 = (int16_t)(temp11 - 2048);    /* 11 位二进制补码 */
    }

    /* 陀螺 X/Y/Z 连续 6 字节 */
    rc = bmi088_gyro_read(dev, BMI088_GYRO_X_LSB, buf, 6U);
    if (rc != BMI088_OK)
    {
        dev->status = rc;
        return rc;
    }
    raw_gyro[0] = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    raw_gyro[1] = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    raw_gyro[2] = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);

    /* 原始值保留在传感器坐标系，物理量按安装方向转到机体系 */
    for (uint8_t i = 0U; i < 3U; i++)
    {
        uint8_t axis = (uint8_t)(dev->cfg.mount_axis[i] & 0x03U);
        float sign = (dev->cfg.mount_sign[i] < 0) ? -1.0f : 1.0f;

        if (axis > 2U)
        {
            axis = i;
        }

        data->acc_raw[i] = raw_acc[i];
        data->gyro_raw[i] = raw_gyro[i];
        data->acc[i] = sign * ((float)raw_acc[axis] * dev->acc_scale);
        data->gyro[i] = sign * ((float)raw_gyro[axis] * dev->gyro_scale);
    }
    data->temp = (float)temp11 * 0.125f + 23.0f;

    dev->status = BMI088_OK;
    return dev->status;
}

int32_t BMI088_GetChipId(bmi088_t *dev, uint8_t *acc_id, uint8_t *gyro_id)
{
    uint8_t id = 0U;
    int32_t rc;

    if ((dev == NULL) || (acc_id == NULL) || (gyro_id == NULL))
    {
        return BMI088_ERR_PARAM;
    }

    (void)bmi088_acc_read(dev, BMI088_ACC_CHIP_ID, &id, 1U);   /* 切 SPI 模式的空读 */
    rc = bmi088_acc_read(dev, BMI088_ACC_CHIP_ID, acc_id, 1U);
    if (rc == BMI088_OK)
    {
        rc = bmi088_gyro_read(dev, BMI088_GYRO_CHIP_ID, gyro_id, 1U);
    }

    dev->status = rc;
    return rc;
}
