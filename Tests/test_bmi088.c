/* Host-side test for bmi088.c using a simulated BMI088 on the SPI port. */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "bmi088.h"

typedef enum { SEL_NONE, SEL_ACC, SEL_GYRO } mock_sel_t;

static mock_sel_t g_sel;
static uint8_t g_acc[128];
static uint8_t g_gyro[128];
static int g_acc_spi_mode;
static int g_delay_ms;
static int g_spi_fail;

/* 记录驱动写入的关键寄存器 */
static uint8_t g_wr_conf, g_wr_acc_range, g_wr_gyro_range, g_wr_gyro_bw, g_wr_pwr_ctrl, g_wr_pwr_conf;
static int g_reset_count;

static void mock_cs_acc(uint8_t level)
{
    if (level)
    {
        if (g_sel == SEL_ACC)
        {
            g_sel = SEL_NONE;
            if (!g_acc_spi_mode)
            {
                g_acc_spi_mode = 1;     /* CS 上升沿后切到 SPI 模式 */
            }
        }
    }
    else
    {
        g_sel = SEL_ACC;
    }
}

static void mock_cs_gyro(uint8_t level)
{
    if (level)
    {
        if (g_sel == SEL_GYRO)
        {
            g_sel = SEL_NONE;
        }
    }
    else
    {
        g_sel = SEL_GYRO;
    }
}

static int32_t mock_transfer(uint8_t *tx, uint8_t *rx, uint16_t len)
{
    uint8_t reg;
    int read;

    if (g_spi_fail)
    {
        return -1;
    }

    reg = tx[0];
    read = (reg & 0x80) != 0;
    reg &= 0x7F;

    for (uint16_t i = 0; i < len; i++)
    {
        rx[i] = 0xA5;
    }

    if (g_sel == SEL_ACC)
    {
        if (!g_acc_spi_mode)
        {
            /* 还没切到 SPI 模式，返回垃圾数据 */
            for (uint16_t i = 0; i < len; i++)
            {
                rx[i] = 0xFF;
            }
            return 0;
        }

        if (read)
        {
            /* 地址字节、dummy 字节，之后才是数据 */
            for (uint16_t i = 0; i < (uint16_t)(len - 2); i++)
            {
                rx[i + 2] = (reg + i < 128) ? g_acc[reg + i] : 0;
            }
        }
        else
        {
            if (reg < 128)
            {
                g_acc[reg] = tx[1];
            }
            if (reg == 0x7E)            /* ACC_SOFTRESET */
            {
                g_reset_count++;
                memset(g_acc, 0, sizeof(g_acc));
                g_acc[0x00] = 0x1E;     /* chip id 不受复位影响 */
                g_acc_spi_mode = 0;     /* 复位后回到 I2C 模式 */
            }
            if (reg == 0x40) g_wr_conf = tx[1];
            if (reg == 0x41) g_wr_acc_range = tx[1];
            if (reg == 0x7D) g_wr_pwr_ctrl = tx[1];
            if (reg == 0x7C) g_wr_pwr_conf = tx[1];
        }
    }
    else if (g_sel == SEL_GYRO)
    {
        if (read)
        {
            for (uint16_t i = 0; i < (uint16_t)(len - 1); i++)
            {
                rx[i + 1] = (reg + i < 128) ? g_gyro[reg + i] : 0;
            }
        }
        else
        {
            if (reg < 128)
            {
                g_gyro[reg] = tx[1];
            }
            if (reg == 0x14)            /* GYRO_SOFTRESET */
            {
                memset(g_gyro, 0, sizeof(g_gyro));
                g_gyro[0x00] = 0x0F;
            }
            if (reg == 0x0F) g_wr_gyro_range = tx[1];
            if (reg == 0x10) g_wr_gyro_bw = tx[1];
        }
    }

    return 0;
}

static void mock_delay(uint32_t ms) { g_delay_ms += (int)ms; }

static void mock_init(void) { }

static const bmi088_port_t mock_port =
{
    .cs_acc = mock_cs_acc,
    .cs_gyro = mock_cs_gyro,
    .spi_transfer = mock_transfer,
    .delay_ms = mock_delay,
    .init = mock_init,
};

static void put_s16(uint8_t *regs, uint8_t reg, int16_t v)
{
    regs[reg] = (uint8_t)((uint16_t)v & 0xFF);
    regs[reg + 1] = (uint8_t)(((uint16_t)v >> 8) & 0xFF);
}

static int failures;

static void check(const char *name, int cond)
{
    printf("%-46s %s\n", name, cond ? "OK" : "FAIL");
    if (!cond) failures++;
}

int main(void)
{
    bmi088_t dev;
    bmi088_data_t d;
    bmi088_config_t cfg = BMI088_CONFIG_DEFAULT;
    int32_t rc;

    memset(g_acc, 0, sizeof(g_acc));
    memset(g_gyro, 0, sizeof(g_gyro));
    g_acc[0x00] = 0x1E;
    g_gyro[0x00] = 0x0F;

    /* ---------------- 初始化 ---------------- */
    rc = BMI088_Init(&dev, &mock_port, &cfg);
    check("init returns OK", rc == BMI088_OK);
    check("acc soft reset issued", g_reset_count == 1);
    check("acc conf = 0xAB (800Hz normal bw)", g_wr_conf == 0xAB);
    check("acc range = 6g", g_wr_acc_range == 0x01);
    check("acc power ctrl = 0x04", g_wr_pwr_ctrl == 0x04);
    check("acc power conf = 0x00", g_wr_pwr_conf == 0x00);
    check("gyro range = 1000dps", g_wr_gyro_range == 0x01);
    check("gyro bw = 0x02 (116Hz/1000Hz)", g_wr_gyro_bw == 0x02);
    check("delays used", g_delay_ms >= 100);

    /* ---------------- 数据换算 ---------------- */
    /* ±6g: 1g = 5461.33 LSB；±1000dps: 100dps = 3276.8 LSB */
    put_s16(g_acc, 0x12, 0);
    put_s16(g_acc, 0x14, 0);
    put_s16(g_acc, 0x16, 5461);
    /* 温度 25°C -> raw11 = (25-23)/0.125 = 16 -> MSB=2, LSB=0 */
    g_acc[0x22] = 2;
    g_acc[0x23] = 0;
    put_s16(g_gyro, 0x02, 3277);
    put_s16(g_gyro, 0x04, -3277);
    put_s16(g_gyro, 0x06, 0);

    rc = BMI088_Read(&dev, &d);
    check("read returns OK", rc == BMI088_OK);
    check("raw acc z == 5461", d.acc_raw[2] == 5461);
    check("acc z ~= 9.80665 m/s2", fabs(d.acc[2] - 9.80665f) < 0.01f);
    check("acc x ~= 0", fabs(d.acc[0]) < 1e-6f);
    check("gyro x ~= 1.745 rad/s (100dps)", fabs(d.gyro[0] - 1.74533f) < 0.01f);
    check("gyro y ~= -1.745 rad/s", fabs(d.gyro[1] + 1.74533f) < 0.01f);
    check("temp ~= 25 C", fabs(d.temp - 25.0f) < 0.01f);

    /* ---------------- 安装方向重映射 ---------------- */
    cfg.mount_axis[0] = 1; cfg.mount_axis[1] = 0; cfg.mount_axis[2] = 2;
    cfg.mount_sign[0] = 1; cfg.mount_sign[1] = -1; cfg.mount_sign[2] = 1;
    (void)BMI088_Init(&dev, &mock_port, &cfg);
    put_s16(g_acc, 0x12, 0);
    put_s16(g_acc, 0x14, 0);
    put_s16(g_acc, 0x16, 5461);
    put_s16(g_gyro, 0x02, 3277);
    put_s16(g_gyro, 0x04, -3277);
    put_s16(g_gyro, 0x06, 0);
    rc = BMI088_Read(&dev, &d);
    check("remap: body x = sensor y (gyro -100dps)", fabs(d.gyro[0] + 1.74533f) < 0.01f);
    check("remap: body y = -sensor x (gyro -100dps)", fabs(d.gyro[1] + 1.74533f) < 0.01f);
    check("remap: body z = sensor z (1g)", fabs(d.acc[2] - 9.80665f) < 0.01f);

    /* ---------------- 错误路径 ---------------- */
    cfg = (bmi088_config_t)BMI088_CONFIG_DEFAULT;
    g_acc[0x00] = 0x55;
    rc = BMI088_Init(&dev, &mock_port, &cfg);
    check("bad acc chip id -> BMI088_ERR_ACC_ID", rc == BMI088_ERR_ACC_ID);

    g_acc[0x00] = 0x1E;
    g_gyro[0x00] = 0x00;
    rc = BMI088_Init(&dev, &mock_port, &cfg);
    check("bad gyro chip id -> BMI088_ERR_GYRO_ID", rc == BMI088_ERR_GYRO_ID);

    g_gyro[0x00] = 0x0F;
    g_spi_fail = 1;
    rc = BMI088_Read(&dev, &d);
    check("spi failure -> BMI088_ERR_SPI", rc == BMI088_ERR_SPI);
    g_spi_fail = 0;

    printf("\n%s\n", failures ? "FAIL" : "PASS");
    return failures;
}
