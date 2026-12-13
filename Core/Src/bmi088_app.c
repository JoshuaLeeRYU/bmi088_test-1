/**
  ******************************************************************************
  * @file    bmi088_app.c
  * @brief   BMI088 测试程序应用层实现。
  ******************************************************************************
  */

#include "bmi088_app.h"

#include "bmi088_port.h"
#include "vofa.h"
#include "tim.h"
#include "main.h"

#include <math.h>
#include <string.h>

#define APP_GRAVITY_F   9.80665f
#define APP_RAD2DEG_F   57.29577951308232f

bmi088_app_t g_bmi088_app;

/* -------------------------------------------------------------------------- */
/* 内部工具                                                                    */
/* -------------------------------------------------------------------------- */

/** 定时器计数频率（TIM4 预分频之后），用于把计数值换算成秒 */
static float app_timer_hz(void)
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

    /* APB1 预分频不为 1 时，定时器时钟是 PCLK1 的 2 倍（F1 参考手册） */
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U)
    {
        pclk1 *= 2U;
    }

    return (float)pclk1 / (float)(htim4.Init.Prescaler + 1U);
}

/** 启动采样：清零标定累加器，进入 CALIB 状态 */
static void app_start(void)
{
    bmi088_app_t *app = &g_bmi088_app;

    for (int i = 0; i < 3; i++)
    {
        app->gyro_sum[i] = 0.0f;
        app->acc_sum[i] = 0.0f;
    }
    app->calib_count = 0U;
    app->sample_count = 0U;
    app->acc_used_count = 0U;
    app->read_error = 0U;
    app->dt = 0.0f;
    app->dt_valid = 0U;
    app->last_cnt = 0U;
    memset(&app->data, 0, sizeof(app->data));

    app->state = BMI088_APP_STATE_CALIB;
    HAL_TIM_Base_Start_IT(&htim4);
}

/**
  * @brief  用定时器计数值实测采样周期。
  *
  * TIM4 被配置成 1 MHz 计数、周期计数 2000（500 Hz）。中断里读 CNT，
  * 与上次读数求差即可得到真实间隔；即使中断被更高优先级任务推迟，
  * dt 也会随之变大，姿态积分不会丢时间。
  */
static float app_measure_dt(bmi088_app_t *app)
{
    uint32_t now    = __HAL_TIM_GET_COUNTER(&htim4);
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim4) + 1U;
    float    nominal = (float)period / app->timer_hz;
    uint32_t delta;

    if (app->dt_valid == 0U)
    {
        app->dt_valid = 1U;
        app->last_cnt = now;
        return nominal;
    }

    delta = (now >= app->last_cnt) ? (now - app->last_cnt)
                                   : (now + period - app->last_cnt);
    app->last_cnt = now;

    if (delta == 0U)
    {
        delta = period;     /* 正好错过一个周期时按名义周期处理 */
    }

    return (float)delta / app->timer_hz;
}

/** 标定阶段：累计静止样本，完成后初始化姿态解算器 */
static void app_calib_update(void)
{
    bmi088_app_t *app = &g_bmi088_app;

    if (BMI088_Read(&app->imu, &app->data) != BMI088_OK)
    {
        app->read_error++;
        return;
    }

    if (fabsf(sqrtf(app->data.acc[0] * app->data.acc[0] +
                    app->data.acc[1] * app->data.acc[1] +
                    app->data.acc[2] * app->data.acc[2]) / APP_GRAVITY_F - 1.0f)
        < BMI088_APP_CALIB_GATE)
    {
        for (int i = 0; i < 3; i++)
        {
            app->gyro_sum[i] += app->data.gyro[i];
            app->acc_sum[i] += app->data.acc[i];
        }
        app->calib_count++;
    }

    if (app->calib_count >= BMI088_APP_CALIB_SAMPLES)
    {
        const ahrs_config_t cfg = BMI088_APP_AHRS_CFG;
        float bias[3];
        float acc0[3];

        for (int i = 0; i < 3; i++)
        {
            bias[i] = app->gyro_sum[i] / (float)app->calib_count;
            acc0[i] = app->acc_sum[i] / (float)app->calib_count;
        }

        AHRS_Init(&app->ahrs, &cfg, acc0, bias);

        app->sample_count = 0U;
        app->acc_used_count = 0U;
        app->dt_valid = 0U;
        app->state = BMI088_APP_STATE_RUN;
    }
}

/** 运行阶段：采样 + 姿态解算 */
static void app_run_update(void)
{
    bmi088_app_t *app = &g_bmi088_app;
    float dt = app_measure_dt(app);

    if (BMI088_Read(&app->imu, &app->data) != BMI088_OK)
    {
        app->read_error++;
        return;
    }

    AHRS_Update(&app->ahrs, app->data.gyro, app->data.acc, dt);

    app->dt = dt;
    app->sample_count++;
    if (app->ahrs.acc_used != 0U)
    {
        app->acc_used_count++;
    }
}

/** 组帧并发送：15 路 VOFA 通道 */
static void app_vofa_send(void)
{
    ahrs_quat_t   q;
    ahrs_euler_t  e;
    bmi088_data_t d;
    uint32_t primask;

    /* 短暂关中断拷贝，保证四元数和传感器数据来自同一时刻 */
    primask = __get_PRIMASK();
    __disable_irq();
    AHRS_GetQuaternion(&g_bmi088_app.ahrs, &q);
    d = g_bmi088_app.data;
    __set_PRIMASK(primask);

    AHRS_QuatToEuler(&q, &e);

    Vofa_Data_Write(0, e.roll);                       /* 横滚角 deg */
    Vofa_Data_Write(1, e.pitch);                      /* 俯仰角 deg */
    Vofa_Data_Write(2, e.yaw);                        /* 偏航角 deg */
    Vofa_Data_Write(3, q.w);                          /* 四元数 */
    Vofa_Data_Write(4, q.x);
    Vofa_Data_Write(5, q.y);
    Vofa_Data_Write(6, q.z);
    Vofa_Data_Write(7, d.acc[0]);                     /* 加速度 m/s^2 */
    Vofa_Data_Write(8, d.acc[1]);
    Vofa_Data_Write(9, d.acc[2]);
    Vofa_Data_Write(10, d.gyro[0] * APP_RAD2DEG_F);   /* 角速度 deg/s */
    Vofa_Data_Write(11, d.gyro[1] * APP_RAD2DEG_F);
    Vofa_Data_Write(12, d.gyro[2] * APP_RAD2DEG_F);
    Vofa_Data_Write(13, d.temp);                      /* 温度 degC */
    Vofa_Data_Write(14, (float)g_bmi088_app.state);   /* 0=INIT 1=CALIB 2=RUN 3=ERROR */

    (void)Vofa_Data_Send();
}

/* -------------------------------------------------------------------------- */
/* 对外接口                                                                    */
/* -------------------------------------------------------------------------- */

int32_t BMI088_App_Init(void)
{
    const bmi088_config_t cfg = BMI088_CONFIG_DEFAULT;

    memset(&g_bmi088_app, 0, sizeof(g_bmi088_app));
    g_bmi088_app.state = BMI088_APP_STATE_INIT;
    g_bmi088_app.timer_hz = app_timer_hz();
    g_bmi088_app.ahrs.q.w = 1.0f;     /* 标定完成前先给一个合法的单位四元数 */

    g_bmi088_app.init_status = BMI088_Init(&g_bmi088_app.imu, &bmi088_port_stm32, &cfg);

    if (g_bmi088_app.init_status != BMI088_OK)
    {
        /* 不阻塞：主循环里每 500 ms 重试一次，接好线就能自动恢复 */
        g_bmi088_app.state = BMI088_APP_STATE_ERROR;
        g_bmi088_app.last_retry_ms = HAL_GetTick();
        return g_bmi088_app.init_status;
    }

    app_start();
    return BMI088_OK;
}

void BMI088_App_Loop(void)
{
    bmi088_app_t *app = &g_bmi088_app;
    uint32_t now = HAL_GetTick();

    /* 初始化失败时隔 500ms 重试（接好线自动恢复，不阻塞主循环） */
    if ((app->state == BMI088_APP_STATE_ERROR) && ((now - app->last_retry_ms) >= 500U))
    {
        const bmi088_config_t cfg = BMI088_CONFIG_DEFAULT;

        app->last_retry_ms = now;
        app->init_status = BMI088_Init(&app->imu, &bmi088_port_stm32, &cfg);
        if (app->init_status == BMI088_OK)
        {
            app_start();
        }
    }

    /* 无论处于标定、运行还是错误状态，都按固定频率上传，方便上位机观察状态 */
    if ((app->state != BMI088_APP_STATE_INIT) &&
        ((now - app->last_vofa_ms) >= (1000U / BMI088_APP_VOFA_HZ)))
    {
        app->last_vofa_ms = now;
        app_vofa_send();
    }
}

void BMI088_App_TIM_ISR(void)
{
    switch (g_bmi088_app.state)
    {
        case BMI088_APP_STATE_CALIB:
            app_calib_update();
            break;

        case BMI088_APP_STATE_RUN:
            app_run_update();
            break;

        default:
            break;
    }
}
