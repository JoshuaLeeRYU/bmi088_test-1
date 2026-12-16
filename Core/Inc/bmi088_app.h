/**
  ******************************************************************************
  * @file    bmi088_app.h
  * @brief   BMI088 测试程序的应用层：初始化、定时采样、姿态解算、VOFA 上传。
  *
  * 设计目标：main() 里只保留 3 行调用，其余逻辑全部封装在本模块：
  *
 *     BMI088_App_Init();        // 初始化传感器并启动定时器（约 160 ms）
 *     while (1) { BMI088_App_Loop(); }   // 周期性上传 VOFA 数据
 *
 * 运行中可调用 BMI088_App_Recalibrate() 请求重新标定（按键/串口命令触发均可）。
  *
  * 数据流：
  *     TIM4 更新中断(500 Hz) -> BMI088_App_TIM_ISR()
  *         -> BMI088_Read() 读一帧加速度/角速度
  *         -> AHRS_Update() 中值积分 + 卡尔曼融合
  *     主循环 -> BMI088_App_Loop() 以 50 Hz 通过 VOFA 上传姿态与原始数据
  *
  * 上电后前 1 秒（BMI088_APP_CALIB_SAMPLES 个样本）为静止零偏标定，
  * 期间请保持车身静止；标定完成后自动进入 RUN 状态。
  ******************************************************************************
  */

#ifndef __BMI088_APP_H
#define __BMI088_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "bmi088.h"
#include "bmi088_ahrs.h"

/* ============================ 可配置项 ============================ */

/** 上电静止标定的有效样本数（500 Hz 下 500 点约 1 秒） */
#ifndef BMI088_APP_CALIB_SAMPLES
#define BMI088_APP_CALIB_SAMPLES   500U
#endif

/** 标定时只接受“静止”样本：加速度模长与 1g 的偏差超过该比例就丢弃 */
#ifndef BMI088_APP_CALIB_GATE
#define BMI088_APP_CALIB_GATE      0.10f
#endif

/** 运行中重新标定的超时时间（ms）：超时仍未收满静止样本则放弃本次标定，
 *  保持原来的零偏和姿态继续运行；设为 0 表示一直等待。上电首次标定不受此限制。 */
#ifndef BMI088_APP_CALIB_TIMEOUT_MS
#define BMI088_APP_CALIB_TIMEOUT_MS 5000U
#endif

/** VOFA 上传频率（Hz） */
#ifndef BMI088_APP_VOFA_HZ
#define BMI088_APP_VOFA_HZ         50U
#endif

/** 姿态滤波器参数（一般不用改，整定见 README） */
#ifndef BMI088_APP_AHRS_CFG
#define BMI088_APP_AHRS_CFG        AHRS_CONFIG_DEFAULT
#endif

/* ============================== 状态 ============================== */

typedef enum
{
    BMI088_APP_STATE_INIT = 0,  /* 初始 */
    BMI088_APP_STATE_CALIB,     /* 静止零偏标定中 */
    BMI088_APP_STATE_RUN,       /* 正常运行 */
    BMI088_APP_STATE_ERROR      /* 传感器初始化失败，等待重试 */
} bmi088_app_state_t;

/** 应用对象（全局唯一，方便调试器直接观察） */
typedef struct
{
    bmi088_t            imu;
    bmi088_data_t       data;           /* 最近一帧数据 */
    ahrs_t              ahrs;           /* 姿态解算器 */
    volatile bmi088_app_state_t state;
    volatile int32_t    init_status;    /* BMI088_Init 返回值 */
    volatile uint32_t   sample_count;   /* RUN 阶段累计样本数 */
    volatile uint32_t   acc_used_count; /* 其中使用了加速度计修正的次数 */
    volatile uint32_t   read_error;     /* SPI 读失败次数 */
    volatile float      dt;             /* 最近一次采样周期，s */
    float               timer_hz;       /* 定时器计数频率 */
    uint32_t            last_cnt;       /* 上次定时器计数 */
    uint8_t             dt_valid;
    uint32_t            last_vofa_ms;
    uint32_t            last_retry_ms;
    float               gyro_sum[3];    /* 标定累加 */
    float               acc_sum[3];
    uint16_t            calib_count;
    float               sample_hz;          /* 采样频率 Hz（timer_hz / (ARR+1)） */
    volatile uint8_t    calib_request;      /* 1 = 已请求重新标定，等待采样中断处理 */
    uint8_t             calib_from_run;     /* 1 = 本次标定由运行中触发（超时后可退回 RUN） */
    volatile uint32_t   calib_ticks;        /* 本次标定已经过的采样数 */
    uint32_t            calib_timeout_ticks;/* 超时对应的采样数，0 = 不限 */
    volatile uint32_t   calib_done_count;   /* 成功完成的标定次数 */
    volatile uint32_t   calib_abort_count;  /* 超时放弃的标定次数 */
} bmi088_app_t;

extern bmi088_app_t g_bmi088_app;

/* ============================== 接口 ============================== */

/**
  * @brief  初始化 BMI088 并启动 TIM4 采样中断。
  * @retval BMI088_OK 成功；<0 失败（此时进入 ERROR 状态，Loop 会每 500ms 重试）
  * @note   失败不阻塞：main() 仍可继续调用 BMI088_App_Loop()。
  */
int32_t BMI088_App_Init(void);

/** 主循环任务：上传 VOFA、失败重试。非阻塞。 */
void BMI088_App_Loop(void);

/** 定时器更新中断里调用（500 Hz）：采样 + 姿态解算。 */
void BMI088_App_TIM_ISR(void);

/**
  * @brief  请求重新做一次静止零偏标定 + 水平对准（非阻塞，可在按键中断或主循环调用）。
  *
  * 调用后只置一个请求标志，真正的动作在下一个 TIM4 采样中断里开始：
  *   1. state 变为 CALIB，清零标定累加器；
  *   2. 收集 BMI088_APP_CALIB_SAMPLES 个静止样本（加速度模长在门限内）；
  *   3. 用这些样本重新计算陀螺零偏，并调用 AHRS_Init() 重新水平对准
  *      （roll/pitch 由加速度计重新确定，yaw 清零）；
  *   4. 回到 RUN。
  *
  * 若在 BMI088_APP_CALIB_TIMEOUT_MS 内没有收满静止样本，则放弃本次标定，
  * 保持原来的零偏和姿态继续运行（把该宏设为 0 则一直等待）。上电首次标定不设超时。
  *
  * @retval BMI088_OK        请求已受理
  * @retval BMI088_ERR_PARAM 传感器未就绪（INIT / ERROR 状态）
  *
  * 按键示例（EXTI 回调或主循环里轮询均可）：
  *     if (KEY_Pressed()) { (void)BMI088_App_Recalibrate(); }
  *
  * @note   标定完成后 yaw 也会被清零，相当于同时做了一次“航向归零”。
  *         重新标定期间（state == CALIB）姿态通道不再更新，等标定结束才恢复。
  */
int32_t BMI088_App_Recalibrate(void);

#ifdef __cplusplus
}
#endif

#endif /* __BMI088_APP_H */
