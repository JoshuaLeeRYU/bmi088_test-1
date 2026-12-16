/**
  ******************************************************************************
  * @file    bmi088_ahrs.h
  * @brief   BMI088 姿态解算：四元数中值积分 + 6 状态卡尔曼滤波（误差状态 EKF）。
  *
  * 本模块是纯 C（只依赖 math.h），不含任何 MCU 相关代码，可以：
  *   - 直接放进任何 STM32 / 其它 MCU 工程；
  *   - 在 PC 上编译做数值验证（见 Tests/host_ahrs）。
  *
  * 坐标系与符号约定
  * ----------------
  *   - q = [qw, qx, qy, qz] 表示“机体系 -> 世界系”的旋转（右手系）。
  *   - 世界系 Z 轴竖直向上，重力加速度向量为 [0, 0, +g]。
  *   - BMI088 静止水平放置时加速度计输出约为 [0, 0, +9.80665] m/s²，
  *     与上述约定一致。
  *   - 欧拉角采用航空顺序 ZYX（先绕 Z 偏航、再绕 Y 俯仰、最后绕 X 横滚），
  *     输出单位为度，范围：roll/pitch ∈ [-180,180]/[-90,90]，yaw ∈ (-180,180]。
  *
  * 算法概述
  * --------
  *   1) 姿态传播（中值积分）：
  *        用本周期与上周期角速度的平均值 ω_mid = (ω(k-1)+ω(k))/2 作为整个
  *        周期的等效角速度（梯形/中值积分），再构造增量四元数
  *        Δq = [cos(|ω_mid|dt/2), sin(|ω_mid|dt/2)·ω_mid/|ω_mid|]，
  *        q(k) = q(k-1) ⊗ Δq，最后归一化。
  *        相比“用当前角速度直接积分”的一阶欧拉法，中值积分把截断误差从
  *        O(dt²) 降到 O(dt³)，在同样采样率下姿态漂移更小。
  *
  *   2) 卡尔曼滤波（6 状态误差状态 EKF）：
  *        状态 x = [δθ(3), δb(3)]，δθ 为姿态误差旋转矢量（机体系），
  *        δb 为陀螺零偏误差。预测方程
  *            δθ' = -[ω×]δθ - δb + n_θ
  *            δb' = n_b
  *        观测量为归一化加速度与预测重力方向的差
  *            ν = a/|a| - R(q)ᵀ·[0,0,1] = H·δθ + n_a,  H = [h×]
  *        用 3×3 的 S = H·Pθθ·Hᵀ + R 求增益，再修正 q 与零偏。
  *        只对 3 维姿态误差做滤波（而不是 4 维四元数协方差），既避免了
  *        四元数范数方向的不可观状态，在 F103 这类无 FPU 的 MCU 上也只需
  *        约 0.2 ms/次（500 Hz 时约 10% CPU）。
  *
  * 参数整定（详见 README）
  * ----------------------
  *   q_angle 越大 -> 越信任加速度计（收敛快、但振动下抖动大）；
  *   r_accel 越大 -> 越信任陀螺（平滑、但零偏收敛慢）；
  *   q_bias  越大 -> 零偏估计跟踪越快（过大易被运动加速度带偏）。
  ******************************************************************************
  */

#ifndef __BMI088_AHRS_H
#define __BMI088_AHRS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ============================ 数据类型 ============================ */

/** 四元数 [w, x, y, z] */
typedef struct
{
    float w;
    float x;
    float y;
    float z;
} ahrs_quat_t;

/** 欧拉角，单位：度 */
typedef struct
{
    float roll;
    float pitch;
    float yaw;
} ahrs_euler_t;

/** 滤波器参数 */
typedef struct
{
    float q_angle;   /* 姿态过程噪声方差率，rad^2/s，默认 1e-6 */
    float q_bias;    /* 零偏过程噪声方差率，(rad/s)^2/s，默认 1e-7 */
    float r_accel;   /* 归一化加速度量测噪声方差，默认 1e-2（约 0.1 的噪声） */
    float acc_gate;  /* 加速度模长门限：| |a|/g - 1 | 超过该值则本周期不做修正；
                        设为 0 表示关闭门限。默认 0.03（即 0.97g~1.03g） */
    float bias_max;  /* 零偏估计限幅，rad/s，默认 0.2（约 11.5 dps） */
} ahrs_config_t;

#define AHRS_CONFIG_DEFAULT                                                     \
    {                                                                           \
        1.0e-2f, 1.0e-6f, 1.0e-2f, 0.03f, 0.2f                                  \
    }

/** 姿态解算对象（静态分配） */
typedef struct
{
    ahrs_quat_t  q;             /* 当前姿态 */
    float        bias[3];       /* 陀螺零偏估计，rad/s */
    float        Pp[3][3];      /* 协方差：姿态误差块 */
    float        Pc[3][3];      /* 协方差：姿态误差-零偏互相关块 */
    float        Pb[3][3];      /* 协方差：零偏块 */
    float        gyro_prev[3];  /* 上一周期角速度（原始，未减零偏） */
    uint8_t      has_prev;      /* 是否已有上一周期数据 */
    uint8_t      acc_used;      /* 最近一次是否使用了加速度计 */
    ahrs_config_t cfg;
} ahrs_t;

/* ============================ 对外接口 ============================ */

/**
  * @brief  初始化姿态解算器，并用加速度计做一次初始水平对准（yaw 置 0）。
  * @param  a          对象
  * @param  cfg        参数，传 NULL 使用 AHRS_CONFIG_DEFAULT
  * @param  acc        初始加速度（m/s²），传 NULL 则姿态为单位四元数
  * @param  gyro_bias  初始陀螺零偏（rad/s），传 NULL 则为 0
  */
void AHRS_Init(ahrs_t *a, const ahrs_config_t *cfg, const float acc[3], const float gyro_bias[3]);

/**
  * @brief  重新做一次水平对准（保留滤波器参数）。
  */
void AHRS_Reset(ahrs_t *a, const float acc[3], const float gyro_bias[3]);

/**
  * @brief  姿态更新（每个采样周期调用一次）。
  * @param  a     对象
  * @param  gyro  角速度 rad/s（机体系，已扣除标定零偏之前的值）
  * @param  acc   加速度 m/s²（机体系）
  * @param  dt    本周期时长，s（建议由定时器实测，而不是固定值）
  * @note   内部用上周期角速度做中值积分，因此第一次调用时 dt 内的积分
  *         退化为当前角速度。
  */
void AHRS_Update(ahrs_t *a, const float gyro[3], const float acc[3], float dt);

/** 获取当前四元数（拷贝，避免调用者直接改内部状态） */
void AHRS_GetQuaternion(const ahrs_t *a, ahrs_quat_t *q);

/** 获取当前欧拉角（度） */
void AHRS_GetEuler(const ahrs_t *a, ahrs_euler_t *e);

/** 获取当前欧拉角（弧度） */
void AHRS_GetEulerRad(const ahrs_t *a, float *roll, float *pitch, float *yaw);

/** 获取零偏估计（rad/s） */
void AHRS_GetBias(const ahrs_t *a, float bias[3]);

/** 四元数 -> 欧拉角（度） */
void AHRS_QuatToEuler(const ahrs_quat_t *q, ahrs_euler_t *e);

/** 欧拉角（度）-> 四元数 */
void AHRS_QuatFromEuler(ahrs_quat_t *q, const ahrs_euler_t *e);

/** 四元数归一化 */
void AHRS_QuatNormalize(ahrs_quat_t *q);

#ifdef __cplusplus
}
#endif

#endif /* __BMI088_AHRS_H */
