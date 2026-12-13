/**
  ******************************************************************************
  * @file    bmi088_ahrs.c
  * @brief   四元数中值积分 + 6 状态误差状态卡尔曼滤波（ESKF）姿态解算。
  *
  * 数学推导见头文件注释；本文件只依赖 math.h，可脱离 MCU 在 PC 上编译。
  ******************************************************************************
  */

#include "bmi088_ahrs.h"

#include <math.h>
#include <stddef.h>

#define AHRS_PI_F       3.14159265358979f
#define AHRS_RAD2DEG_F  57.29577951308232f
#define AHRS_DEG2RAD_F  0.017453292519943295f
#define AHRS_GRAVITY_F  9.80665f

/* 单周期姿态修正限幅（rad），防止异常数据把状态一次性带飞 */
#define AHRS_MAX_CORRECTION_RAD   0.5f
/* 协方差对角上限，防止数值发散 */
#define AHRS_MAX_VARIANCE         1.0f

/* -------------------------------------------------------------------------- */
/* 基础数学                                                                    */
/* -------------------------------------------------------------------------- */

static float ahrs_clampf(float v, float lo, float hi)
{
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

static void mat3_skew(const float v[3], float m[3][3])
{
    m[0][0] = 0.0f;   m[0][1] = -v[2]; m[0][2] = v[1];
    m[1][0] = v[2];   m[1][1] = 0.0f;  m[1][2] = -v[0];
    m[2][0] = -v[1];  m[2][1] = v[0];  m[2][2] = 0.0f;
}

/** C = A * B */
static void mat3_mul(const float A[3][3], const float B[3][3], float C[3][3])
{
    float r[3][3];

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            r[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
        }
    }
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            C[i][j] = r[i][j];
        }
    }
}

/** C = A * Bᵀ */
static void mat3_mul_abt(const float A[3][3], const float B[3][3], float C[3][3])
{
    float r[3][3];

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            r[i][j] = A[i][0] * B[j][0] + A[i][1] * B[j][1] + A[i][2] * B[j][2];
        }
    }
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            C[i][j] = r[i][j];
        }
    }
}

/** C = Aᵀ * B */
static void mat3_mul_atb(const float A[3][3], const float B[3][3], float C[3][3])
{
    float r[3][3];

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            r[i][j] = A[0][i] * B[0][j] + A[1][i] * B[1][j] + A[2][i] * B[2][j];
        }
    }
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            C[i][j] = r[i][j];
        }
    }
}

/** out = A * v */
static void mat3_mulv(const float A[3][3], const float v[3], float out[3])
{
    float r[3];

    for (int i = 0; i < 3; i++)
    {
        r[i] = A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2];
    }
    out[0] = r[0];
    out[1] = r[1];
    out[2] = r[2];
}

/** 求逆，成功返回 1，奇异返回 0 */
static int mat3_inv(const float m[3][3], float inv[3][3])
{
    float det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
              - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
              + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    float id;

    if (fabsf(det) < 1.0e-12f)
    {
        return 0;
    }
    id = 1.0f / det;

    inv[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * id;
    inv[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * id;
    inv[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * id;
    inv[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * id;
    inv[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * id;
    inv[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * id;
    inv[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * id;
    inv[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * id;
    inv[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * id;

    return 1;
}

/* -------------------------------------------------------------------------- */
/* 四元数                                                                      */
/* -------------------------------------------------------------------------- */

/** out = a ⊗ b（Hamilton 积），允许 out 与 a/b 相同 */
static void quat_mul(const ahrs_quat_t *a, const ahrs_quat_t *b, ahrs_quat_t *out)
{
    float w = a->w * b->w - a->x * b->x - a->y * b->y - a->z * b->z;
    float x = a->w * b->x + a->x * b->w + a->y * b->z - a->z * b->y;
    float y = a->w * b->y - a->x * b->z + a->y * b->w + a->z * b->x;
    float z = a->w * b->z + a->x * b->y - a->y * b->x + a->z * b->w;

    out->w = w;
    out->x = x;
    out->y = y;
    out->z = z;
}

/** 由旋转矢量（rad）构造四元数，小角度用泰勒展开避免三角函数 */
static void quat_from_rotvec(const float r[3], ahrs_quat_t *q)
{
    float angle = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    float half = 0.5f * angle;
    float k;
    float c;

    if (angle > 1.0e-4f)
    {
        k = sinf(half) / angle;
        c = cosf(half);
    }
    else
    {
        /* sin(θ/2)/θ ≈ 1/2 - θ²/48，cos(θ/2) ≈ 1 - θ²/8 */
        float a2 = angle * angle;
        k = 0.5f - a2 * (1.0f / 48.0f);
        c = 1.0f - a2 * 0.125f;
    }

    q->w = c;
    q->x = r[0] * k;
    q->y = r[1] * k;
    q->z = r[2] * k;
    AHRS_QuatNormalize(q);
}

void AHRS_QuatNormalize(ahrs_quat_t *q)
{
    float n = sqrtf(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);

    if (n > 1.0e-9f)
    {
        float inv = 1.0f / n;
        q->w *= inv;
        q->x *= inv;
        q->y *= inv;
        q->z *= inv;
    }
    else
    {
        q->w = 1.0f;
        q->x = 0.0f;
        q->y = 0.0f;
        q->z = 0.0f;
    }
}

void AHRS_QuatFromEuler(ahrs_quat_t *q, const ahrs_euler_t *e)
{
    float hr = e->roll * AHRS_DEG2RAD_F * 0.5f;
    float hp = e->pitch * AHRS_DEG2RAD_F * 0.5f;
    float hy = e->yaw * AHRS_DEG2RAD_F * 0.5f;

    float cr = cosf(hr);
    float sr = sinf(hr);
    float cp = cosf(hp);
    float sp = sinf(hp);
    float cy = cosf(hy);
    float sy = sinf(hy);

    q->w = cr * cp * cy + sr * sp * sy;
    q->x = sr * cp * cy - cr * sp * sy;
    q->y = cr * sp * cy + sr * cp * sy;
    q->z = cr * cp * sy - sr * sp * cy;

    AHRS_QuatNormalize(q);
}

void AHRS_QuatToEuler(const ahrs_quat_t *q, ahrs_euler_t *e)
{
    float qw = q->w;
    float qx = q->x;
    float qy = q->y;
    float qz = q->z;

    e->roll = atan2f(2.0f * (qw * qx + qy * qz),
                     1.0f - 2.0f * (qx * qx + qy * qy)) * AHRS_RAD2DEG_F;

    e->pitch = asinf(ahrs_clampf(2.0f * (qw * qy - qz * qx), -1.0f, 1.0f)) * AHRS_RAD2DEG_F;

    e->yaw = atan2f(2.0f * (qw * qz + qx * qy),
                    1.0f - 2.0f * (qy * qy + qz * qz)) * AHRS_RAD2DEG_F;
}

/* 由加速度计求初始横滚/俯仰（yaw 取 0） */
static void quat_from_acc(const float acc[3], ahrs_quat_t *q)
{
    float ax = acc[0];
    float ay = acc[1];
    float az = acc[2];
    float roll = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    ahrs_euler_t e;

    e.roll = roll * AHRS_RAD2DEG_F;
    e.pitch = pitch * AHRS_RAD2DEG_F;
    e.yaw = 0.0f;
    AHRS_QuatFromEuler(q, &e);
}

/* -------------------------------------------------------------------------- */
/* 对外接口                                                                    */
/* -------------------------------------------------------------------------- */

void AHRS_Reset(ahrs_t *a, const float acc[3], const float gyro_bias[3])
{
    if (a == NULL)
    {
        return;
    }

    if ((acc != NULL) && ((acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]) > 1.0e-6f))
    {
        quat_from_acc(acc, &a->q);
    }
    else
    {
        a->q.w = 1.0f;
        a->q.x = 0.0f;
        a->q.y = 0.0f;
        a->q.z = 0.0f;
    }

    for (int i = 0; i < 3; i++)
    {
        a->bias[i] = (gyro_bias != NULL) ? gyro_bias[i] : 0.0f;
        a->gyro_prev[i] = 0.0f;
        for (int j = 0; j < 3; j++)
        {
            a->Pp[i][j] = 0.0f;
            a->Pc[i][j] = 0.0f;
            a->Pb[i][j] = 0.0f;
        }
        a->Pp[i][i] = 0.01f;        /* 初始横滚/俯仰误差约 5.7° */
        a->Pb[i][i] = 1.0e-4f;      /* 初始零偏误差约 0.01 rad/s */
    }

    a->has_prev = 0U;
    a->acc_used = 0U;
}

void AHRS_Init(ahrs_t *a, const ahrs_config_t *cfg, const float acc[3], const float gyro_bias[3])
{
    const ahrs_config_t default_cfg = AHRS_CONFIG_DEFAULT;

    if (a == NULL)
    {
        return;
    }

    a->cfg = (cfg != NULL) ? *cfg : default_cfg;
    AHRS_Reset(a, acc, gyro_bias);
}

void AHRS_Update(ahrs_t *a, const float gyro[3], const float acc[3], float dt)
{
    float w_mid[3];
    float M[3][3];
    float MPp[3][3];
    float MPc[3][3];
    float T[3][3];
    ahrs_quat_t dq;

    if ((a == NULL) || (gyro == NULL) || (dt <= 0.0f))
    {
        return;
    }

    /* 异常长的时间间隔（比如调试断点）不让积分失控 */
    if (dt > 0.2f)
    {
        dt = 0.2f;
    }

    /* ---------------- 1. 中值角速度（扣除当前零偏估计） ---------------- */
    for (int i = 0; i < 3; i++)
    {
        float g_mid = a->has_prev ? (0.5f * (a->gyro_prev[i] + gyro[i])) : gyro[i];
        w_mid[i] = g_mid - a->bias[i];
    }
    for (int i = 0; i < 3; i++)
    {
        a->gyro_prev[i] = gyro[i];
    }
    a->has_prev = 1U;

    /* ---------------- 2. 四元数中值积分：q = q ⊗ Δq(ω_mid·dt) ---------------- */
    {
        float r[3] = { w_mid[0] * dt, w_mid[1] * dt, w_mid[2] * dt };
        quat_from_rotvec(r, &dq);
        quat_mul(&a->q, &dq, &a->q);
        AHRS_QuatNormalize(&a->q);
    }

    /* ---------------- 3. 协方差预测 P = F P Fᵀ + Q ---------------- */
    /* M = I - [ω×]dt */
    mat3_skew(w_mid, M);
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            M[i][j] *= -dt;
        }
        M[i][i] += 1.0f;
    }

    mat3_mul(M, a->Pp, MPp);            /* M·Pθθ */
    mat3_mul(M, a->Pc, MPc);            /* M·Pθb */
    mat3_mul_abt(MPp, M, T);            /* M·Pθθ·Mᵀ */

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            float p = T[i][j]
                    - dt * (MPc[i][j] + MPc[j][i])
                    + dt * dt * a->Pb[i][j];
            a->Pp[i][j] = p;
        }
        a->Pp[i][i] += a->cfg.q_angle * dt;
    }

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            a->Pc[i][j] = MPc[i][j] - dt * a->Pb[i][j];
        }
        a->Pb[i][i] += a->cfg.q_bias * dt;
    }

    /* ---------------- 4. 加速度计量测更新 ---------------- */
    a->acc_used = 0U;
    if (acc != NULL)
    {
        float an = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);

        if (an > 0.1f * AHRS_GRAVITY_F)
        {
            int use = 1;

            /* 动态加速度门限：| |a|/g - 1 | 过大说明有加减速/颠簸，本周期不修正 */
            if (a->cfg.acc_gate > 0.0f)
            {
                if (fabsf(an / AHRS_GRAVITY_F - 1.0f) > a->cfg.acc_gate)
                {
                    use = 0;
                }
            }

            if (use)
            {
                float u[3] = { acc[0] / an, acc[1] / an, acc[2] / an };
                float h[3];
                float nu[3];

                /* 预测的重力方向（世界系 +Z 在机体系下的表示） */
                h[0] = 2.0f * (a->q.x * a->q.z - a->q.w * a->q.y);
                h[1] = 2.0f * (a->q.y * a->q.z + a->q.w * a->q.x);
                h[2] = 1.0f - 2.0f * (a->q.x * a->q.x + a->q.y * a->q.y);

                nu[0] = u[0] - h[0];
                nu[1] = u[1] - h[1];
                nu[2] = u[2] - h[2];

                {
                    float H[3][3];
                    float U[3][3];
                    float S[3][3];
                    float Sinv[3][3];
                    float K1[3][3];
                    float V[3][3];
                    float K2[3][3];

                    mat3_skew(h, H);                    /* H = [h×]，ν = H·δθ */
                    mat3_mul(H, a->Pp, U);              /* U = H·Pθθ */
                    mat3_mul_abt(U, H, S);              /* S = H·Pθθ·Hᵀ */
                    for (int i = 0; i < 3; i++)
                    {
                        S[i][i] += a->cfg.r_accel;
                    }

                    if (mat3_inv(S, Sinv) != 0)
                    {
                        float dtheta[3];
                        float dbias[3];

                        mat3_mul(a->Pp, H, T);          /* T = Pθθ·H */
                        mat3_mul(T, Sinv, K1);          /* K1 = Pθθ·Hᵀ·S⁻¹ = -(Pθθ·H)·S⁻¹ */
                        for (int i = 0; i < 3; i++)
                        {
                            for (int j = 0; j < 3; j++)
                            {
                                K1[i][j] = -K1[i][j];
                            }
                        }

                        mat3_mul(H, a->Pc, V);          /* V = H·Pθb */
                        mat3_mul_atb(V, Sinv, K2);      /* K2 = Vᵀ·S⁻¹ = Pθbᵀ·Hᵀ·S⁻¹ */

                        mat3_mulv(K1, nu, dtheta);
                        mat3_mulv(K2, nu, dbias);

                        /* 零偏只允许在“加速度计可信”的样本上学习：
                         * 模长接近 1g 且新息很小，避免把刹车/转弯的动加速度
                         * 误学成陀螺零偏（零偏一旦学错会长时间污染姿态）。 */
                        {
                            float nu_n = sqrtf(nu[0] * nu[0] + nu[1] * nu[1] + nu[2] * nu[2]);
                            float acc_err = fabsf(an / AHRS_GRAVITY_F - 1.0f);
                            float bias_gate = (a->cfg.acc_gate > 0.0f)
                                              ? (0.25f * a->cfg.acc_gate) : 0.01f;

                            if ((acc_err > bias_gate) || (nu_n > 0.05f))
                            {
                                dbias[0] = 0.0f;
                                dbias[1] = 0.0f;
                                dbias[2] = 0.0f;
                            }
                        }

                        /* 绕重力轴的旋转/零偏不可观（加速度计无法感知偏航）。
                         * 把修正量在重力方向上的分量投影掉，防止噪声在偏航角
                         * 和偏航零偏上慢慢积分出漂移。 */
                        {
                            float d = h[0] * dtheta[0] + h[1] * dtheta[1] + h[2] * dtheta[2];
                            dtheta[0] -= d * h[0];
                            dtheta[1] -= d * h[1];
                            dtheta[2] -= d * h[2];

                            d = h[0] * dbias[0] + h[1] * dbias[1] + h[2] * dbias[2];
                            dbias[0] -= d * h[0];
                            dbias[1] -= d * h[1];
                            dbias[2] -= d * h[2];
                        }

                        /* 单次修正限幅 */
                        {
                            float dn = sqrtf(dtheta[0] * dtheta[0] +
                                             dtheta[1] * dtheta[1] +
                                             dtheta[2] * dtheta[2]);
                            if (dn > AHRS_MAX_CORRECTION_RAD)
                            {
                                float s = AHRS_MAX_CORRECTION_RAD / dn;
                                dtheta[0] *= s;
                                dtheta[1] *= s;
                                dtheta[2] *= s;
                            }
                        }

                        /* 姿态修正：q ← q ⊗ Δq(δθ) */
                        quat_from_rotvec(dtheta, &dq);
                        quat_mul(&a->q, &dq, &a->q);
                        AHRS_QuatNormalize(&a->q);

                        /* 零偏修正 */
                        for (int i = 0; i < 3; i++)
                        {
                            a->bias[i] += dbias[i];
                            if (a->cfg.bias_max > 0.0f)
                            {
                                a->bias[i] = ahrs_clampf(a->bias[i],
                                                         -a->cfg.bias_max,
                                                         a->cfg.bias_max);
                            }
                        }

                        /* 协方差更新 P ← (I - K·H)·P */
                        mat3_mul(K1, U, T);
                        for (int i = 0; i < 3; i++)
                        {
                            for (int j = 0; j < 3; j++)
                            {
                                a->Pp[i][j] -= T[i][j];
                            }
                        }

                        mat3_mul(K1, V, T);
                        for (int i = 0; i < 3; i++)
                        {
                            for (int j = 0; j < 3; j++)
                            {
                                a->Pc[i][j] -= T[i][j];
                            }
                        }

                        mat3_mul(K2, V, T);
                        for (int i = 0; i < 3; i++)
                        {
                            for (int j = 0; j < 3; j++)
                            {
                                a->Pb[i][j] -= T[i][j];
                            }
                        }

                        /* 数值上强制对称 + 对角非负 */
                        for (int i = 0; i < 3; i++)
                        {
                            for (int j = i + 1; j < 3; j++)
                            {
                                float s = 0.5f * (a->Pp[i][j] + a->Pp[j][i]);
                                a->Pp[i][j] = s;
                                a->Pp[j][i] = s;
                                s = 0.5f * (a->Pb[i][j] + a->Pb[j][i]);
                                a->Pb[i][j] = s;
                                a->Pb[j][i] = s;
                            }
                            a->Pp[i][i] = ahrs_clampf(a->Pp[i][i], 0.0f, AHRS_MAX_VARIANCE);
                            a->Pb[i][i] = ahrs_clampf(a->Pb[i][i], 0.0f, AHRS_MAX_VARIANCE);
                        }

                        a->acc_used = 1U;
                    }
                }
            }
        }
    }
}

void AHRS_GetQuaternion(const ahrs_t *a, ahrs_quat_t *q)
{
    if ((a == NULL) || (q == NULL))
    {
        return;
    }
    *q = a->q;
}

void AHRS_GetEuler(const ahrs_t *a, ahrs_euler_t *e)
{
    if ((a == NULL) || (e == NULL))
    {
        return;
    }
    AHRS_QuatToEuler(&a->q, e);
}

void AHRS_GetEulerRad(const ahrs_t *a, float *roll, float *pitch, float *yaw)
{
    ahrs_euler_t e;

    if (a == NULL)
    {
        return;
    }
    AHRS_QuatToEuler(&a->q, &e);
    if (roll != NULL)
    {
        *roll = e.roll * AHRS_DEG2RAD_F;
    }
    if (pitch != NULL)
    {
        *pitch = e.pitch * AHRS_DEG2RAD_F;
    }
    if (yaw != NULL)
    {
        *yaw = e.yaw * AHRS_DEG2RAD_F;
    }
}

void AHRS_GetBias(const ahrs_t *a, float bias[3])
{
    if ((a == NULL) || (bias == NULL))
    {
        return;
    }
    for (int i = 0; i < 3; i++)
    {
        bias[i] = a->bias[i];
    }
}
