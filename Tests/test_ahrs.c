/* Host-side validation for bmi088_ahrs (not part of the firmware build). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include "bmi088_ahrs.h"

#define DT (1.0f / 500.0f)
#define G 9.80665f
#define RAD2DEG 57.29577951308232
#define DEG2RAD 0.017453292519943295

static double gauss(void)
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0);
    double u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

static void quat_to_R(const ahrs_quat_t *q, double R[3][3])
{
    double w = q->w, x = q->x, y = q->y, z = q->z;
    R[0][0] = 1 - 2 * (y * y + z * z); R[0][1] = 2 * (x * y - w * z); R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z); R[1][1] = 1 - 2 * (x * x + z * z); R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y); R[2][1] = 2 * (y * z + w * x); R[2][2] = 1 - 2 * (x * x + y * y);
}

static void gravity_body(const ahrs_quat_t *q, float acc[3])
{
    double R[3][3];
    quat_to_R(q, R);
    acc[0] = (float)(R[2][0] * G);
    acc[1] = (float)(R[2][1] * G);
    acc[2] = (float)(R[2][2] * G);
}

static double quat_angle_deg(const ahrs_quat_t *a, const ahrs_quat_t *b)
{
    double d = fabs(a->w * b->w + a->x * b->x + a->y * b->y + a->z * b->z);
    if (d > 1.0) d = 1.0;
    return 2.0 * acos(d) * RAD2DEG;
}

static void quat_exp(const double w[3], double angle, ahrs_quat_t *q)
{
    double n = sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    double half = 0.5 * n * angle;
    double s = (n > 1e-12) ? sin(half) / n : 0.5 * angle;
    q->w = (float)cos(half);
    q->x = (float)(w[0] * s);
    q->y = (float)(w[1] * s);
    q->z = (float)(w[2] * s);
}

static void quat_mul(const ahrs_quat_t *a, const ahrs_quat_t *b, ahrs_quat_t *o)
{
    ahrs_quat_t r;
    r.w = a->w * b->w - a->x * b->x - a->y * b->y - a->z * b->z;
    r.x = a->w * b->x + a->x * b->w + a->y * b->z - a->z * b->y;
    r.y = a->w * b->y - a->x * b->z + a->y * b->w + a->z * b->x;
    r.z = a->w * b->z + a->x * b->y - a->y * b->x + a->z * b->w;
    *o = r;
}

static int test_euler_roundtrip(void)
{
    ahrs_euler_t in = { 30.0f, 20.0f, -45.0f };
    ahrs_euler_t out;
    ahrs_quat_t q;

    AHRS_QuatFromEuler(&q, &in);
    AHRS_QuatToEuler(&q, &out);
    printf("[euler]   err=(%.6f %.6f %.6f) deg\n",
           fabs(in.roll - out.roll), fabs(in.pitch - out.pitch), fabs(in.yaw - out.yaw));
    return (fabs(in.roll - out.roll) < 1e-4 && fabs(in.pitch - out.pitch) < 1e-4 &&
            fabs(in.yaw - out.yaw) < 1e-4) ? 0 : 1;
}

static void test_integration(void)
{
    const double w[3] = { 0.6, -0.4, 0.9 };
    ahrs_t a;
    ahrs_quat_t q_true, q_ref, q_est;
    float gyro[3] = { (float)w[0], (float)w[1], (float)w[2] };
    float acc[3];
    double max_err = 0.0;

    AHRS_Init(&a, NULL, NULL, NULL);
    a.q.w = 1; a.q.x = a.q.y = a.q.z = 0;
    quat_exp(w, 0.0, &q_true);

    for (int k = 0; k < 5000; k++)
    {
        gravity_body(&q_true, acc);
        AHRS_Update(&a, gyro, acc, DT);
        quat_exp(w, (k + 1) * (double)DT, &q_ref);
        q_est = a.q;
        double e = quat_angle_deg(&q_est, &q_ref);
        if (e > max_err) max_err = e;
        q_true = q_ref;
    }
    printf("[integ]   max attitude error = %.6f deg (10 s, |w|=1.15)\n", max_err);
}

/* 真实场景：上电静止标定后，零偏已知；考察长时间漂移 */
static void test_static(const ahrs_config_t *cfg)
{
    ahrs_t a;
    ahrs_euler_t e = { 20.0f, -10.0f, 35.0f };
    ahrs_quat_t q_true;
    ahrs_euler_t est;
    float bias_true[3] = { 0.010f, -0.020f, 0.015f };
    double max_rp = 0, max_yaw = 0;

    AHRS_QuatFromEuler(&q_true, &e);
    AHRS_Init(&a, cfg, NULL, bias_true);
    a.q = q_true;
    a.has_prev = 0;

    for (int k = 0; k < 500 * 60; k++)
    {
        float gyro[3], acc[3];
        gravity_body(&q_true, acc);
        for (int i = 0; i < 3; i++)
        {
            gyro[i] = bias_true[i] + (float)(0.01 * gauss());
            acc[i] += (float)(0.15 * gauss());
        }
        AHRS_Update(&a, gyro, acc, DT);

        if (k > 500 * 5)
        {
            AHRS_GetEuler(&a, &est);
            double rp = fabs(est.roll - e.roll) + fabs(est.pitch - e.pitch);
            if (rp > max_rp) max_rp = rp;
            if (fabs(est.yaw - e.yaw) > max_yaw) max_yaw = fabs(est.yaw - e.yaw);
        }
    }
    printf("[static]  roll+pitch max=%.3f deg, yaw max=%.3f deg (60 s), bias=(%.4f %.4f %.4f)\n",
           max_rp, max_yaw, a.bias[0], a.bias[1], a.bias[2]);
}

/* 初始姿态错误 20 度：收敛速度 */
static void test_converge(const ahrs_config_t *cfg)
{
    ahrs_t a;
    ahrs_euler_t true_e = { 20.0f, -10.0f, 0.0f };
    ahrs_quat_t q_true;
    ahrs_euler_t est;
    int k;

    AHRS_QuatFromEuler(&q_true, &true_e);
    AHRS_Init(&a, cfg, NULL, NULL);
    a.has_prev = 0;

    for (k = 0; k < 500 * 10; k++)
    {
        float gyro[3] = { 0, 0, 0 };
        float acc[3];
        gravity_body(&q_true, acc);
        AHRS_Update(&a, gyro, acc, DT);
        AHRS_GetEuler(&a, &est);
        double err = fabs(est.roll - true_e.roll) + fabs(est.pitch - true_e.pitch);
        if (err < 1.0)
            break;
    }
    printf("[converge] 初始误差 20 deg -> <1 deg 用时 %.3f s\n", k * (double)DT);
}

static void test_dynamic(const ahrs_config_t *cfg)
{
    ahrs_t a;
    ahrs_quat_t q_true;
    float gyro_true[3];
    ahrs_euler_t est, ref;
    double max_err = 0.0, sum_err = 0.0;
    int n = 0;

    q_true.w = 1; q_true.x = q_true.y = q_true.z = 0;
    AHRS_Init(&a, cfg, NULL, NULL);
    a.q = q_true;
    a.has_prev = 0;

    for (int k = 0; k < 500 * 30; k++)
    {
        double t = k * (double)DT;
        float acc[3];
        ahrs_quat_t dq;

        gyro_true[0] = (float)(1.5 * sin(2 * M_PI * 0.5 * t));
        gyro_true[1] = (float)(1.0 * sin(2 * M_PI * 0.3 * t + 1.0));
        gyro_true[2] = (float)(0.5 * sin(2 * M_PI * 0.1 * t));
        {
            double w[3] = { gyro_true[0], gyro_true[1], gyro_true[2] };
            quat_exp(w, DT, &dq);
            quat_mul(&q_true, &dq, &q_true);
        }
        gravity_body(&q_true, acc);
        for (int i = 0; i < 3; i++)
        {
            gyro_true[i] += (float)(0.01 * gauss());
            acc[i] += (float)(0.3 * gauss());
        }
        AHRS_Update(&a, gyro_true, acc, DT);

        if (k > 500 * 2)
        {
            AHRS_GetEuler(&a, &est);
            AHRS_QuatToEuler(&q_true, &ref);
            double e = fabs(est.roll - ref.roll) + fabs(est.pitch - ref.pitch);
            if (e > max_err) max_err = e;
            sum_err += e;
            n++;
        }
    }
    printf("[dynamic] roll+pitch mean=%.3f max=%.3f deg\n", sum_err / n, max_err);
}

static void test_gate(void)
{
    ahrs_t a;
    ahrs_euler_t e = { 10.0f, 5.0f, 0.0f };
    ahrs_quat_t q_true;
    ahrs_euler_t est;
    float acc[3];
    double max_rp = 0.0;
    int used = 0;

    AHRS_QuatFromEuler(&q_true, &e);
    AHRS_Init(&a, NULL, NULL, NULL);
    a.q = q_true;
    a.has_prev = 0;

    for (int k = 0; k < 500 * 10; k++)
    {
        gravity_body(&q_true, acc);
        if (k > 500 * 5 && k < 500 * 6)
        {
            acc[0] += 2.0f * G;
            used += a.acc_used;
        }
        {
            float gyro[3] = { 0, 0, 0 };
            AHRS_Update(&a, gyro, acc, DT);
        }
        AHRS_GetEuler(&a, &est);
        double rp = fabs(est.roll - e.roll) + fabs(est.pitch - e.pitch);
        if (rp > max_rp) max_rp = rp;
    }
    printf("[gate]    2g 脉冲期间 acc 修正次数=%d, roll+pitch 最大偏差=%.3f deg\n", used, max_rp);
}

int main(int argc, char **argv)
{
    ahrs_config_t cfg = AHRS_CONFIG_DEFAULT;
    int fail = 0;

    srand(12345);
    if (argc >= 4)
    {
        cfg.q_angle = (float)atof(argv[1]);
        cfg.q_bias = (float)atof(argv[2]);
        cfg.r_accel = (float)atof(argv[3]);
    }
    printf("cfg: q_angle=%g q_bias=%g r_accel=%g\n", cfg.q_angle, cfg.q_bias, cfg.r_accel);

    fail |= test_euler_roundtrip();
    test_integration();
    test_static(&cfg);
    test_converge(&cfg);
    test_dynamic(&cfg);
    test_gate();

    printf("%s\n", fail ? "FAIL" : "PASS");
    return fail;
}
