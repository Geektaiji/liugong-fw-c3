#include "attitude.h"

#include <math.h>
#include <string.h>

#define DEG2RAD 0.01745329252f

static float norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static void normalize3(float v[3])
{
    float n = norm3(v);
    if (n > 1e-6f) {
        v[0] /= n;
        v[1] /= n;
        v[2] /= n;
    }
}

void attitude_reset(attitude_t *a)
{
    memset(a, 0, sizeof(*a));
}

void attitude_update(attitude_t *a, uint32_t ms, const float acc[3], const float gyro_dps[3],
                     float kp_per_s, bool bias_auto)
{
    float dt = a->last_ms ? (float)(ms - a->last_ms) * 0.001f : 0.01f;
    if (dt <= 0.0f) dt = 0.01f;
    if (dt > 0.1f) dt = 0.1f;
    a->last_ms = ms;

    float amag = norm3(acc);
    float gmag = norm3(gyro_dps);

    /* 静止时估零偏：加速度接近 1 g 且陀螺很小（走动/晃动时跳过） */
    if (bias_auto && fabsf(amag - 1.0f) < 0.04f && gmag < 6.0f) {
        for (int i = 0; i < 3; i++) a->bias[i] += 0.002f * (gyro_dps[i] - a->bias[i]);
    }

    if (!a->init) {
        if (amag > 0.3f) {
            for (int i = 0; i < 3; i++) a->ghat[i] = acc[i] / amag;
            a->init = true;
        }
        return;
    }

    /* 1) 陀螺积分：机体转 ω，重力方向在机体系里反向转 → ghat -= (ω × ghat)·dt */
    float w[3];
    for (int i = 0; i < 3; i++) w[i] = (gyro_dps[i] - a->bias[i]) * DEG2RAD;
    float cx = w[1] * a->ghat[2] - w[2] * a->ghat[1];
    float cy = w[2] * a->ghat[0] - w[0] * a->ghat[2];
    float cz = w[0] * a->ghat[1] - w[1] * a->ghat[0];
    a->ghat[0] -= cx * dt;
    a->ghat[1] -= cy * dt;
    a->ghat[2] -= cz * dt;
    normalize3(a->ghat);

    /* 2) 加速度校正：模长接近 1 g 才信（运动冲击期间信不过） */
    if (fabsf(amag - 1.0f) < 0.15f && amag > 0.3f && kp_per_s > 0.0f) {
        for (int i = 0; i < 3; i++) a->ghat[i] += kp_per_s * dt * (acc[i] / amag - a->ghat[i]);
        normalize3(a->ghat);
    }
}

float attitude_vertical_g(const attitude_t *a, const float acc[3])
{
    if (!a->init) return 0.0f;
    return acc[0] * a->ghat[0] + acc[1] * a->ghat[1] + acc[2] * a->ghat[2];
}
