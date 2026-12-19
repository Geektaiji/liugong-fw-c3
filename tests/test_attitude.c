/* 姿态估计 + 竖直投影计步的主机单测（gcc，不需要板子）
 *   gcc -Wall -Wextra -Werror -I main tests/test_attitude.c main/attitude.c main/stair.c -lm -o /tmp/test_attitude && /tmp/test_attitude
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "attitude.h"
#include "stair.h"

static int fails;
#define CHECK(name, cond) do { \
    if (cond) printf("PASS: %s\n", name); \
    else { printf("FAIL: %s\n", name); fails++; } \
} while (0)

/* 用 ZYX 欧拉角把世界系单位向量转到机体系 */
static void world_to_body(float roll, float pitch, float v[3])
{
    float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch);
    /* 世界竖直方向 (0,0,1) 在机体系：R^T * [0,0,1] */
    float x = -sp;
    float y = sr * cp;
    float z = cr * cp;
    v[0] = x; v[1] = y; v[2] = z;
}

int main(void)
{
    /* 1. 任意倾角静止：竖直投影应 ≈ 1 g */
    for (int k = 0; k < 3; k++) {
        float roll = (k == 0) ? 0.0f : (k == 1 ? 0.6f : -1.1f);
        float pitch = (k == 0) ? 0.0f : (k == 1 ? 0.4f : 0.9f);
        float g[3];
        world_to_body(roll, pitch, g);
        attitude_t a; attitude_reset(&a);
        float gyro[3] = {0, 0, 0};
        for (int t = 0; t < 200; t++) attitude_update(&a, t * 10, g, gyro, 1.0f, false);
        float v = attitude_vertical_g(&a, g);
        CHECK("静止任意倾角 竖直投影≈1g", fabsf(v - 1.0f) < 0.02f);
    }

    /* 2. 陀螺跟踪：机体以 90°/s 绕 X 轴转，重力方向在机体系里跟着转 */
    {
        attitude_t a; attitude_reset(&a);
        float g[3]; world_to_body(0, 0, g);         /* 初始 (0,0,1) */
        float gyro[3] = {0, 0, 0};
        attitude_update(&a, 0, g, gyro, 1.0f, false);
        float roll = 0;
        float err = 0;
        for (int t = 10; t <= 500; t += 10) {
            roll += 90.0f * 0.01f * 3.1415926f / 180.0f;
            world_to_body(roll, 0, g);
            float w[3] = {90.0f, 0, 0};             /* 绕机体 X 轴转 */
            attitude_update(&a, t, g, w, 0.5f, false);
            if (t >= 200) {
                float dot = a.ghat[0] * g[0] + a.ghat[1] * g[1] + a.ghat[2] * g[2];
                float e = acosf(fminf(1.0f, fmaxf(-1.0f, dot)));
                if (e > err) err = e;
            }
        }
        CHECK("陀螺积分跟住重力方向（<5°）", err < 0.087f);
    }

    /* 3. 零偏自动标定：静止 + 3°/s 零偏，10 s 后估计值应接近 3 */
    {
        attitude_t a; attitude_reset(&a);
        float g[3] = {0, 0, 1};
        float gyro[3] = {3.0f, -2.0f, 1.0f};
        for (int t = 0; t <= 10000; t += 10) attitude_update(&a, t, g, gyro, 1.0f, true);
        CHECK("静止零偏标定接近真值", fabsf(a.bias[0] - 3.0f) < 0.6f && fabsf(a.bias[1] + 2.0f) < 0.6f);
    }

    /* 4. 竖直投影计步：1g 上叠加 6 个冲击 → 6 步 */
    {
        stair_t s; stair_reset(&s);
        int step_t[6] = {1000, 1700, 2400, 3100, 3800, 4500};
        for (int t = 0; t <= 8000; t += 5) {
            if (t % 50 == 0) {
                int n = 0; for (int i = 0; i < 6; i++) if (t >= step_t[i]) n++;
                stair_feed_pressure(&s, (uint32_t)t, 101325.0f - 12.0f * 0.16f * n);
            }
            float pulse = 0;
            for (int i = 0; i < 6; i++)
                if (abs(t - step_t[i]) < 60)
                    pulse += 2.0f * expf(-((t - step_t[i]) * (t - step_t[i])) / 200.0f);
            stair_feed_vertical(&s, (uint32_t)t, 1.0f + pulse);
        }
        printf("  steps=%u stairs=%u climb=%.2f conf=%u\n", s.steps, s.stairs, s.climb_m, s.conf);
        CHECK("竖直投影计步 6 步", s.steps == 6);
        CHECK("竖直投影判台 6 级", s.stairs == 6);
    }

    printf("\n%s\n", fails ? "FAILED" : "ALL PASSED");
    return fails ? 1 : 0;
}
