/* 姿态估计（互补滤波）：只维护"重力方向在机体坐标系里的单位向量 ghat"，
 * 不做欧拉角/航向，所以没有万向锁、也不依赖安装方向——设备正着戴、反着戴、
 * 斜着绑在脚踝上都行。
 *
 *   - 陀螺角速度（扣零偏后）把 ghat 绕 -ω·dt 旋转（ghat 随重力方向走）；
 *   - 加速度模长接近 1 g 时，用加速度方向慢慢把 ghat 拉回来（校正陀螺漂移）；
 *   - 静止（|a|≈1g 且 |gyro| 很小）时自动估计陀螺零偏（可选，参数 id11）。
 *
 * 输出用途：把加速度投影到竖直方向 → 拿到"竖直加速度"给计步用
 * （手里横向晃动、摆臂主要是水平分量，竖直投影能压掉它们，减少误计步）。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float ghat[3];      /* 机体坐标下的重力方向单位向量（指向 +g 方向，静止时 ≈ 归一化加速度） */
    float bias[3];      /* 陀螺零偏估计，°/s */
    bool init;
    uint32_t last_ms;
} attitude_t;

void attitude_reset(attitude_t *a);

/* acc 单位 g，gyro 单位 °/s；kp_per_s 为加速度校正速率（1/s，典型 0.1~5）；
 * bias_auto 为 true 时在静止状态自动估计陀螺零偏。 */
void attitude_update(attitude_t *a, uint32_t ms, const float acc[3], const float gyro_dps[3],
                     float kp_per_s, bool bias_auto);

/* 把加速度投影到重力方向：单位 g，静止时约 +1.0 g，走动时叠加竖直线性加速度 */
float attitude_vertical_g(const attitude_t *a, const float acc[3]);
