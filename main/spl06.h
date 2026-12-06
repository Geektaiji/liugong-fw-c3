/* SPL06-001 气压计（Goertek）。补偿公式与系数切位按数据手册 v1.0 5.7 节：
 *   Pcomp(Pa) = c00 + Praw_sc*(c10 + Praw_sc*(c20 + Praw_sc*c30))
 *             + Traw_sc*c01 + Traw_sc*Praw_sc*(c11 + Praw_sc*c21)
 *   Tcomp(°C) = c0*0.5 + c1*Traw_sc,  Traw_sc = Traw/kT, Praw_sc = Praw/kP
 * 缩放因子 kP/kT 跟过采样档位绑定（32 倍 → 516096，见表 7）。 */
#pragma once

#include <stdbool.h>
#include "i2c_bus.h"

typedef struct {
    i2c_dev_t i2c;
    bool ok;
    uint8_t id;
    int16_t c0, c1, c01, c11, c20, c21, c30;   // 12/16 位有符号
    int32_t c00, c10;                           // 20 位有符号
    float kp, kt;
    float last_pa;                              // 最近一次有效气压（Pa）
    float last_tc;
} spl06_t;

bool spl06_init(spl06_t *s, i2c_dev_t *dev);
/* 读一次并补偿；成功返回 true 且更新 last_pa/last_tc */
bool spl06_read(spl06_t *s);
