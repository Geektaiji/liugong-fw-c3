/* MPU-6050：±8g 加速度 + ±500°/s 陀螺，DLPF 42 Hz。
 * 只用加速度判"迈了一步"，陀螺留给以后做姿态（ZUPT 积分时要用）。 */
#pragma once

#include <stdbool.h>
#include "i2c_bus.h"

#define MPU_ADDR 0x68

typedef struct {
    i2c_dev_t i2c;
    bool ok;
    uint8_t whoami;
} mpu_t;

bool mpu_init(mpu_t *m, i2c_dev_t *dev);
/* 读一次 14 字节：加速度（g）+ 陀螺（°/s）。返回 false 表示 I2C 失败 */
bool mpu_read(mpu_t *m, float acc[3], float gyr[3]);
