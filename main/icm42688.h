/* ICM-42688-P（TDK InvenSense 6 轴）：±8 g 加速度 + ±500 °/s 陀螺，ODR 100 Hz。
 * 与 MPU-6050 的接口一一对应（init/read，acc 单位 g、gyr 单位 °/s），
 * 上层 stair.c 只吃 |a| 模长，换成这颗不用改算法。
 *
 * 寄存器依据 TDK 数据手册 + Zephyr drivers/sensor/tdk/icm4268x、PX4 icm42688p：
 *   0x11 DEVICE_CONFIG   bit0 软复位
 *   0x4E PWR_MGMT0       ACCEL_MODE[1:0]  GYRO_MODE[3:2]  TEMP_DIS[5]   (3=低噪声)
 *   0x4F GYRO_CONFIG0    FS_SEL[7:5]      ODR[3:0]                       (010=±500dps, 1000=100Hz)
 *   0x50 ACCEL_CONFIG0   FS_SEL[7:5]      ODR[3:0]                       (001=±8g,     1000=100Hz)
 *   0x52 GYRO_ACCEL_CONFIG0  [7:4] 加速度 UI 滤波  [3:0] 陀螺 UI 滤波    (0=ODR/2)
 *   0x1D 起连续 14 字节：TEMP[2] ACCEL[6] GYRO[6]，大端
 *   0x75 WHO_AM_I        0x47
 * I2C 地址：AP_AD0 接地 0x68（常见模块默认），接 3V3 是 0x69。
 */
#pragma once

#include <stdbool.h>

#include "i2c_bus.h"

#define ICM42688_ADDR         0x68
#define ICM42688_ADDR_ALT     0x69
#define ICM42688_WHO_AM_I_VAL 0x47

#define ICM42688_ODR_HZ 100

typedef struct {
    i2c_dev_t i2c;
    bool ok;
    uint8_t whoami;
} icm42688_t;

/* 复位 + 配置 ±8g/±500dps/100Hz；返回 false 表示没认出来（上层会每 3 s 重试） */
bool icm42688_init(icm42688_t *m, i2c_dev_t *dev);

/* 读一次：加速度 g、陀螺 °/s。返回 false 表示 I2C 失败（置 ok=false 等上层重连） */
bool icm42688_read(icm42688_t *m, float acc[3], float gyr[3]);
