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
/* 同一寄存器布局的其它批次：42605(0x42) / 42686(0x44) / IIM42653(0x56)。
 * 廉价「ICM-42688」模块实测常发 ICM-42605 的片（WHO_AM_I=0x42），寄存器
 * 0x4E/0x4F/0x50/0x52/0x1D/0x75 与量程/ODR 编码都和 42688-P 一致，
 * 只是 ODR 0x08 在 42605 上是 100 Hz、在 42688 上是 200 Hz（本工程按 10 ms 轮询，两者都够）。*/
#define ICM42688_ID_IS_ICM(id) \
    ((id) == ICM42688_WHO_AM_I_VAL || (id) == 0x42 || (id) == 0x44 || (id) == 0x56)

/* ICM-42670-P（WHO_AM_I=0x67）寄存器地址与 42688 系列不同（PWR_MGMT0=0x1F、
 * GYRO_CONFIG0=0x20、ACCEL_CONFIG0=0x21、数据从 0x09 起、软复位在 0x02 bit4），
 * 但量程编码/数据布局一致，本驱动内部按 whoami 选寄存器表。 */
#define ICM42670_WHO_AM_I_VAL 0x67
#define ICM42688_ID_IS_ANY(id) (ICM42688_ID_IS_ICM(id) || (id) == ICM42670_WHO_AM_I_VAL)

#define ICM42688_ODR_HZ 100

typedef struct {
    i2c_dev_t i2c;
    bool ok;
    bool is_42670;              /* true = ICM-42670-P 寄存器表 */
    uint8_t whoami;
    uint8_t acc_sel;            /* 0=±4g 1=±8g 2=±16g */
    uint8_t gyr_sel;            /* 0=±250 1=±500 2=±1000 3=±2000 dps */
    uint8_t odr_sel;            /* 0=50Hz 1=100Hz 2=200Hz */
    float acc_lsb_per_g;        /* 随量程换算 */
    float gyr_lsb_per_dps;
} icm42688_t;

/* 复位 + 配置 ±8g/±500dps/100Hz；返回 false 表示没认出来（上层会每 3 s 重试） */
bool icm42688_init(icm42688_t *m, i2c_dev_t *dev);

/* 运行期改量程/速率（acc_sel 0=4g 1=8g 2=16g；gyr_sel 0=250 1=500 2=1000 3=2000dps；
 * odr_sel 0=50 1=100 2=200Hz）。写寄存器后回读核对，并更新换算系数。 */
bool icm42688_configure(icm42688_t *m, uint8_t acc_sel, uint8_t gyr_sel, uint8_t odr_sel);

/* 读一次：加速度 g、陀螺 °/s。返回 false 表示 I2C 失败（置 ok=false 等上层重连） */
bool icm42688_read(icm42688_t *m, float acc[3], float gyr[3]);
