/* ICM-42688P（华轩阳 HXY 版，C46550687）6 轴：与正牌 InvenSense ICM-42688-P 寄存器表完全不同。
 *
 * 数据手册要点（C46550687_ICM-42688P-HXY）：
 *   I2C 地址：SA0(SDO/SA0 脚) 悬空/接高 = 0x19，接地 = 0x18（推荐悬空或接高）
 *   WHO_AM_I：寄存器 0x01 = 0x6A（正牌在 0x75 = 0x47，地址 0x68/0x69）
 *   0x05 COM_CFG   默认 0x50（BDU=1, Addr_Auto=1：连续读自动加地址）
 *   0x0B DATA_STAT bit0 DRDY_ACC / bit1 DRDY_GYR / bit2 DRDY_TMP / bit6 GYR_CONF_ERR / bit7 ACC_CONF_ERR
 *   0x0C~0x11 ACC_X/Y/Z H/L（大端 int16）  0x12~0x17 GYR_X/Y/Z H/L（大端 int16）
 *   0x18~0x1A TIME 24 位（39.06125 us/LSB）  0x22/0x23 TEMP：T = raw/512 + 23 ℃
 *   0x3A STEP_CFG  默认 0x08；bit0 STEP_EN，bit2 STEP_CLR（写 1 清步数后自动回 0）
 *   0x3C/0x3D STEP_COUNTER L/H；0x3B STEP_SRC bit[5:4] 状态 00 静坐 01 慢走 10 快走 11 跑步
 *   0x40 ACC_CONF  位：7 高性能, 6:4 BWP(010=NORM_AVG4), 3:0 ODR（0111=50Hz 1000=100Hz 1001=200Hz）
 *   0x41 ACC_RANGE FS[1:0]：00 ±2g, 01 ±4g, 10 ±8g, 11 ±16g
 *   0x42 GYR_CONF  位：7 高性能, 6 噪声优化(0), 5:4 BWP(10=NORM_AVG4), 3:0 ODR（25Hz=0110 … 200Hz=1001）
 *   0x43 GYR_RANGE FS[2:0]：000 ±2000, 001 ±1000, 010 ±500, 011 ±250, 100 ±125 dps
 *   0x4A SOFT_RST  写 0xA5 软复位
 *   0x7D PWR_CTRL  bit3 TEMP_EN, bit2 ACC_EN, bit1 GYR_EN；手册：先写 0x0E 等 10ms 再配别的
 *   0x7F SEG_SEL   特殊寄存器分页（0x83/0x8C/0x90），配完写回 0x00
 *
 * 实测两条（2026-12-23，C3 + 0x19）：
 *   1) 芯片关闭（PWR_CTRL=0）时写 ACC_CONF/ACC_RANGE 不生效（回读没变/被复位），
 *      必须像手册那样先开 0x0E，再配量程/速率（本驱动的顺序就是这样）。
 *   2) 4 个量程逐个试：静止时 |a| 按手册 16 位灵敏度（16384/8192/4096/2048 LSB/g）
 *      算出来都只有 0.47~0.49 g（range 0x00..0x03 分别 raw≈7820/3890/1990/985），
 *      统一 ×2 后是 0.95~0.97 g —— 说明这颗片实际灵敏度是手册表的一半（量程读数偏小一半）。
 *      所以下面 acc_lsb 用手册值的一半：±4g→4096、±8g→2048、±16g→1024 LSB/g。
 *      陀螺的灵敏度（手册 ±500dps→65.536 LSB/(°/s)）还没做过转动验证，先按手册值；
 *      如果转 90° 读出 180°，把 gyr_lsb 再减半。
 */
#pragma once

#include <stdbool.h>

#include "i2c_bus.h"

#define HXY42688_ADDR_MAIN     0x19   /* SDO/SA0 悬空或接高 */
#define HXY42688_ADDR_ALT      0x18   /* SDO/SA0 接地（会漏电，手册不推荐） */
#define HXY42688_WHO_AM_I_REG  0x01
#define HXY42688_WHO_AM_I_VAL  0x6A

typedef struct {
    i2c_dev_t i2c;
    bool ok;
    uint8_t whoami;
    uint8_t acc_sel;            /* 0=±4g 1=±8g 2=±16g */
    uint8_t gyr_sel;            /* 0=±250 1=±500 2=±1000 3=±2000 dps */
    uint8_t odr_sel;            /* 0=50Hz 1=100Hz 2=200Hz */
    float acc_lsb_per_g;
    float gyr_lsb_per_dps;
} hxy42688_t;

bool hxy42688_init(hxy42688_t *m, i2c_dev_t *dev);
bool hxy42688_configure(hxy42688_t *m, uint8_t acc_sel, uint8_t gyr_sel, uint8_t odr_sel);
bool hxy42688_read(hxy42688_t *m, float acc[3], float gyr[3]);
