/* BMP-581（Bosch 第 6 代气压计）：300~1250 hPa，相对精度 ±0.06 Pa。
 *
 * 和 SPL06-001 最大的区别：**不用读校准系数自己算**。BMP581 出厂把 NVM 系数
 * 用于片内补偿，0x1D 起 6 字节就是补偿后的结果：
 *   0x1D/1E/1F = 温度 XLSB/LSB/MSB，24 位有符号，LSB = 1/65536 °C
 *   0x20/21/22 = 压力 XLSB/LSB/MSB，24 位无符号，LSB = 1/64 Pa
 * 所以这个驱动比 spl06.c 短一个数量级，也不会出现"系数全 0 就报废"的情况。
 *
 * 寄存器依据 BST-BMP581-DS004 与 Bosch BMP5_SensorAPI / Zephyr bmp581：
 *   0x01 CHIP_ID        0x50 主地址片 / 0x51 副地址片
 *   0x28 STATUS         bit1 NVM_RDY
 *   0x7E CMD            0xB6 软复位（等 2 ms）
 *   0x36 OSR_CONFIG     TEMP_OS[2:0]  PRESS_OS[5:3]  PRESS_EN[6]
 *   0x37 ODR_CONFIG     ODR[6:2]  POWERMODE[1:0]  DEEP_DISABLE[7]
 *   0x27 INT_STATUS     bit0 DRDY  bit4 POR_SOFTRESET_COMPLETE
 * I2C 地址：SDO/CSB 决定 0x46（默认）或 0x47 —— 注意不是 SPL06 的 0x76/0x77。
 */
#pragma once

#include <stdbool.h>

#include "i2c_bus.h"

#define BMP581_ADDR     0x46
#define BMP581_ADDR_ALT 0x47
#define BMP581_CHIP_ID  0x50
#define BMP581_CHIP_ID_ALT 0x51

typedef struct {
    i2c_dev_t i2c;
    bool ok;
    uint8_t id;
    float last_pa;      /* 最近一次有效气压 */
    float last_tc;      /* 最近一次温度 */
    uint32_t bad_cnt;   /* 超量程被丢弃的次数，排查时看 */
} bmp581_t;

bool bmp581_init(bmp581_t *b, i2c_dev_t *dev);
/* 有新数据且量程合理返回 true 并更新 last_pa/last_tc；没新数据也返回 false（正常） */
bool bmp581_read(bmp581_t *b);
