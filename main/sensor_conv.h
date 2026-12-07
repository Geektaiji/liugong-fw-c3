/* 传感器原始值 → 物理量的纯换算（不依赖 ESP-IDF，主机上也能编译跑单测）。
 * 数值依据：
 *   ICM-42688-P  ±8 g  → 32768 / 8    = 4096 LSB/g
 *                ±500 °/s → 32768 / 500 = 65.536 LSB/(°/s)
 *   BMP-581      温度 24 位有符号，LSB = 1/65536 °C（符号位在 bit23）
 *                压力 24 位无符号，LSB = 1/64 Pa
 *                出厂已用内部 NVM 系数补偿，直接换算是最终值，不要再套 SPL06 那套多项式。
 */
#pragma once

#include <stdint.h>

/* ---------------- ICM-42688-P ---------------- */

#define ICM_ACC_LSB_PER_G   4096.0f
#define ICM_GYR_LSB_PER_DPS 65.536f

/* 传感器数据寄存器是大端（INTF_CONFIG0.SENSOR_DATA_ENDIAN 默认 0） */
static inline int16_t icm_be16(const uint8_t *p)
{
    return (int16_t)(uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static inline float icm_accel_raw_to_g(int16_t raw)
{
    return (float)raw / ICM_ACC_LSB_PER_G;
}

static inline float icm_gyro_raw_to_dps(int16_t raw)
{
    return (float)raw / ICM_GYR_LSB_PER_DPS;
}

/* ---------------- BMP-581 ---------------- */

/* BMP581 三个数据寄存器按 XLSB → MSB 排列，拼出来才是 24 位值 */
static inline int32_t bmp_s24(uint8_t xlsb, uint8_t lsb, uint8_t msb)
{
    int32_t v = ((int32_t)msb << 16) | ((int32_t)lsb << 8) | (int32_t)xlsb;
    if (v & 0x00800000) v |= (int32_t)0xFF000000;   /* 24 位补码符号扩展 */
    return v;
}

static inline uint32_t bmp_u24(uint8_t xlsb, uint8_t lsb, uint8_t msb)
{
    return ((uint32_t)msb << 16) | ((uint32_t)lsb << 8) | (uint32_t)xlsb;
}

static inline float bmp_temp_c(int32_t raw)
{
    return (float)raw / 65536.0f;
}

static inline float bmp_press_pa(uint32_t raw)
{
    return (float)raw / 64.0f;
}
