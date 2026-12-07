/* 主机侧单测：直接 include 固件用的 sensor_conv.h，验位拼接/符号扩展/量程换算。
 * 编：gcc -std=c11 -Wall -Wextra -I../main host_test.c -lm -o host_test && ./host_test
 * 这些数字不是猜的：温度/压力原始值都按 BMP581 手册的定义反算出来。
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "sensor_conv.h"

static int fails;

static void near_f(const char *name, float got, float want, float tol)
{
    int ok = fabsf(got - want) <= tol;
    printf("%-42s got %12.5f  want %12.5f  %s\n", name, (double)got, (double)want,
           ok ? "OK" : "FAIL");
    if (!ok) fails++;
}

static void eq_i(const char *name, long got, long want)
{
    int ok = (got == want);
    printf("%-42s got %12ld  want %12ld  %s\n", name, got, want, ok ? "OK" : "FAIL");
    if (!ok) fails++;
}

int main(void)
{
    printf("== ICM-42688-P: ±8 g / ±500 dps，大端 16 位\n");
    eq_i("be16 {0x01,0x02} -> 258", icm_be16((const uint8_t[]){0x01, 0x02}), 258);
    eq_i("be16 {0xFF,0xFE} -> -2", icm_be16((const uint8_t[]){0xFF, 0xFE}), -2);
    near_f("accel +32767 -> g", icm_accel_raw_to_g(32767), 7.99976f, 0.001f);
    near_f("accel -32768 -> g", icm_accel_raw_to_g(-32768), -8.0f, 0.0001f);
    /* 静止 1 g 横放：X 轴读数应 ≈ 4096 LSB */
    near_f("accel 4096 -> g (1 g)", icm_accel_raw_to_g(4096), 1.0f, 0.0001f);
    near_f("gyro +32767 -> dps", icm_gyro_raw_to_dps(32767), 499.9847f, 0.001f);
    near_f("gyro -32768 -> dps", icm_gyro_raw_to_dps(-32768), -500.0f, 0.0001f);

    printf("\n== BMP-581: 温度 24 位有符号 1/65536 °C\n");
    /* 22.00 °C -> 22*65536 = 1441792 = 0x160000 */
    near_f("temp 22.00 °C", bmp_temp_c(bmp_s24(0x00, 0x00, 0x16)), 22.0f, 0.0001f);
    /* -5.50 °C -> -360448 -> 24 位 0xFA8000 */
    eq_i("s24 0xFA8000 -> -360448", bmp_s24(0x00, 0x80, 0xFA), -360448);
    near_f("temp -5.50 °C", bmp_temp_c(bmp_s24(0x00, 0x80, 0xFA)), -5.5f, 0.0001f);
    eq_i("s24 0x000000 -> 0", bmp_s24(0, 0, 0), 0);
    eq_i("s24 0x7FFFFF -> +8388607", bmp_s24(0xFF, 0xFF, 0x7F), 8388607);
    eq_i("s24 0x800000 -> -8388608", bmp_s24(0x00, 0x00, 0x80), -8388608);

    printf("\n== BMP-581: 压力 24 位无符号 1/64 Pa\n");
    /* 101325 Pa -> 6484800 = 0x62F340 */
    eq_i("u24 0x62F340 -> 6484800", (long)bmp_u24(0x40, 0xF3, 0x62), 6484800);
    near_f("press 101325 Pa", bmp_press_pa(bmp_u24(0x40, 0xF3, 0x62)), 101325.0f, 0.02f);
    /* 30 kPa 量程下限 -> 1920000 = 0x1D4C00 */
    near_f("press 30000 Pa", bmp_press_pa(bmp_u24(0x00, 0x4C, 0x1D)), 30000.0f, 0.02f);
    /* 一级台阶 16 cm：海平面 1 Pa ≈ 8.4 cm → 约 1.9 Pa 差，远大于 1/64 Pa 分辨率 */
    near_f("u24 max -> Pa", bmp_press_pa(bmp_u24(0xFF, 0xFF, 0xFF)), 262143.98f, 0.02f);

    printf("\n== 交叉校验：压力差 -> 高度差（stair.c 用的公式）\n");
    {
        /* 同一套公式复算一遍，确认 16 cm 台阶在 1013 hPa 下能产生可测的压差 */
        float p0 = 101325.0f, h = 0.16f;
        float p1 = p0 * powf(1.0f - h / 44330.0f, 5.255f);
        float dp = p0 - p1;
        float dcm = 0.16f * 100.0f;
        printf("16 cm 台阶 -> 压差 %.3f Pa，24 位分辨率 %.4f Pa，SNR %.0f 倍  %s\n",
               (double)dp, 1.0 / 64.0, (double)(dp * 64.0f), dp * 64.0f > 20 ? "OK" : "FAIL");
        if (!(dp * 64.0f > 20.0f)) fails++;
        (void)dcm;
    }

    printf("\n%s（%d 处失败）\n", fails ? "FAILED" : "ALL PASSED", fails);
    return fails ? 1 : 0;
}
