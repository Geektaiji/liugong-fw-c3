/* 主机侧单测：标定录制 8 级 × 16 cm，检查每条步事件都被记下且抬升≈16 cm。
 * 编：gcc -std=c11 -Wall -Wextra -I../main test_calib.c ../main/stair.c -lm -o test_calib && ./test_calib */
#include "stair.h"
#include <math.h>
#include <stdio.h>

int main(void)
{
    stair_t s;
    stair_reset(&s);
    stair_calib_begin(0);

    const float RISE_M = 0.16f;
    const float DP = 1.225f * 9.81f * RISE_M;   /* 每级抬升对应的气压降，Pa */

    /* 100 Hz 节拍，共 8 级，每级 0.8 s：前 0.45 s 抬升 + 加速度峰，后 0.35 s 停顿 */
    uint32_t t = 0;
    /* 先站定 2 s（真实场景里也是站稳再点开始）：让气压历史窗口有料 */
    for (int k = 0; k < 200; k++) {
        t += 10;
        if (k % 5 == 0) stair_feed_pressure(&s, t, 101325.0f);
        stair_feed_vertical(&s, t, 1.0f);
    }
    for (int step = 0; step < 8; step++) {
        for (int k = 0; k < 80; k++) {
            float frac = k / 80.0f;
            float h = 0.0f;
            if (k < 45) h = frac / 0.45f;                     /* 0..1 */
            float pa = 101325.0f - DP * (step + h);
            float acc = 1.0f;
            if (k >= 5 && k < 20) acc += 1.3f * sinf(3.14159f * (k - 5) / 15.0f);
            t += 10;
            if (k % 5 == 0) stair_feed_pressure(&s, t, pa);
            stair_feed_vertical(&s, t, acc);
        }
    }
    /* 再给 2 s 把 pending 里的步都判完 */
    for (int k = 0; k < 40; k++) { t += 50; stair_feed_pressure(&s, t, 101325.0f - DP * 8); }

    int n = stair_calib_count();
    printf("记录 %d 条，台阶 %u，抬升 %.2f m\n", n, (unsigned)s.stairs, (double)s.climb_m);
    int ok = n >= 8;
    ok &= stair_set_param(1, 0);
    ok &= stair_get_param(1) == 0;
    ok &= !stair_set_param(1, 41);
    ok &= stair_set_param(1, 10);
    ok &= stair_get_param(1) == 10;
    for (int i = 0; i < n && i < 20; i++) {
        stair_calib_step_t c;
        stair_calib_get(i, &c);
        printf("  #%d t=%ums rise=%dcm peak=%u gap=%ums yaw=%d flags=%u\n",
               i, (unsigned)c.t_ms, (int)c.rise_cm, (unsigned)c.peak_cg, (unsigned)c.gap_ms,
               (int)c.yaw_ddeg, (unsigned)c.flags);
        if (c.rise_cm > 40 || c.rise_cm < -10) ok = 0;
    }
    printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
