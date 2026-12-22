#include "stair.h"
#include <math.h>
#include <stdio.h>

static int run(int climb)
{
    stair_t s;
    stair_reset(&s);
    stair_set_param(15, 4608);   /* 楼层标定：一层→二层 46.08 Pa ÷ 24 级 = 每级 1.92 Pa */
    stair_set_param(16, 24);
    stair_calib_begin(0);
    unsigned t = 0;
    for (int k = 0; k < 200; ++k) {
        t += 10;
        if (!(k % 4)) stair_feed_pressure(&s, t, 101325.f);
        stair_feed_vertical(&s, t, 1.f);
    }
    for (int step = 0; step < 24; ++step) {
        for (int k = 0; k < 80; ++k) {
            float progress = fminf(k / 33.f, 1.f);
            float acc = k >= 8 && k < 26 ? 1.3f * sinf(3.141593f * (k - 8) / 18.f) : 0.f;
            t += 10;
            if (!(k % 4)) stair_feed_pressure(&s, t, 101325.f - climb * 1.92f * (step + progress));
            stair_feed_vertical(&s, t, 1.f + acc);
        }
    }
    printf("24 synthetic %s steps: IMU=%lu stair=%lu captured=%d\n", climb ? "uphill" : "flat", (unsigned long)s.steps, (unsigned long)s.stairs, stair_calib_count());
    /* 标定记录现在按「人体踏面」（气压逐级）记，平地没有台阶就没有记录 */
    int ok = s.steps == 24 && s.stairs == (climb ? 24 : 0) && stair_calib_count() == (climb ? 24 : 0);
    for (int i = 0; i < stair_calib_count(); ++i) {
        stair_calib_step_t step;
        ok &= stair_calib_get(i, &step) && step.peak_cg >= 70;
    }
    return ok;
}

int main(void)
{
    int up = run(1);
    int flat = run(0);
    return !(up && flat);
}
