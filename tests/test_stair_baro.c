/* 主机侧单测：气压逐级台阶计数（App 上报用的 stairs/climb）。
 *
 * 现实模型：人爬楼时每上一级 16.7 cm（1013 hPa 下 ≈ 0.02 hPa）；
 * 单腿佩戴时 IMU 步峰只在这条腿上（隔一级一次），但气压计反映的是身体升降，
 * 应该把双脚踩过的每一级都数到。用合成楼梯验证：
 *   1) 24 级、单腿步态（二级一个步峰） → 24 级
 *   2) 24 级、双腿步态（每级一个步峰） → 24 级
 *   3) 慢上（1.4 s/级）与快上（0.38 s/级）→ 都 24 级
 *   4) 平地走（有步峰、气压带 0.4 Pa 摆动）→ 0 级
 *   5) 电梯（平滑升降 12 m、无步峰）→ 0 级
 *   6) 下楼（气压上升 + 有步峰）→ 0 级
 *   7) 没有 IMU 数据时只靠气压也能数
 * 编译：gcc -std=c11 -Wall -Wextra -I../main test_stair_baro.c ../main/stair.c -lm -o test_stair_baro
 */
#include "stair.h"
#include <math.h>
#include <stdio.h>

#define STAIRS 24
#define RISER_M 0.167f

static int fails;

static void check(const char *name, long got, long want)
{
    int ok = got == want;
    printf("  %-46s got %5ld want %5ld  %s\n", name, got, want, ok ? "OK" : "FAIL");
    if (!ok) fails++;
}

typedef struct {
    int period_ms;        /* 一级用时 */
    int step_every;       /* 每几级给一个 IMU 步峰（单腿=2，双腿=1，0=没有步峰） */
    int has_imu;          /* 是否喂加速度（0 = 没有 IMU） */
    float noise_pa;       /* 气压噪声幅度（均匀） */
    float swing_m;        /* 摆腿/走路带来的高度摆动幅度（m） */
    int flat;             /* 平地走：不升高，只有摆动 */
    int down;             /* 下楼：每级反向 -RISER_M */
    float elevator_m;     /* >0：电梯——6 s 平滑上升这么多米，无步峰 */
} scene_t;

static uint32_t rng_state = 12345;
static float rnd(void)   /* 0..1 均匀 */
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return (float)(rng_state >> 8) / (float)(1u << 24);
}

/* 跑一段：先静置 2 s，再走 STAIRS 级 */
static void climb_run(stair_t *s, const scene_t *sc, uint32_t *t_out)
{
    const uint32_t t_sample = 10;        /* 100 Hz 主循环 */
    const int press_every = 5;           /* 50 ms 一次气压（20 Hz） */
    uint32_t t = *t_out;
    float h = 0.0f;                      /* 当前高度（m） */

    stair_reset(s);
    /* 静置 2 s */
    for (int k = 0; k < 200; k++) {
        t += t_sample;
        if (k % press_every == 0) stair_feed_pressure(s, t, 101325.0f - h * 12.0f);
        if (sc->has_imu) stair_feed_vertical(s, t, 1.0f);
    }

    if (sc->elevator_m > 0.0f) {
        /* 电梯：6 s 内平滑上升 elevator_m，站着不动（没有步峰） */
        int n = 6000 / (int)t_sample;
        for (int k = 0; k < n; k++) {
            t += t_sample;
            h = sc->elevator_m * ((float)k / (float)n);
            float pa = 101325.0f - h * 12.0f;
            if (sc->noise_pa > 0.0f) pa += (rnd() * 2.0f - 1.0f) * sc->noise_pa;
            if (k % press_every == 0) stair_feed_pressure(s, t, pa);
            if (sc->has_imu) stair_feed_vertical(s, t, 1.0f);
        }
        *t_out = t;
        return;
    }

    for (int step = 0; step < STAIRS; step++) {
        for (int k = 0; k < sc->period_ms / (int)t_sample; k++) {
            float phase = (float)k * (float)t_sample / (float)sc->period_ms;
            t += t_sample;
            /* 高度：前 45% 的时间完成这一级，其余时间平台 */
            float ramp = phase < 0.45f ? phase / 0.45f : 1.0f;
            if (sc->flat) h = sc->swing_m * sinf(6.2832f * phase * 2.0f);
            else h = (sc->down ? -1.0f : 1.0f) * RISER_M * (step + ramp);
            if (!sc->flat && sc->swing_m > 0.0f)
                h += sc->swing_m * sinf(6.2832f * phase * 2.0f);
            float pa = 101325.0f - h * 12.0f;   /* 12 Pa/m ≈ 1 hPa/8.3 m */
            if (sc->noise_pa > 0.0f) pa += (rnd() * 2.0f - 1.0f) * sc->noise_pa;
            if (k % press_every == 0) stair_feed_pressure(s, t, pa);
            if (sc->has_imu) {
                float acc = 0.0f;
                int g = sc->step_every;
                if (g > 0 && (step % g) == 0) {
                    float pk = phase / 0.45f;
                    if (pk >= 0.1f && pk <= 0.3f) acc = 1.3f * sinf(3.141593f * (pk - 0.1f) / 0.2f);
                }
                stair_feed_vertical(s, t, 1.0f + acc);
            }
        }
    }
    /* 到顶后站定 1.2 s：让最后一级也能结算 */
    for (int k = 0; k < 120; k++) {
        t += t_sample;
        if (k % press_every == 0) stair_feed_pressure(s, t, 101325.0f - h * 12.0f);
        if (sc->has_imu) stair_feed_vertical(s, t, 1.0f);
    }

    *t_out = t;
}

static void run_scene2(const char *name, const scene_t *sc, int want_stairs, int p1, int p2)
{
    stair_t s;
    uint32_t t = 0;
    stair_set_param(1, p1);
    stair_set_param(2, p2);
    stair_reset(&s);
    climb_run(&s, sc, &t);
    printf("%s\n", name);
    check("stairs", s.stairs, want_stairs);
    printf("       climb=%.2f m  conf=%u  stair_ms=%u  steps=%lu\n",
           s.climb_m, s.conf, (unsigned)s.stair_ms, (unsigned long)s.steps);
}

static void run_scene(const char *name, const scene_t *sc, int want_stairs)
{
    run_scene2(name, sc, want_stairs, 10, 35);
}

int main(void)
{
    printf("== 气压逐级台阶计数 ==\n");
    scene_t base = { 600, 2, 1, 0.3f, 0.0f, 0, 0, 0.0f };
    scene_t sc;

    sc = base; sc.step_every = 2;
    run_scene("1) 24 级 · 单腿步态（隔一级一个步峰）", &sc, STAIRS);

    sc = base; sc.step_every = 1;
    run_scene("2) 24 级 · 双腿步态（每级一个步峰）", &sc, STAIRS);

    sc = base; sc.period_ms = 1400;
    run_scene("3a) 慢上 1.4 s/级", &sc, STAIRS);
    sc = base; sc.period_ms = 380;
    run_scene("3b) 快上 0.38 s/级", &sc, STAIRS);

    sc = base; sc.flat = 1; sc.swing_m = 0.05f;
    run_scene("4) 平地走（步峰 + 摆动 ±5 cm + 噪声 0.3 Pa）", &sc, 0);

    sc = base; sc.elevator_m = 12.0f;
    run_scene("5) 电梯：6 s 平滑上升 12 m（站着无步峰）", &sc, 0);

    sc = base; sc.down = 1;
    run_scene("6) 下楼 24 级（有步峰，气压往上）", &sc, 0);

    sc = base; sc.has_imu = 0;
    run_scene("7) 没有 IMU，只靠气压", &sc, STAIRS);

    /* 手机里旧的坏标定值（识别 7 cm、单步上限 13 cm）：台阶数要准，抬升不能被 13 cm 削平 */
    sc = base;
    run_scene2("8) 旧标定参数 p1=7 p2=13（应仍然数到 24 级、抬升≈4 m）", &sc, STAIRS, 7, 13);

    /* 楼层标定后：每级气压 = (一层→二层气压差) ÷ 级数，用回标定值后台阶数应与标定级数完全一致 */
    stair_set_param(15, 4810);   /* 24 级 × 2.004 Pa = 48.10 Pa */
    stair_set_param(16, 24);
    sc = base;
    run_scene("9) 楼层标定 ΔP=48.10Pa / 24级 → 按标定每级气压计数", &sc, STAIRS);
    stair_set_param(15, 0);
    stair_set_param(16, 0);

    printf("%s\n", fails ? "FAIL" : "PASS");
    return fails ? 1 : 0;
}
