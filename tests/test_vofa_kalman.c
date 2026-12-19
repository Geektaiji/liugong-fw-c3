#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "vofa_kalman.h"

int main(void)
{
    vofa_kalman_t s = {0};
    const float a[3] = {0, 0, 1};
    const float bias[3] = {0.1f, -0.2f, 0.6f};
    const float motion[3] = {0.1f, -0.2f, 60.6f};
    for (int i = 0; i < 100; ++i)
        assert(!vofa_kalman_step(&s, a, motion, .01f));
    for (int i = 0; i < 210; ++i)
        vofa_kalman_step(&s, a, bias, .01f);
    assert(s.ready && fabsf(s.yaw) < .01f);
    for (int i = 0; i < 200; ++i) {
        float noisy[3] = {bias[0], bias[1], bias[2] + ((i & 1) ? -.5f : .5f)};
        vofa_kalman_step(&s, a, noisy, .01f);
    }
    assert(fabsf(s.rate[2]) < .15f && fabsf(s.yaw) < .5f);
    float turn[3] = {bias[0], bias[1], bias[2]+30};
    for (int i = 0; i < 100; ++i) vofa_kalman_step(&s, a, turn, .01f);
    assert(s.yaw > 27 && s.yaw < 31);
    float before = s.yaw;
    assert(vofa_kalman_step(&s, a, turn, .5f));
    assert(s.yaw == before);
    vofa_kalman_t tilted = {0};
    const float side[3] = {1, 0, 0};
    for (int i = 0; i < 210; ++i) vofa_kalman_step(&tilted, side, bias, .01f);
    for (int i = 0; i < 100; ++i) vofa_kalman_step(&tilted, side, turn, .01f);
    assert(fabsf(tilted.yaw) < .01f);
    puts("PASS: calibration, noise, rotation, tilted axis, sample gap");
}
