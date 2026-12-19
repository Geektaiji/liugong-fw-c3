#pragma once
#include <stdbool.h>
#include <math.h>

typedef struct {
    bool ready;
    float cal_time, bias[3], up[3], variance[3], rate[3], yaw;
} vofa_kalman_t;

/* Gyro-rate random walk: Q scales with elapsed time, R with measured axis noise.
 * Bias is estimated only during the startup still period, never during motion.
 * yaw tracks rotation about gravity relative to startup, not compass heading.
 */
static inline bool vofa_kalman_step(vofa_kalman_t *s, const float a[3],
                                   const float g[3], float dt)
{
    if (!(dt > 0 && dt <= .05f)) {
        if (!s->ready) *s = (vofa_kalman_t){0};
        return s->ready;
    }
    float norm = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    float speed2 = g[0]*g[0] + g[1]*g[1] + g[2]*g[2];
    if (!isfinite(norm) || !isfinite(speed2)) return s->ready;
    bool gravity_ok = norm > .9f && norm < 1.1f;
    if (!s->ready) {
        if (!gravity_ok || speed2 >= 9.0f) {
            *s = (vofa_kalman_t){0};
            return false;
        }
        s->cal_time += dt;
        for (int i = 0; i < 3; ++i) {
            s->bias[i] += g[i] * dt;
            s->up[i] += a[i] / norm * dt;
        }
        if (s->cal_time < 2.0f) return false;
        float n = sqrtf(s->up[0]*s->up[0] + s->up[1]*s->up[1] + s->up[2]*s->up[2]);
        if (n < .98f * s->cal_time) {
            *s = (vofa_kalman_t){0};
            return false;
        }
        for (int i = 0; i < 3; ++i) {
            s->bias[i] /= s->cal_time;
            s->up[i] /= n;
        }
        s->ready = true;
        return true;
    }
    float vertical = 0;
    for (int i = 0; i < 3; ++i) {
        const float r = i == 2 ? .16f : .0025f; /* (deg/s)^2 */
        s->variance[i] += .40f * dt;
        float gain = s->variance[i] / (s->variance[i] + r);
        s->rate[i] += gain * (g[i] - s->bias[i] - s->rate[i]);
        s->variance[i] *= 1.0f - gain;
    }
    /* Propagate gravity in sensor coordinates with gyro, correct from accel
     * only when its magnitude is close to 1 g. Project onto local vertical. */
    const float rad = .017453293f;
    float cross[3] = {
        s->up[1]*s->rate[2] - s->up[2]*s->rate[1],
        s->up[2]*s->rate[0] - s->up[0]*s->rate[2],
        s->up[0]*s->rate[1] - s->up[1]*s->rate[0],
    };
    for (int i = 0; i < 3; ++i) {
        s->up[i] += cross[i] * dt * rad;
        if (gravity_ok) s->up[i] += (a[i]/norm - s->up[i]) * dt * 2.0f;
    }
    float n = sqrtf(s->up[0]*s->up[0] + s->up[1]*s->up[1] + s->up[2]*s->up[2]);
    if (n < .5f) return true;
    for (int i = 0; i < 3; ++i) {
        s->up[i] /= n;
        vertical += s->up[i] * s->rate[i];
    }
    s->yaw += vertical * dt;
    return true;
}
