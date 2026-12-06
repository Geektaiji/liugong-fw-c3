#include "stair.h"

#include <math.h>
#include <string.h>

#define PRESS_CAP        192          // 25 Hz × 7.7 s
#define PENDING_CAP      16
#define MIN_STEP_RISE_M  0.10f        // 一级踏步 16 cm 的六成
#define HALF_MIN_MS      100
#define HALF_MAX_MS      350
#define STAIR_HOLD_MS    6000
#define MAX_CONTRIB_M    0.35f
#define MIN_PEAK_GAP_MS  300
#define THR_FLOOR        0.55f        // 自适应阈值的下限（g）
#define THR_RATIO        0.55f
#define LIN_WIN_MS       1000

static uint32_t s_ts[PRESS_CAP];
static float    s_h[PRESS_CAP];
static int      s_written;

static int32_t  s_pend[PENDING_CAP];
static int      s_pend_n;

static float p0_pa;
static stair_t *g_s;   /* 当前实例（单实例，简化传参） */

void stair_reset(stair_t *s)
{
    g_s = s;
    memset(s, 0, sizeof(*s));
    s->step_interval_ms = 600;
    s_written = 0;
    s_pend_n = 0;
    p0_pa = 0;
}

void stair_rebase_baro(void)
{
    p0_pa = 0;
    s_written = 0;
    s_pend_n = 0;
}

void stair_clear_session(stair_t *s)
{
    stair_reset(s);
}

/* ---------- 气压历史 ---------- */

static float height_at(uint32_t t_ms)
{
    float before_h = NAN, after_h = NAN;
    int32_t before_t = INT32_MIN, after_t = INT32_MAX;
    for (int k = 0; k < s_written && k < PRESS_CAP; k++) {
        int i = (s_written - 1 - k);
        uint32_t ts = s_ts[i];
        if ((int32_t)ts <= (int32_t)t_ms && (int32_t)ts > before_t) { before_t = (int32_t)ts; before_h = s_h[i]; }
        if ((int32_t)ts >= (int32_t)t_ms && (int32_t)ts < after_t) { after_t = (int32_t)ts; after_h = s_h[i]; }
    }
    if (isnan(before_h) || isnan(after_h)) return NAN;
    if (after_t == before_t) return before_h;
    float f = (float)((int32_t)t_ms - before_t) / (float)(after_t - before_t);
    return before_h + f * (after_h - before_h);
}

static void classify(int32_t step_ms)
{
    /* 还没喂过气压，什么也不判 */
    if (s_written == 0) return;

    uint32_t half = g_s->step_interval_ms / 2;
    if (half < HALF_MIN_MS) half = HALF_MIN_MS;
    if (half > HALF_MAX_MS) half = HALF_MAX_MS;

    float ha = height_at((uint32_t)(step_ms - (int32_t)half));
    float hb = height_at((uint32_t)(step_ms + (int32_t)half));
    if (isnan(ha) || isnan(hb)) return;

    float rise = hb - ha;
    bool stair = rise >= MIN_STEP_RISE_M;

    if (stair) {
        if (g_s->stairs > 0 && (uint32_t)step_ms - g_s->stair_prev_ms <= STAIR_HOLD_MS) {
            g_s->stair_ms += (uint32_t)step_ms - g_s->stair_prev_ms;
        }
        g_s->stair_prev_ms = (uint32_t)step_ms;
        g_s->stairs++;
        g_s->climb_m += (rise > MAX_CONTRIB_M ? MAX_CONTRIB_M : rise);
        g_s->in_stair = true;
    }

    g_s->hist[g_s->hist_n % 10] = stair ? 1 : 0;
    g_s->hist_n++;
    int n = g_s->hist_n < 10 ? g_s->hist_n : 10;
    int hit = 0;
    for (int i = 0; i < n; i++) hit += g_s->hist[i];
    g_s->conf = (uint8_t)(hit * 100 / n);
}

static void drain_pending(uint32_t now_ms)
{
    if (s_pend_n == 0) return;
    uint32_t half = g_s->step_interval_ms / 2;
    if (half < HALF_MIN_MS) half = HALF_MIN_MS;
    if (half > HALF_MAX_MS) half = HALF_MAX_MS;
    uint32_t need = half + 60;

    while (s_pend_n > 0 && (uint32_t)(now_ms - (uint32_t)s_pend[0]) >= need) {
        int32_t t = s_pend[0];
        memmove(&s_pend[0], &s_pend[1], sizeof(int32_t) * (size_t)(s_pend_n - 1));
        s_pend_n--;
        classify(t);
    }
}

void stair_feed_pressure(stair_t *s, uint32_t ms, float pa)
{
    g_s = s;
    if (!(pa > 30000.0f && pa < 120000.0f)) return;

    if (p0_pa <= 0) p0_pa = pa;                       // 只取差分，绝对基准无所谓
    float hpa = pa / 100.0f;
    float p0h = p0_pa / 100.0f;
    float h = 44330.0f * (1.0f - powf(hpa / p0h, 1.0f / 5.255f));

    s_ts[s_written % PRESS_CAP] = ms;
    s_h[s_written % PRESS_CAP] = h;
    s_written++;
    s->baro_ok = true;

    if (s->stairs > 0 && ms - s->stair_prev_ms > STAIR_HOLD_MS) s->in_stair = false;
    drain_pending(ms);
}

/* ---------- 加速度与步检测 ---------- */

void stair_feed_accel(stair_t *s, uint32_t ms, float ax, float ay, float az)
{
    g_s = s;
    float mag = sqrtf(ax * ax + ay * ay + az * az);
    if (!s->grav_init) { s->grav_lp = mag; s->grav_init = true; }
    s->grav_lp = 0.9f * s->grav_lp + 0.1f * mag;      // 重力（|a| 的慢分量）
    float lin = mag - s->grav_lp;

    /* 1 s 内的峰值，用来做自适应阈值：轻走重走都不用调参 */
    if (lin > s->lin_max || ms - s->lin_max_ms > LIN_WIN_MS) {
        s->lin_max = lin;
        s->lin_max_ms = ms;
    }
    float thr = THR_RATIO * s->lin_max;
    if (thr < THR_FLOOR) thr = THR_FLOOR;

    /* 三点局部极大 + 最小步间隔 */
    bool peak = s->lin_prev1 > s->lin_prev2 && s->lin_prev1 >= lin
                && s->lin_prev1 > thr
                && (s->last_peak_ms == 0 || ms - s->last_peak_ms >= MIN_PEAK_GAP_MS);
    s->lin_prev2 = s->lin_prev1;
    s->lin_prev1 = lin;
    if (!peak) return;

    if (s->last_peak_ms != 0) {
        uint32_t dt = ms - s->last_peak_ms;
        if (dt >= 250 && dt <= 2000) s->step_interval_ms = (s->step_interval_ms * 7 + dt * 3) / 10;
    }
    s->last_peak_ms = ms;
    s->steps++;

    if (s_pend_n < PENDING_CAP) s_pend[s_pend_n++] = (int32_t)ms;
    drain_pending(ms);

    if (s->stair_ms > 0) {
        uint32_t cad = (uint32_t)s->stairs * 60000U / s->stair_ms;
        s->cadence = cad > 255 ? 255 : (uint8_t)cad;
    }
}
