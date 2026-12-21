#include "stair.h"

#include <math.h>
#include <string.h>

#define PRESS_CAP        192          // 25 Hz × 7.7 s
#define PENDING_CAP      16
#define LIN_WIN_MS       1000

/* 运行时可调参数（App → BLE 0x05 或开机从 NVS 装入） */
static float    s_min_rise_m    = 0.10f;   // id1 台阶识别高度
static float    s_max_contrib_m = 0.35f;   // id2 单步最大计入抬升
static uint32_t s_stair_hold_ms = 6000;    // id3 爬楼保持时间
static uint32_t s_half_max_ms   = 350;     // id4 取窗口最大半宽
static uint32_t s_half_min_ms   = 100;     // id5 取窗口最小半宽
static float    s_thr_floor     = 0.55f;   // id6 计步阈值下限 (g)
static float    s_thr_ratio     = 0.55f;   // id7 计步动态阈值比例 (0..1)
static uint32_t s_min_gap_ms    = 300;     // id8 最小步间隔

bool stair_set_param(uint8_t id, uint16_t v)
{
    switch (id) {
    case 1: if (v < 3 || v > 40) return false;   s_min_rise_m = v / 100.0f; return true;
    case 2: if (v < 10 || v > 60) return false;  s_max_contrib_m = v / 100.0f; return true;
    case 3: if (v < 1000 || v > 30000) return false; s_stair_hold_ms = v; return true;
    case 4: if (v < 100 || v > 800) return false; s_half_max_ms = v; return true;
    case 5: if (v < 50 || v > 300) return false;  s_half_min_ms = v; return true;
    case 6: if (v < 20 || v > 150) return false;  s_thr_floor = v / 100.0f; return true;
    case 7: if (v < 20 || v > 100) return false;  s_thr_ratio = v / 100.0f; return true;
    case 8: if (v < 150 || v > 1500) return false; s_min_gap_ms = v; return true;
    default: return false;
    }
}

uint16_t stair_get_param(uint8_t id)
{
    switch (id) {
    case 1: return (uint16_t)(s_min_rise_m * 100.0f + 0.5f);
    case 2: return (uint16_t)(s_max_contrib_m * 100.0f + 0.5f);
    case 3: return (uint16_t)s_stair_hold_ms;
    case 4: return (uint16_t)s_half_max_ms;
    case 5: return (uint16_t)s_half_min_ms;
    case 6: return (uint16_t)(s_thr_floor * 100.0f + 0.5f);
    case 7: return (uint16_t)(s_thr_ratio * 100.0f + 0.5f);
    case 8: return (uint16_t)s_min_gap_ms;
    default: return 0;
    }
}

void stair_set_min_rise(float m)
{
    if (m < 0.03f) m = 0.03f;
    if (m > 0.40f) m = 0.40f;
    s_min_rise_m = m;
}

float stair_get_min_rise(void) { return s_min_rise_m; }

static uint32_t s_ts[PRESS_CAP];
static float    s_h[PRESS_CAP];
static int      s_written;

static int32_t  s_pend[PENDING_CAP];
static float    s_pend_peak[PENDING_CAP];
static int      s_pend_n;

/* 标定录制 */
static stair_calib_step_t s_cal[STAIR_CALIB_CAP];
static int      s_cal_n;
static bool     s_cal_on;
static uint32_t s_cal_t0;
static uint32_t s_cal_prev_ms;
static float    s_cal_yaw;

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

static void classify(int32_t step_ms, float peak)
{
    /* 还没喂过气压，什么也不判 */
    if (s_written == 0) return;

    uint32_t half = g_s->step_interval_ms / 2;
    if (half < s_half_min_ms) half = s_half_min_ms;
    if (half > s_half_max_ms) half = s_half_max_ms;

    float ha = height_at((uint32_t)(step_ms - (int32_t)half));
    float hb = height_at((uint32_t)(step_ms + (int32_t)half));
    if (isnan(ha) || isnan(hb)) return;

    float rise = hb - ha;
    bool stair = rise >= s_min_rise_m;

    if (stair) {
        if (g_s->stairs > 0 && (uint32_t)step_ms - g_s->stair_prev_ms <= s_stair_hold_ms) {
            g_s->stair_ms += (uint32_t)step_ms - g_s->stair_prev_ms;
        }
        g_s->stair_prev_ms = (uint32_t)step_ms;
        g_s->stairs++;
        g_s->climb_m += (rise > s_max_contrib_m ? s_max_contrib_m : rise);
        g_s->in_stair = true;
    }

    if (s_cal_on && s_cal_n < STAIR_CALIB_CAP) {
        stair_calib_step_t *c = &s_cal[s_cal_n++];
        c->t_ms = (uint32_t)step_ms - s_cal_t0;
        c->rise_cm = (int16_t)lrintf(rise * 100.0f);
        float pk = peak;
        if (pk < 0) pk = 0;
        if (pk > 6.5f) pk = 6.5f;
        c->peak_cg = (uint16_t)lrintf(pk * 100.0f);
        c->gap_ms = (s_cal_prev_ms && (uint32_t)step_ms > s_cal_prev_ms)
                        ? (uint16_t)((uint32_t)step_ms - s_cal_prev_ms) : 0;
        c->yaw_ddeg = (int16_t)lrintf(s_cal_yaw * 10.0f);
        c->flags = stair ? 1 : 0;
        c->rsv = 0;
        s_cal_prev_ms = (uint32_t)step_ms;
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
    if (half < s_half_min_ms) half = s_half_min_ms;
    if (half > s_half_max_ms) half = s_half_max_ms;
    uint32_t need = half + 60;

    while (s_pend_n > 0 && (uint32_t)(now_ms - (uint32_t)s_pend[0]) >= need) {
        int32_t t = s_pend[0];
        float pk = s_pend_peak[0];
        memmove(&s_pend[0], &s_pend[1], sizeof(int32_t) * (size_t)(s_pend_n - 1));
        memmove(&s_pend_peak[0], &s_pend_peak[1], sizeof(float) * (size_t)(s_pend_n - 1));
        s_pend_n--;
        classify(t, pk);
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

    if (s->stairs > 0 && ms - s->stair_prev_ms > s_stair_hold_ms) s->in_stair = false;
    drain_pending(ms);
}

/* ---------- 加速度与步检测 ---------- */

/* 共用的步检测核心：raw = 加速度信号（|a| 模长，或姿态投影后的竖直分量，单位 g） */
static void feed_signal(stair_t *s, uint32_t ms, float raw)
{
    g_s = s;
    if (!s->grav_init) { s->grav_lp = raw; s->grav_init = true; }
    s->grav_lp = 0.9f * s->grav_lp + 0.1f * raw;      // 重力（信号的慢分量）
    float lin = raw - s->grav_lp;

    /* 1 s 内的峰值，用来做自适应阈值：轻走重走都不用调参 */
    if (lin > s->lin_max || ms - s->lin_max_ms > LIN_WIN_MS) {
        s->lin_max = lin;
        s->lin_max_ms = ms;
    }
    float thr = s_thr_ratio * s->lin_max;
    if (thr < s_thr_floor) thr = s_thr_floor;

    /* 三点局部极大 + 最小步间隔 */
    bool peak = s->lin_prev1 > s->lin_prev2 && s->lin_prev1 >= lin
                && s->lin_prev1 > thr
                && (s->last_peak_ms == 0 || ms - s->last_peak_ms >= s_min_gap_ms);
    s->lin_prev2 = s->lin_prev1;
    s->lin_prev1 = lin;
    if (!peak) return;

    if (s->last_peak_ms != 0) {
        uint32_t dt = ms - s->last_peak_ms;
        if (dt >= 250 && dt <= 2000) s->step_interval_ms = (s->step_interval_ms * 7 + dt * 3) / 10;
    }
    s->last_peak_ms = ms;
    s->steps++;

    if (s_pend_n < PENDING_CAP) {
        s_pend_peak[s_pend_n] = s->lin_prev1;
        s_pend[s_pend_n++] = (int32_t)ms;
    }
    drain_pending(ms);

    if (s->stair_ms > 0) {
        uint32_t cad = (uint32_t)s->stairs * 60000U / s->stair_ms;
        s->cadence = cad > 255 ? 255 : (uint8_t)cad;
    }
}

void stair_feed_accel(stair_t *s, uint32_t ms, float ax, float ay, float az)
{
    feed_signal(s, ms, sqrtf(ax * ax + ay * ay + az * az));
}

/* 姿态投影后的竖直加速度（单位 g，含 ~1 g 重力）：与安装方向无关的步检测输入 */
void stair_feed_vertical(stair_t *s, uint32_t ms, float vert_g)
{
    feed_signal(s, ms, vert_g);
}

/* ---------- 标定录制 ---------- */

void stair_calib_begin(uint32_t now_ms)
{
    s_cal_n = 0;
    s_cal_on = true;
    s_cal_t0 = now_ms;
    s_cal_prev_ms = 0;
}

void stair_calib_end(void) { s_cal_on = false; }

bool stair_calib_active(void) { return s_cal_on; }

int stair_calib_count(void) { return s_cal_n; }

bool stair_calib_get(int i, stair_calib_step_t *out)
{
    if (i < 0 || i >= s_cal_n || !out) return false;
    *out = s_cal[i];
    return true;
}

void stair_calib_set_yaw(float deg) { s_cal_yaw = deg; }
