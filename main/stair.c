#include "stair.h"

#include <math.h>
#include <string.h>

#define PRESS_CAP        192          // 25 Hz × 7.7 s
#define LIN_WIN_MS       1000

/* 气压逐级计数：用户实测每上一级 0.02 hPa ≈ 2 Pa ≈ 16.7 cm（1013 hPa 下 1 Pa ≈ 8.4 cm）。
 * 一段上升（自参考平台涨 4 cm 开始 → 最高点稳定/回落时结算）算一级；期间不要求每一步都有
 * IMU 步峰，所以单腿佩戴也能把双脚踩过的每一级都数到（不会再只有一半/单腿的数）。 */
#define ST_WALK_MS       3000         /* 近 3 s 内有 IMU 步峰才算"在走"，电梯/静置不计 */

/* 运行时可调参数（App → BLE 0x05 或开机从 NVS 装入） */
static float    s_min_rise_m    = 0.10f;   // id1 台阶识别高度
static float    s_max_contrib_m = 0.35f;   // id2 单步最大计入抬升
static uint32_t s_stair_hold_ms = 6000;    // id3 爬楼保持时间
static uint32_t s_half_max_ms   = 350;     // id4 取窗口最大半宽
static uint32_t s_half_min_ms   = 100;     // id5 取窗口最小半宽
static float    s_thr_floor     = 0.30f;   // id6 计步阈值下限 (g) —— 走路档
static float    s_thr_ratio     = 0.45f;   // id7 计步动态阈值比例 (0..1) —— 走路档
static uint32_t s_min_gap_ms    = 250;     // id8 最小步间隔 —— 走路档
static uint16_t s_dp_floor_cpa;   /* 楼层标定：一层→二层气压差，单位 0.01 Pa（0=未标定） */
static uint16_t s_floor_n;        /* 楼层标定：这一层固定台阶数（0=未标定） */

bool stair_set_param(uint8_t id, uint16_t v)
{
    switch (id) {
    case 1: if (v > 40) return false;   s_min_rise_m = v / 100.0f; return true;
    case 2: if (v < 10 || v > 60) return false;  s_max_contrib_m = v / 100.0f; return true;
    case 3: if (v < 1000 || v > 30000) return false; s_stair_hold_ms = v; return true;
    case 4: if (v < 100 || v > 800) return false; s_half_max_ms = v; return true;
    case 5: if (v < 50 || v > 300) return false;  s_half_min_ms = v; return true;
    case 6: if (v < 20 || v > 150) return false;  s_thr_floor = v / 100.0f; return true;
    case 7: if (v < 20 || v > 100) return false;  s_thr_ratio = v / 100.0f; return true;
    case 8: if (v < 150 || v > 1500) return false; s_min_gap_ms = v; return true;
    case 15: s_dp_floor_cpa = v; return true;                       /* 楼层标定：两层气压差 (0.01 Pa) */
    case 16: if (v > 100) return false; s_floor_n = v; return true; /* 楼层标定：这一层固定台阶数 */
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
    case 15: return s_dp_floor_cpa;
    case 16: return s_floor_n;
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
static unsigned s_write_pos;
static unsigned s_sample_count;

/* 气压逐级计数的状态 */
static float    s_hf;             /* 平滑后的相对高度（m） */
static bool     s_hf_init;
static float    s_ref_h;          /* 参考平台高度（当前最低平台）：下楼/漂移时跟着降，计数后重置 */
static float    s_hfr[128];       /* 平滑高度的环形历史（4 s @ 20 Hz 用 80 个） */
static uint32_t s_hfr_ms[128];
static unsigned s_hfr_pos, s_hfr_n;
static float    s_last_peak_g;    /* 最近一个 IMU 步峰的幅度（g） */
static uint32_t s_last_peak_ms;   /* 最近一次 IMU 步峰（feed_signal 里更新） */
static bool     s_imu_seen;       /* 有没有在喂加速度（没有 IMU 时不做走动门控） */
static int      s_climb_est;      /* 本次上升段已数到第几级（段内，单调） */
static float    s_origin_h;       /* 这一段楼层的起点平台高度（楼层锚定用） */
static float    s_yaw_seg;        /* 本段开始时的累计转向角（度） */
static bool     s_yaw_init;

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
    s_write_pos = 0;
    s_sample_count = 0;
    p0_pa = 0;
    s_hf_init = false;
    s_ref_h = 0;
    s_hfr_pos = 0;
    s_hfr_n = 0;
    s_last_peak_g = 0;
    s_last_peak_ms = 0;
    s_imu_seen = false;
    s_climb_est = 0;
    s_origin_h = 0;
    s_yaw_seg = 0;
    s_yaw_init = false;
}

void stair_rebase_baro(void)
{
    p0_pa = 0;
    s_write_pos = 0;
    s_sample_count = 0;
    s_hf_init = false;
}

void stair_clear_session(stair_t *s)
{
    stair_reset(s);
}

/* ---------- 气压逐级台阶计数 ---------- */

static void hist_push(bool stair)
{
    g_s->hist[g_s->hist_n % 10] = stair ? 1 : 0;
    g_s->hist_n++;
    int n = g_s->hist_n < 10 ? g_s->hist_n : 10;
    int hit = 0;
    for (int i = 0; i < n; i++) hit += g_s->hist[i];
    g_s->conf = (uint8_t)(hit * 100 / n);
}

/* 标定向导用：每结算一级（按人体踏面）记一条，rise = 这一级的抬升 */
static void calib_record(uint32_t ms, float rise_m, float peak_g)
{
    if (!s_cal_on || s_cal_n >= STAIR_CALIB_CAP) return;
    stair_calib_step_t *c = &s_cal[s_cal_n++];
    c->t_ms = (uint32_t)ms - s_cal_t0;
    c->rise_cm = (int16_t)lrintf(rise_m * 100.0f);
    float pk = peak_g < 0 ? 0 : (peak_g > 6.5f ? 6.5f : peak_g);
    c->peak_cg = (uint16_t)lrintf(pk * 100.0f);
    uint32_t gap = (s_cal_prev_ms && ms > s_cal_prev_ms) ? (uint32_t)ms - s_cal_prev_ms : 0;
    c->gap_ms = (uint16_t)(gap > 65535 ? 65535 : gap);
    c->yaw_ddeg = (int16_t)lrintf(s_cal_yaw * 10.0f);
    c->flags = 1;
    c->rsv = 0;
    s_cal_prev_ms = (uint32_t)ms;
}

/* 回到 back_ms 之前（或那一刻附近）的平滑高度；环形历史不够长返回 NAN */
static float hf_back(uint32_t ms, uint32_t back)
{
    uint32_t target = ms - back;
    for (unsigned k = 0; k < s_hfr_n; k++) {
        unsigned i = (s_hfr_pos + 128 - 1 - k) & 127;
        if ((int32_t)(s_hfr_ms[i] - target) <= 0) return s_hfr[i];
    }
    return NAN;
}

/* 每来一个气压采样（20 Hz）调一次。
 * 标定过的「一层→二层气压差 ÷ 固定台阶数」当作每级气压降，气压实时换算「现在在第几阶」：
 *   阶数 = round( (当前高度 − 起步平台高度) / 每级高度 )，只增不减（锁存），所以总台阶数不会被抖动带偏。
 * 气压降=上楼（计数），气压升=下楼（基准跟着降、本段计数归零，不计）；近 3 s 无 IMU 步峰（电梯/静置）不计；
 * 近 4 s 抬升不到 0.75 级（平地摆动）不计。陀螺掉头 ≥90° 认为到平台换了一段（见 stair_feed_yaw）。 */
static void baro_stair_tick(uint32_t ms, float h)
{
    if (!s_hf_init) {
        s_hf = h;
        s_hf_init = true;
        s_ref_h = h;
        s_origin_h = h;
        s_climb_est = 0;
        return;
    }
    s_hf += 0.50f * (h - s_hf);
    float hf = s_hf;
    s_hfr[s_hfr_pos] = hf;
    s_hfr_ms[s_hfr_pos] = ms;
    s_hfr_pos = (s_hfr_pos + 1) & 127;
    if (s_hfr_n < 128) s_hfr_n++;

    /* 每级高度：标定过用 (ΔP_层 ÷ N) 换算；没标定按 0.02 hPa ≈ 16.7 cm */
    float p0 = p0_pa > 0 ? p0_pa : 101325.0f;
    float m_per_pa = 44330.0f / (5.255f * p0);
    float step_pa = (s_dp_floor_cpa > 0 && s_floor_n > 0)
                        ? (float)s_dp_floor_cpa / 100.0f / (float)s_floor_n : 0.0f;
    float riser = step_pa > 0 ? step_pa * m_per_pa : 0.167f;
    bool have_floor = s_dp_floor_cpa > 0 && s_floor_n > 0;
    float floor_h = riser * (float)s_floor_n;

    /* 1) 平台：近 1.5 s 平滑高度起伏 ≤ 0.45 级（站稳 / 歇脚 / 到层）→ 结算并重锚 */
    {
        float mn = 1e9f, mx = -1e9f, sum = 0;
        int n = 0;
        for (unsigned k = 0; k < s_hfr_n; k++) {
            unsigned i = (s_hfr_pos + 128 - 1 - k) & 127;
            if ((uint32_t)(ms - s_hfr_ms[i]) > 1500) break;
            float v = s_hfr[i];
            if (v < mn) mn = v;
            if (v > mx) mx = v;
            sum += v;
            n++;
        }
        if (n >= 20 && (mx - mn) <= 0.45f * riser) {
            float mean = sum / (float)n;
            float dh = mean - s_origin_h;
            if (have_floor && dh >= 0.7f * floor_h) {
                /* 楼层锚定：到平台了，用「整层气压差 ÷ 级数」把总数钉到 层数×N，不靠逐级累加 */
                int fl = (int)lroundf(dh / floor_h);
                if (fl >= 1 && fabsf(dh / floor_h - (float)fl) <= 0.25f) {
                    uint16_t snap = (uint16_t)(fl * (int)s_floor_n);
                    g_s->stairs = snap;
                    g_s->climb_m = (float)fl * floor_h;
                }
            }
            if (have_floor && dh <= -0.7f * floor_h) s_origin_h = mean;  /* 下楼一层：起点跟着下移 */
            s_ref_h = mean;
            s_climb_est = 0;
            return;
        }
    }

    /* 2) 走动门控：近 3 s 无 IMU 步峰（电梯/静置）不计 */
    bool walking = !s_imu_seen || (s_last_peak_ms != 0 && (uint32_t)(ms - s_last_peak_ms) <= ST_WALK_MS);
    if (!walking) {
        s_ref_h = hf;
        s_climb_est = 0;
        return;
    }

    /* 3) 只在上升时数（气压升 = 下楼，不计）；原点平台不动 */
    if (hf <= s_ref_h) return;

    /* 4) 平地摆动门控：2 s 内涨不到 0.75 级说明不是台阶（只有新开一段时才查，段内沿用锁存） */
    if (s_climb_est == 0) {
        float past = hf_back(ms, 2000);
        if (isnan(past) || (hf - past) < 0.75f * riser) return;
    }

    int est = (int)lroundf((hf - s_ref_h) / riser);
    if (est <= s_climb_est) return;
    int add = est - s_climb_est;
    s_climb_est = est;

    uint32_t when = ms;
    if (g_s->stairs > 0 && (uint32_t)(when - g_s->stair_prev_ms) <= s_stair_hold_ms)
        g_s->stair_ms += (uint32_t)(when - g_s->stair_prev_ms);
    g_s->stair_prev_ms = when;
    g_s->stairs = (uint16_t)(g_s->stairs + add);
    g_s->climb_m += (float)add * riser;
    g_s->in_stair = true;
    hist_push(true);
    for (int i = 0; i < add; i++) calib_record(when, riser, s_last_peak_g);
    if (g_s->stair_ms > 0) {
        uint32_t cad = (uint32_t)g_s->stairs * 60000U / g_s->stair_ms;
        g_s->cadence = cad > 255 ? 255 : (uint8_t)cad;
    }
}

/* 陀螺累计转向角（度）：一次掉头（|Δ|≥90°）就当走到平台换方向了——本段结束，
 * 下一段从当前平台高度重新按级数数（总数继续累加）。 */
void stair_feed_yaw(float deg)
{
    if (!s_yaw_init) {
        s_yaw_init = true;
        s_yaw_seg = deg;
        return;
    }
    float d = deg - s_yaw_seg;
    if (d >= 180.0f) d -= 360.0f;
    if (d < -180.0f) d += 360.0f;
    if (fabsf(d) >= 90.0f) {
        s_yaw_seg = deg;
        if (g_s) g_s->flights++;   /* 只记「掉头次数/分段」；计数不再依赖陀螺，避免中途抖动重置 */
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

    s_ts[s_write_pos] = ms;
    s_h[s_write_pos] = h;
    s_write_pos = (s_write_pos + 1) % PRESS_CAP;
    if (s_sample_count < PRESS_CAP) s_sample_count++;
    s->baro_ok = true;

    if (s->stairs > 0 && ms - s->stair_prev_ms > s_stair_hold_ms) s->in_stair = false;
    baro_stair_tick(ms, h);
}

/* ---------- 加速度与步检测 ---------- */

/* 共用的步检测核心：raw = 加速度信号（|a| 模长，或姿态投影后的竖直分量，单位 g） */
static void feed_signal(stair_t *s, uint32_t ms, float raw)
{
    g_s = s;
    s_imu_seen = true;
    if (!s->grav_init) { s->grav_lp = raw; s->grav_init = true; s->grav_ms = ms; }
    /* 重力（信号的慢分量）：时间常数 100 ms；10 ms 喂一次 α=0.095（≈原来的 0.1），200 Hz 时 α≈0.049 */
    uint32_t gdt = (ms > s->grav_ms) ? (ms - s->grav_ms) : 10;
    if (gdt > 100) gdt = 100;
    s->grav_ms = ms;
    float ga = 1.0f - expf(-(float)gdt * 0.01f);
    s->grav_lp += ga * (raw - s->grav_lp);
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
    s_last_peak_ms = ms;
    s_last_peak_g = s->lin_prev1;
    s->steps++;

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
