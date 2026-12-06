/* 爬楼识别：加速度数步 + 气压（SPL06 25 Hz，比手机 5 Hz 细得多）判"这一级抬了多少"。
 * 判据与 App 里的 StairDetector 同源：每一步取 h(t+半窗) − h(t−半窗)，≥10 cm 记一级台阶；
 * 半窗跟着步周期走（0.10–0.35 s，气压采样率高所以能收得比手机紧）。 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    /* 对外读数 */
    uint32_t steps;        // 总步数（这只脚的）
    uint16_t stairs;       // 台阶数
    float climb_m;         // 台阶抬升之和
    uint32_t stair_ms;     // 爬楼用时（第一级到最后一级之间，不含歇脚）
    uint8_t cadence;       // 级/分
    uint8_t conf;          // 最近 10 步里判成台阶的比例 0-100
    bool in_stair;         // 当前是否在一段爬楼里
    bool baro_ok;          // 收到过有效气压

    /* 内部状态 */
    float grav_lp;
    bool grav_init;
    float lin_prev1, lin_prev2;
    uint32_t last_peak_ms;
    uint32_t step_interval_ms;
    uint32_t prev_step_ms;
    float lin_max;          // 自适应阈值的峰值窗
    uint32_t lin_max_ms;
    uint32_t stair_prev_ms;
    int hist[10];           // 最近 10 步：1 台阶 / 0 平地
    int hist_n;
} stair_t;

void stair_reset(stair_t *s);

/* 加速度采样（建议 100 Hz）。会自己判步，判定为一步时内部调用 step 处理 */
void stair_feed_accel(stair_t *s, uint32_t ms, float ax, float ay, float az);

/* 气压采样（建议 20–30 Hz），单位 Pa。内部负责补历史窗口、按步判定 */
void stair_feed_pressure(stair_t *s, uint32_t ms, float pa);

/* 会话清零（按键短按 / App 命令 0x02） */
void stair_clear_session(stair_t *s);

/* 气压基准复位（App 命令 0x04）：下一次采样成为新的零点，不清计数 */
void stair_rebase_baro(void);
