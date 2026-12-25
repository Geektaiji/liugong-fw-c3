/* 爬楼识别：气压计（BMP-581 20 Hz）逐级台阶计数。
 * 每上一级台阶气压降 ~0.02 hPa（16–17 cm）；按"参考平台 → 下降段 → 稳定/回升"结算一级，
 * 气压反映的是身体的升降，双脚各上一级都算（不再依赖单腿 IMU 步态去门控，也不会只数到一只脚）。
 * 加速度只负责数步（steps）和判断人是否在走动（近 3 s 有 IMU 步峰才计台阶，电梯/静置不计）。 */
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
    uint32_t grav_ms;        // 上次喂数时刻（grav_lp 用时间常数，不写死 100 Hz）
    uint32_t stair_prev_ms;
    int hist[10];           // 最近 10 步：1 台阶 / 0 平地
    int hist_n;
    uint8_t flights;        // 本段爬楼里陀螺检测到几次掉头（到平台换段）
} stair_t;

void stair_reset(stair_t *s);

/* 加速度采样（建议 100 Hz）。会自己判步，判定为一步时内部调用 step 处理 */
void stair_feed_accel(stair_t *s, uint32_t ms, float ax, float ay, float az);

/* 姿态投影后的竖直加速度（单位 g，含 ~1 g 重力）—— 与 stair_feed_accel 二选一喂 */
void stair_feed_vertical(stair_t *s, uint32_t ms, float vert_g);

/* 气压采样（建议 20–30 Hz），单位 Pa。内部负责补历史窗口、按步判定 */
void stair_feed_pressure(stair_t *s, uint32_t ms, float pa);

/* 会话清零（按键短按 / App 命令 0x02） */
void stair_clear_session(stair_t *s);

/* 气压基准复位（App 命令 0x04）：下一次采样成为新的零点，不清计数 */
void stair_rebase_baro(void);

/* 运行时可调参数（id 见 stair.c 的 stair_param 表；单位是整数，带默认值和范围）：
 *   1 台阶识别高度 cm        3..40     默认 10
 *   2 单步最大计入抬升 cm   10..60     默认 35   （挡气压尖峰）
 *   3 爬楼保持 ms          1000..30000 默认 6000 （最后一级后多久还算正在爬楼/同段）
 *   4 取窗口最大半宽 ms     100..800   默认 350
 *   5 取窗口最小半宽 ms      50..300   默认 100
 *   6 计步阈值下限 0.01g    20..150    默认 55
 *   7 计步动态阈值比例 %    20..100    默认 55   （thr = max(下限, 比例×近1s峰值)）
 *   8 最小步间隔 ms         150..1500  默认 300
 * 返回 false 表示 id 未知或超范围。 */
bool stair_set_param(uint8_t id, uint16_t v);
uint16_t stair_get_param(uint8_t id);
void stair_set_min_rise(float m);      /* 等价于 id=1，单位米 */
float stair_get_min_rise(void);

/* ── 标定录制（App 标定向导用）────────────────────────────────
 * 记录会话里的每一次"步事件"（不论当下参数是否判成台阶），
 * 由 App 按用户填的台阶数反算参数，并用同一段数据回放校验。
 * 一条 14 字节，小端，和 main.c 的 0xCA 标定帧一一对应。 */
#define STAIR_CALIB_CAP 160

typedef struct __attribute__((packed)) {
    uint32_t t_ms;       /* 距标定开始的时间，ms */
    int16_t  rise_cm;    /* 这一步的抬升，有符号，cm */
    uint16_t peak_cg;    /* 该步加速度峰值，0.01g */
    uint16_t gap_ms;     /* 与上一步的间隔；第一步为 0 */
    int16_t  yaw_ddeg;   /* 该步时刻的累计转向角，0.1° */
    uint8_t  flags;      /* bit0: 当前参数下判为台阶 */
    uint8_t  rsv;
} stair_calib_step_t;

void stair_calib_begin(uint32_t now_ms);
void stair_calib_end(void);
bool stair_calib_active(void);
int  stair_calib_count(void);
bool stair_calib_get(int i, stair_calib_step_t *out);
void stair_calib_set_yaw(float deg);   /* main 每 10 ms 更新一次累计转向角 */
void stair_feed_yaw(float deg);        /* 累计转向角（度）：掉头 ≥90° 当作到平台换段 */
