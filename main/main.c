/*
 * 刘工计步 · 爬楼传感器固件（ESP32-C3 SuperMini）
 *
 * 两套传感器共一份代码，改下面两个开关即可：
 *   USE_ICM42688=1  → ICM-42688-P（±8 g / ±500 dps / 100 Hz）   0 → MPU-6050
 *   USE_BMP581 =1  → BMP-581（20 Hz / 32 倍，片内已补偿，无需校准系数）0 → SPL06-001
 * I2C 地址两套完全不同，别混：ICM42688 0x68（AP_AD0 接 3V3 是 0x69）、BMP581 0x46（0x47）；
 * 旧件 MPU-6050 0x68、SPL06-001 0x76（0x77）。
 *
 * 干什么：
 *   - 100 Hz 读 IMU 的加速度，用自适应峰值判定"迈了一步"（只用 |a| 模长，与安装方向无关）；
 *   - 20 Hz 读气压（Pa），取每一步前后 ±半步周期的高度差，≥ 阈值（默认 10 cm，App 可调）记一级台阶；
 *   - 台阶/楼层/爬楼用时/级每分/电量 打成 20 字节包，BLE notify 每秒一包给手机 App；
 *   - 按键（GPIO10）短按清零本次计数，长按 1 s 气压基准复位；LED（GPIO1）显示状态。
 *
 * 引脚：SDA=GPIO4  SCL=GPIO5  IMU INT=GPIO3(未用)  按键=GPIO10  LED=GPIO1  电池分压=GPIO0
 * 包格式与 App 的 StairPacket.java 一一对应，改格式两边必须一起改。
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "ble_svc.h"
#include "i2c_bus.h"
#include "stair.h"
#include "calibration_wire.h"
#include "attitude.h"

/* ---------------- 传感器选择 ---------------- */
/* 默认走新件；要编旧件（MPU-6050 + SPL06）用
 *   idf.py -DUSE_ICM42688=0 -DUSE_BMP581=0 build   */
#ifndef USE_ICM42688
#define USE_ICM42688 1
#endif
#ifndef USE_BMP581
#define USE_BMP581 1
#endif
/* VOFA+ 实时数据固件：只看波形，不开日志。编法见 main/CMakeLists.txt，输出 FireWater 文本帧：
 *   ax,ay,az,gx,gy,gz,|a|,roll,pitch\n   （单位 g / °/s / g / ° / °，约 100 Hz） */
#ifndef VOFA_OUTPUT
#define VOFA_OUTPUT 0
#endif
#ifndef VOFA_KALMAN
#define VOFA_KALMAN 0
#endif
#if VOFA_OUTPUT && VOFA_KALMAN
#include "vofa_kalman.h"
#endif

/* IMU 运行期自动认件：0x68 读 WHO_AM_I（两颗都在寄存器 0x75）：
 *   0x47 / 0x42 / 0x44 / 0x56 → ICM-42688-P / ICM-42605 / ICM-42686-P / IIM-42653（寄存器布局相同）
 *   0x68 / 0x70 / 0x71 → MPU 系列（6050 / 6500 / 9250）
 * 换传感器不用改 -DUSE_ICM42688 重新编译，直接跑。 */
#include "icm42688.h"
#include "mpu6050.h"
#include "hxy_icm42688.h"   /* 华轩阳 HXY 版 ICM-42688P（0x19/0x18，WHO_AM_I 0x01=0x6A，另一套寄存器表） */

typedef struct {
    icm42688_t icm;
    mpu_t mpu;
    hxy42688_t hxy;
    bool ok;
    uint8_t kind;        /* 0=没认到 1=ICM-42688-P 2=MPU 3=ICM-42605 4=ICM-42670-P 5=ICM-42688P(HXY) */
    uint8_t whoami;
} imu_t;

#define IMU_NAME       (g_imu.kind == 1 ? "ICM-42688-P" : \
                        (g_imu.kind == 2 ? "MPU-6050" : \
                        (g_imu.kind == 3 ? "ICM-42605" : \
                        (g_imu.kind == 4 ? "ICM-42670-P" : \
                        (g_imu.kind == 5 ? "ICM-42688P-HXY" : "IMU")))))
#define IMU_ADDR_MAIN  0x68
#define IMU_ADDR_ALT   0x69

#if USE_BMP581
#include "bmp581.h"
typedef bmp581_t baro_t;
#define BARO_NAME      "BMP-581"
#define BARO_ADDR_MAIN BMP581_ADDR
#define BARO_ADDR_ALT  BMP581_ADDR_ALT
#define baro_init(p, d) bmp581_init((p), (d))
#define baro_read(p)    bmp581_read((p))
#else
#include "spl06.h"
typedef spl06_t baro_t;
#define BARO_NAME      "SPL06-001"
#define BARO_ADDR_MAIN 0x76
#define BARO_ADDR_ALT  0x77
#define baro_init(p, d) spl06_init((p), (d))
#define baro_read(p)    spl06_read((p))
#endif

static const char *TAG = "step";

#define PIN_SDA 4
#define PIN_SCL 5
#define PIN_BTN 10
#define PIN_LED 1
#define PIN_VBAT 0
#define I2C_HZ 400000

/* 上电预检结果：内部下拉/上拉时的电平，-1 表示还没测；g_pf_short=1 表示 SDA/SCL 短接 */
static int g_pf_pd[2] = {-1, -1}, g_pf_pu[2] = {-1, -1}, g_pf_short = -1;
static int g_bb_ack[2] = {-1, -1};   /* 位操作探测 0x68/0x69 的 ACK：1=有 0=无 -1=没测 */

#define FLAG_IN_STAIR 0x01
#define FLAG_BARO_OK 0x02
#define FLAG_CHARGING 0x04
#define FLAG_NO_IMU 0x08
#define FLAG_NO_BARO 0x10
#define FLAG_STAIRS_PRESS 0x20   /* stairs 是气压逐级计数（每一级都算，App 不要再做单腿 2n+1） */

static stair_t g_stair;
static float g_yaw_deg;              /* 绕重力轴的累计转角（标定分段用） */
/* 原始数据录制（调试录数据用，20 Hz）：时间/气压/竖直加速度/|a|/转向角/标记/当前算法台阶数 */
#define RAW_CAP 1800                 /* 90 s @ 20 Hz */
typedef struct __attribute__((packed)) {
    uint32_t t_ms;
    int32_t  pa_c;                   /* 气压 Pa × 100 */
    int16_t  vert_mg;                /* 竖直加速度 mg（1/1000 g） */
    int16_t  mag_mg;                 /* 加速度模长 mg */
    int16_t  yaw_ddeg;               /* 累计转向角 0.1° */
    uint8_t  mark;                   /* 位图：打标记 */
    uint8_t  stairs8;                /* 当前算法台阶数低 8 位（对照用） */
} raw_rec_t;
static raw_rec_t g_raw_recs[RAW_CAP];
static volatile uint16_t g_raw_n;
static volatile bool g_raw_on;
static volatile uint16_t g_raw_total;
static bool g_raw_dump_on;
static uint16_t g_raw_idx, g_raw_token;
static volatile uint8_t g_raw_mark;
static volatile float g_raw_vert, g_raw_mag;
/* ---------- 原始 IMU 流（BLE 0xCE 帧；手机端可选订阅） ----------
 * RX 0x10 <u16 hz LE>：0 = 停，>0 = 开始（主循环 100 Hz 上限，实际总按 100 Hz 采）
 * 帧（小端）：[0]=0xCE [1]=seq [2]=n [3..6]=t0(ms,u32) [7..8]=气压 Pa/2(0=无)
 *   [9..10]=温度*100(i16) [11]=采样间隔 ms [12]=flags(0)
 *   [13..] n × {ax,ay,az (mg,i16), gx,gy,gz (0.1dps,i16)}
 * 一帧样本数按协商 MTU：n = (mtu-3-13)/12（MTU 247 → 19 个）；攒满 5 个或最老样本 30 ms 就发。
 * 和 1 Hz 的 0xA5 结果包并存（tag 不同，App 按首字节区分）。
 */
#define STREAM_TAG 0xCE
#define STREAM_HDR 13
#define STREAM_CAP 64
typedef struct { uint32_t t_ms; int16_t v[6]; } stream_smp_t;
static stream_smp_t g_stream_buf[STREAM_CAP];
static volatile uint8_t g_stream_head, g_stream_tail;
static volatile bool g_stream_on;
static volatile uint16_t g_stream_req_hz;
static volatile uint8_t g_stream_itv = 5;   /* 本帧样本间隔 ms（按请求速率抽取后） */
static uint8_t g_stream_seq;
static uint32_t g_st_pushed, g_st_sent, g_st_frames;
static float g_pa_lp;                /* 1 s 平滑气压（楼层标定取点用） */
static bool  g_pa_lp_init;
static float g_floor_mark[2];        /* 楼层标定：一层/二层气压 */
static bool  g_floor_mark_ok[2];
/* Only the sensor task mutates recording/dump state. */
typedef struct { uint8_t cmd; uint16_t token; } calib_cmd_t;
static QueueHandle_t g_calib_cmds;
static bool g_dump_on;
static int g_dump_idx;
static uint16_t g_dump_token;
static imu_t g_imu;
static baro_t g_baro;
static attitude_t g_att;

/* 参数 id9~14（存在 NVS "stair" 里，和 stair.c 的 id1~8 同一套表） */
static bool g_att_step = true;         /* id9  姿态投影计步 0/1 */
static float g_att_kp = 1.0f;          /* id10 姿态校正增益 (1/s) */
static bool g_att_bias_auto = true;    /* id11 陀螺零偏自动标定 0/1 */
static uint8_t g_imu_acc_sel = 1;      /* id12 0=±4g 1=±8g 2=±16g */
static uint8_t g_imu_gyr_sel = 1;      /* id13 0=±250 1=±500 2=±1000 3=±2000 dps */
static uint8_t g_imu_odr_sel = 1;      /* id14 0=50 1=100 2=200 Hz */

static bool imu_apply_cfg(void)
{
#if USE_ICM42688
    if (!g_imu.ok || g_imu.kind == 0 || g_imu.kind == 2) return true;   /* 还没认到 / MPU 不用这套 */
    if (g_imu.kind == 5)
        return hxy42688_configure(&g_imu.hxy, g_imu_acc_sel, g_imu_gyr_sel, g_imu_odr_sel);
    return icm42688_configure(&g_imu.icm, g_imu_acc_sel, g_imu_gyr_sel, g_imu_odr_sel);
#else
    return true;
#endif
}

static bool apply_stair_param(uint8_t id, uint16_t v)
{
    if (id <= 8 || id == 15 || id == 16) return stair_set_param(id, v);
    switch (id) {
    case 9:  g_att_step = v != 0; return true;
    case 10: g_att_kp = v / 100.0f; return true;
    case 11: g_att_bias_auto = v != 0; return true;
    case 12: g_imu_acc_sel = (uint8_t)v; return imu_apply_cfg();
    case 13: g_imu_gyr_sel = (uint8_t)v; return imu_apply_cfg();
    case 14: g_imu_odr_sel = (uint8_t)v; return imu_apply_cfg();
    default: return false;
    }
}
static i2c_dev_t g_imu_dev, g_baro_dev;
static adc_oneshot_unit_handle_t g_adc;
static volatile uint8_t g_batt = 100;
static uint8_t g_seq;
static volatile bool g_ble_ok;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* 传感器探测：先试主地址，不通再试备用地址。焊好线不用重烧固件，3 s 后自己认出来 */
static bool imu_read_any(imu_t *m, float a[3], float g[3])
{
    bool r = (m->kind == 5) ? hxy42688_read(&m->hxy, a, g)
           : (m->kind == 1 || m->kind == 3 || m->kind == 4) ? icm42688_read(&m->icm, a, g)
                                            : mpu_read(&m->mpu, a, g);
    m->ok = r;
    return r;
}

static bool imu_probe(void)
{
    g_imu.ok = false;
    g_imu.kind = 0;
    /* 主地址 0x68 → 备用 0x69（模块 AD0 上拉就是 0x69；新换的陀螺仪模块实测在 0x69） */
    static const uint8_t addrs[2] = { IMU_ADDR_MAIN, IMU_ADDR_ALT };
    for (int k = 0; k < 2; k++) {
        const uint8_t addr = addrs[k];
        if (i2c_dev_open(&g_imu_dev, addr, I2C_HZ) != ESP_OK) continue;
        if (!i2c_ping(&g_imu_dev)) continue;
        uint8_t id = 0;
        if (i2c_rd(&g_imu_dev, 0x75, &id, 1) != ESP_OK) {
            ESP_LOGW(TAG, "IMU 0x%02x 读 WHO_AM_I 失败", addr);
            continue;
        }
        ESP_LOGI(TAG, "IMU 0x%02x WHO_AM_I=0x%02x", addr, id);
        g_imu.whoami = id;
        if (ICM42688_ID_IS_ANY(id)) {   /* 含 ICM-42670-P(0x67) */
            g_imu.kind = (id == 0x42) ? 3 : (id == 0x67 ? 4 : 1);
            if (icm42688_init(&g_imu.icm, &g_imu_dev)) {
                g_imu.ok = true;
                ESP_LOGI(TAG, "IMU ok: %s WHO_AM_I=0x%02x @0x%02x", IMU_NAME, id, addr);
                if (k) ESP_LOGW(TAG, "%s 应答在备用地址 0x%02x", IMU_NAME, addr);
                return true;
            }
        } else if (id == 0x68 || id == 0x70 || id == 0x71) {
            g_imu.kind = 2;
            if (mpu_init(&g_imu.mpu, &g_imu_dev)) {
                g_imu.ok = true;
                ESP_LOGI(TAG, "IMU ok: MPU-6050 WHO_AM_I=0x%02x @0x%02x", id, addr);
                if (k) ESP_LOGW(TAG, "%s 应答在备用地址 0x%02x", IMU_NAME, addr);
                return true;
            }
        } else {
            ESP_LOGW(TAG, "0x%02x 上的 WHO_AM_I=0x%02x 不认识", addr, id);
        }
        g_imu.kind = 0;
    }

    /* 华轩阳 HXY 版 ICM-42688P：I2C 0x19/0x18，WHO_AM_I 在 0x01，寄存器表与正牌完全不同。
     * 放在 0x68/0x69 之后：正牌件先按原路径认，HXY 版再多试两个地址。 */
    static const uint8_t hxy_addrs[2] = { HXY42688_ADDR_MAIN, HXY42688_ADDR_ALT };
    for (int k = 0; k < 2; k++) {
        const uint8_t addr = hxy_addrs[k];
        if (i2c_dev_open(&g_imu_dev, addr, I2C_HZ) != ESP_OK) continue;
        if (!i2c_ping(&g_imu_dev)) continue;
        uint8_t id = 0;
        if (i2c_rd(&g_imu_dev, HXY42688_WHO_AM_I_REG, &id, 1) != ESP_OK) continue;
        ESP_LOGI(TAG, "IMU 0x%02x HXY WHO_AM_I(0x01)=0x%02x", addr, id);
        if (id != HXY42688_WHO_AM_I_VAL) {
            ESP_LOGW(TAG, "0x%02x 的 WHO_AM_I=0x%02x 不认识", addr, id);
            continue;
        }
        g_imu.whoami = id;
        g_imu.kind = 5;
        if (hxy42688_init(&g_imu.hxy, &g_imu_dev)) {
            g_imu.ok = true;
            ESP_LOGI(TAG, "IMU ok: %s WHO_AM_I=0x%02x @0x%02x", IMU_NAME, id, addr);
            return true;
        }
        g_imu.kind = 0;
    }

    ESP_LOGW(TAG, "IMU 0x68/0x69/0x19/0x18 都没有应答（接线或供电？）");
    return false;
}

static bool baro_probe(void)
{
    if (i2c_dev_open(&g_baro_dev, BARO_ADDR_MAIN, I2C_HZ) == ESP_OK &&
        baro_init(&g_baro, &g_baro_dev)) {
        return true;
    }
    if (i2c_dev_open(&g_baro_dev, BARO_ADDR_ALT, I2C_HZ) == ESP_OK &&
        baro_init(&g_baro, &g_baro_dev)) {
        ESP_LOGW(TAG, "%s 应答在备用地址 0x%02x", BARO_NAME, BARO_ADDR_ALT);
        return true;
    }
    return false;
}

/* ---------- LED ---------- */
static void led_task(void *arg)
{
    (void)arg;
    gpio_set_direction(PIN_LED, GPIO_MODE_OUTPUT);
    bool on = false;
    while (1) {
        bool has_sensor = g_imu.ok || g_baro.ok;
        if (!g_ble_ok) {                         // BLE 没起来：5 Hz 快闪，一眼区分
            gpio_set_level(PIN_LED, on = !on);
            vTaskDelay(pdMS_TO_TICKS(100));
        } else if (!has_sensor) {                       // 没有传感器：慢闪 2 次停一下，一眼看出没接好
            for (int i = 0; i < 2; i++) {
                gpio_set_level(PIN_LED, 1);
                vTaskDelay(pdMS_TO_TICKS(120));
                gpio_set_level(PIN_LED, 0);
                vTaskDelay(pdMS_TO_TICKS(180));
            }
            vTaskDelay(pdMS_TO_TICKS(1200));
        } else if (ble_connected()) {            // 已连接：常亮
            gpio_set_level(PIN_LED, 1);
            vTaskDelay(pdMS_TO_TICKS(200));
        } else {                                  // 广播中：1 Hz 短闪
            on = !on;
            gpio_set_level(PIN_LED, on);
            vTaskDelay(pdMS_TO_TICKS(80));
            gpio_set_level(PIN_LED, 0);
            vTaskDelay(pdMS_TO_TICKS(920));
        }
    }
}

/* ---------- 按键 ---------- */
static void btn_task(void *arg)
{
    (void)arg;
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_BTN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    int stable = 1, holds = 0;
    while (1) {
        int v = gpio_get_level(PIN_BTN);
        if (v == 0) {
            holds++;
            if (holds == 100) {                  // 按住 1 s：气压基准复位（挪了地方用得上）
                stair_rebase_baro();
                ESP_LOGI(TAG, "长按：气压基准复位");
            }
        } else if (stable == 0 && holds > 2 && holds < 100) {
            stair_clear_session(&g_stair);       // 短按：本次清零
            ESP_LOGI(TAG, "短按：本次计数清零");
        }
        stable = v;
        if (v == 1) holds = 0;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ---------- 电池 ---------- */
static void battery_update(void)
{
    int raw = 0;
    if (adc_oneshot_read(g_adc, ADC_CHANNEL_0, &raw) != ESP_OK) return;
    float v = raw / 4095.0f * 3.3f * 2.0f;        // 100k/100k 分压，量的是 VBAT
    if (v < 2.5f) { g_batt = 0; return; }         // 没接电池（USB 供电时也差不多）
    float pct = (v - 3.3f) / (4.2f - 3.3f) * 100.0f;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    g_batt = (uint8_t)pct;
}

/* ---------- 传感器 + 算法 ---------- */
static void calib_handle_commands(uint32_t t)
{
    calib_cmd_t req;
    while (g_calib_cmds && xQueueReceive(g_calib_cmds, &req, 0) == pdPASS) {
        if (req.cmd == 0x06) {
            g_dump_on = false;
            stair_clear_session(&g_stair);
            stair_rebase_baro();
            g_yaw_deg = 0;
            stair_calib_set_yaw(0);
            stair_calib_begin(t);
            ESP_LOGI(TAG, "命令：开始标定（清零 + 取零点 + 录制）");
        } else {
            if (req.cmd == 0x07) stair_calib_end();
            if (stair_calib_active()) continue;
            g_dump_idx = 0;
            g_dump_token = req.token;
            g_dump_on = true;
        }
    }
}

static void sensor_task(void *arg)
{
    (void)arg;
    uint32_t last_retry = 0, last_log = 0;
    bool scanned = false;

    while (1) {
        uint32_t t = now_ms();
        calib_handle_commands(t);

        /* 原始流要 >100 Hz 时临时把 ODR 抬到 200 Hz，停流恢复（不改 NVS 里用户存的 p14） */
        static uint8_t stream_odr_prev = 0xFF;
        if (g_stream_on && g_stream_req_hz > 100 && g_imu_odr_sel != 2 && g_imu.ok) {
            if (stream_odr_prev == 0xFF) stream_odr_prev = g_imu_odr_sel;
            g_imu_odr_sel = 2;
            imu_apply_cfg();
            ESP_LOGI(TAG, "原始流 >100 Hz：临时把 ODR 切到 200 Hz");
        } else if (!g_stream_on && stream_odr_prev != 0xFF) {
            g_imu_odr_sel = stream_odr_prev;
            stream_odr_prev = 0xFF;
            imu_apply_cfg();
            ESP_LOGI(TAG, "原始流停止：ODR 恢复 %u", (unsigned)g_imu_odr_sel);
        }

        /* 没找到的传感器每 3 s 重试一次：焊好线不用重新烧固件 */
        if ((!g_imu.ok || !g_baro.ok) && t - last_retry > 3000) {
            last_retry = t;
            if (!g_imu.ok && imu_probe()) imu_apply_cfg();
            if (!g_baro.ok) baro_probe();
            if (!scanned && (g_imu.ok || g_baro.ok)) {
                scanned = true;
                uint8_t found[8];
                int n = i2c_scan(found, 8);
                for (int i = 0; i < n; i++) ESP_LOGI(TAG, "I2C 上有设备 0x%02x", found[i]);
            }
            if (!g_imu.ok && !g_baro.ok) {
                ESP_LOGW(TAG, "还没认到传感器（IMU %s 0x%02x / 气压 %s 0x%02x）",
                         IMU_NAME, IMU_ADDR_MAIN, BARO_NAME, BARO_ADDR_MAIN);
                /* 两颗都没有时每 ~15 s 扫一次全总线并打印空闲电平，用来区分
                 * 「地址不对」和「SDA/SCL 接反 / 没供电 / 没上拉」 */
                static int diag_tick;
                if (++diag_tick % 5 == 1) {
                    uint8_t found[8];
                    int n = i2c_scan(found, 8);
                    if (n == 0) ESP_LOGW(TAG, "I2C 扫描 0x08~0x77 一个设备都没有");
                    for (int i = 0; i < n; i++) ESP_LOGI(TAG, "I2C 上有设备 0x%02x", found[i]);
                    ESP_LOGW(TAG, "总线空闲电平 SDA=%d SCL=%d（正常都应为 1）| 预检 SDA pd=%d pu=%d  SCL pd=%d pu=%d  互短=%d | 位操作 ACK 68=%d 69=%d",
                             gpio_get_level(PIN_SDA), gpio_get_level(PIN_SCL),
                             g_pf_pd[0], g_pf_pu[0], g_pf_pd[1], g_pf_pu[1], g_pf_short,
                             g_bb_ack[0], g_bb_ack[1]);
                }
            }
        }

        /* 加速度：主循环 5 ms = 200 Hz。ODR 50/100/200 → 每 4/2/1 次读一次当「新样本」喂算法，
         * 这样默认 ODR=100 时算法看到的节奏和改 5 ms 前完全一样（不会把重复样本喂进去）。 */
        if (g_imu.ok) {
            float a[3], g[3];
            if (imu_read_any(&g_imu, a, g)) {
                static uint8_t div_cnt;
                uint8_t div = g_imu_odr_sel == 0 ? 4 : (g_imu_odr_sel == 1 ? 2 : 1);
                bool new_smp = (++div_cnt % div) == 0;
                if (new_smp) {
                attitude_update(&g_att, t, a, g, g_att_kp, g_att_bias_auto);
                if (g_att.init) {
                    /* 绕重力轴积分转速 → 累计转向角，用来认「平台转弯」 */
                    float w = g[0] * g_att.ghat[0] + g[1] * g_att.ghat[1] + g[2] * g_att.ghat[2];
                    static uint32_t last_yaw_t;
                    float ydt = last_yaw_t ? (float)(t - last_yaw_t) * 0.001f : 0.01f;
                    if (ydt > 0.05f) ydt = 0.05f;
                    last_yaw_t = t;
                    g_yaw_deg += w * ydt;
                    stair_calib_set_yaw(g_yaw_deg);
                    stair_feed_yaw(g_yaw_deg);
                }
                if (g_att_step && g_att.init) {
                    /* 陀螺姿态把加速度投影到竖直方向：抗手里横向晃动/摆臂误计步 */
                    float vg = attitude_vertical_g(&g_att, a);
                    g_raw_vert = vg;
                    stair_feed_vertical(&g_stair, t, vg);
                } else {
                    stair_feed_accel(&g_stair, t, a[0], a[1], a[2]);
                    g_raw_vert = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
                }
                g_raw_mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
                if (g_stream_on) {                 /* 原始 IMU 入环形缓冲，report_task 组帧发 */
                    /* 按请求速率抽取：当前新样本率 = 200/div（ODR 50/100/200 → 50/100/200 Hz） */
                    static uint8_t sk_cnt;
                    uint16_t eff = (uint16_t)(200 / div);
                    uint16_t want = g_stream_req_hz ? g_stream_req_hz : eff;
                    uint16_t sk = eff / want;
                    if (sk < 1) sk = 1;
                    g_stream_itv = (uint8_t)(5 * sk);
                    if (++sk_cnt >= sk) {
                        sk_cnt = 0;
                        uint8_t nx = (uint8_t)(g_stream_head + 1);          /* 自由跑的 8 位计数，取模只用来索引 */
                        if ((uint8_t)(nx - g_stream_tail) < STREAM_CAP) {   /* head/tail 同为自由计数才能正确判满 */
                            stream_smp_t *ss = &g_stream_buf[g_stream_head % STREAM_CAP];
                            ss->t_ms = t;
                            ss->v[0] = (int16_t)lroundf(a[0] * 1000.0f);
                            ss->v[1] = (int16_t)lroundf(a[1] * 1000.0f);
                            ss->v[2] = (int16_t)lroundf(a[2] * 1000.0f);
                            ss->v[3] = (int16_t)lroundf(g[0] * 10.0f);
                            ss->v[4] = (int16_t)lroundf(g[1] * 10.0f);
                            ss->v[5] = (int16_t)lroundf(g[2] * 10.0f);
                            g_stream_head = nx;
                            g_st_pushed++;
                        }
                    }
                }
                }
#if VOFA_OUTPUT
                /* VOFA+ FireWater 文本帧：逗号分隔、\n 结尾，一行 9 通道 */
                float vroll = atan2f(a[1], a[2]) * 57.29578f;
                float vpitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * 57.29578f;
#if VOFA_KALMAN
                static vofa_kalman_t kf;
                static int64_t prev_us;
                const int64_t us = esp_timer_get_time();
                const float dt = prev_us ? (float)(us - prev_us) * 1e-6f : .01f;
                prev_us = us;
                const bool ready = vofa_kalman_step(&kf, a, g, dt);
                printf("%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%d\n",
                       (double)a[0], (double)a[1], (double)a[2],
                       (double)g[0], (double)g[1], (double)g[2],
                       (double)sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]),
                       (double)vroll, (double)vpitch,
                       (double)kf.rate[0], (double)kf.rate[1], (double)kf.rate[2],
                       (double)kf.yaw, ready ? 1 : 0);
#else
                printf("%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.1f,%.1f\n",
                       (double)a[0], (double)a[1], (double)a[2],
                       (double)g[0], (double)g[1], (double)g[2],
                       (double)sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]),
                       (double)vroll, (double)vpitch);
#endif
#else
                /* 串口输出姿态角（由加速度算 roll/pitch）和角速度（°/s），5 Hz。
                 * 纯 ASCII，免得串口工具编码不对变乱码。 */
                static uint32_t last_att;
                if (t - last_att >= 200) {
                    last_att = t;
                    float roll = atan2f(a[1], a[2]) * 57.29578f;
                    float pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * 57.29578f;
                    ESP_LOGI("att", "roll=%6.1f pitch=%6.1f | gyro x=%7.1f y=%7.1f z=%7.1f deg/s | |a|=%.2f g",
                             (double)roll, (double)pitch, (double)g[0], (double)g[1], (double)g[2],
                             (double)sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]));
                }
#endif
            }
        }

        /* 气压 20 Hz（按时间 50 ms 一次，与 BMP581 的 ODR 对齐；主循环改 5 ms 后不能再用计数） */
        static uint32_t last_baro_t;
        if (t - last_baro_t >= 50) {
            last_baro_t = t;
            if (g_baro.ok && baro_read(&g_baro)) {
                stair_feed_pressure(&g_stair, t, g_baro.last_pa);
                if (!g_pa_lp_init) { g_pa_lp = g_baro.last_pa; g_pa_lp_init = true; }
                else g_pa_lp += 0.05f * (g_baro.last_pa - g_pa_lp);
                if (g_raw_on) {
                    if (g_raw_n < RAW_CAP) {
                        raw_rec_t *r = &g_raw_recs[g_raw_n];
                        r->t_ms = t;
                        r->pa_c = (int32_t)lroundf(g_baro.last_pa * 100.0f);
                        r->vert_mg = (int16_t)lroundf(g_raw_vert * 1000.0f);
                        r->mag_mg = (int16_t)lroundf(g_raw_mag * 1000.0f);
                        r->yaw_ddeg = (int16_t)lroundf(g_yaw_deg * 10.0f);
                        r->mark = g_raw_mark;
                        r->stairs8 = (uint8_t)(g_stair.stairs & 0xFF);
                        g_raw_mark = 0;
                        g_raw_n++;
                    } else {
                        g_raw_on = false;
                        g_raw_total = g_raw_n;
                        ESP_LOGW(TAG, "原始数据缓冲满 %u 条，已停止", (unsigned)g_raw_n);
                    }
                }
                /* 串口 1 Hz 输出气压/温度（纯 ASCII），顺带这一秒内的起伏统计 */
                static uint32_t last_baro_log;
                /* 用 double 累加：P≈102000，float 的 x² 会把方差吃光（有效位不够） */
                static double bmin, bmax, bsum, bsum2;
                static int bn;
                double bp = (double)g_baro.last_pa;
                if (bn == 0 || bp < bmin) bmin = bp;
                if (bn == 0 || bp > bmax) bmax = bp;
                bsum += bp; bsum2 += bp * bp; bn++;
                if (t - last_baro_log >= 1000) {
                    last_baro_log = t;
                    double avg = bsum / bn;
                    double var = bsum2 / bn - avg * avg;
                    ESP_LOGI("baro", "P=%.2f Pa  T=%.2f C  min/max=%.2f/%.2f  std=%.3f Pa  n=%d",
                             bp, (double)g_baro.last_tc, bmin, bmax,
                             var > 0 ? sqrt(var) : 0.0, bn);
                    bn = 0; bsum = bsum2 = 0;
                }
            }
        }

        /* 开机后静止 2 s 自动取气压零点（只做一次；之后长按/命令 0x04 仍可复位） */
        static bool boot_zero_done;
        if (!boot_zero_done && t >= 3000) {
            boot_zero_done = true;
            if (g_stair.steps == 0 && !stair_calib_active()) {
                stair_rebase_baro();
                ESP_LOGI(TAG, "开机自动取零点（静置 3 s）");
            }
        }

        /* 标定记录倒出：0xCA 帧，20 ms 一发，和正常 20 字节包用尾字节区分 */
        if (g_dump_on && !stair_calib_active() && ble_connected()) {
            static uint32_t last_dump;
            if (t - last_dump >= 20) {
                last_dump = t;
                int total = stair_calib_count();
                if (g_dump_token != 0 && (total == 0 || total >= STAIR_CALIB_CAP)) {
                    /* At capacity we cannot distinguish an exact fit from truncation. */
                    const uint8_t end[20] = { [0] = 0xCA, [2] = total == 0 ? 0 : UINT8_MAX,
                                              [3] = (uint8_t)g_dump_token,
                                              [18] = (uint8_t)(g_dump_token >> 8), [19] = 0x5A };
                    ble_notify(end, sizeof(end));
                    g_dump_on = false;
                } else if (g_dump_idx >= total) {
                    g_dump_on = false;
                    ESP_LOGI(TAG, "标定记录发送完毕 %d 条", total);
                } else {
                    stair_calib_step_t rec;
                    if (stair_calib_get(g_dump_idx, &rec)) {
                        uint8_t b[20];
                        memset(b, 0, sizeof(b));
                        b[0] = 0xCA;
                        b[1] = (uint8_t)g_dump_idx;
                        b[2] = (uint8_t)total;
                        b[3] = (uint8_t)g_dump_token;
                        memcpy(&b[4], &rec, sizeof(rec));
                        b[18] = (uint8_t)(g_dump_token >> 8);
                        b[19] = 0x5A;
                        ble_notify(b, sizeof(b));
                    }
                    g_dump_idx++;
                }
            }
        }

        /* 原始数据回传：20 ms 一帧，0xCD + idx(u16) + token(u8) + 16 字节记录；idx=0xFFFF 为结束 */
        if (g_raw_dump_on && ble_connected()) {
            static uint32_t last_raw_dump;
            if (t - last_raw_dump >= 20) {
                last_raw_dump = t;
                uint8_t b[20];
                memset(b, 0, sizeof(b));
                b[0] = 0xCD;
                b[3] = (uint8_t)g_raw_token;
                if (g_raw_idx >= g_raw_total) {
                    b[1] = 0xFF; b[2] = 0xFF;
                    ble_notify(b, sizeof(b));
                    g_raw_dump_on = false;
                    ESP_LOGI(TAG, "命令：原始数据回传完毕 %u 条", (unsigned)g_raw_total);
                } else {
                    b[1] = (uint8_t)(g_raw_idx & 0xFF);
                    b[2] = (uint8_t)(g_raw_idx >> 8);
                    memcpy(&b[4], &g_raw_recs[g_raw_idx], 16);
                    ble_notify(b, sizeof(b));
                    g_raw_idx++;
                }
            }
        }

        if (t - last_log > 5000) {
            last_log = t;
            ESP_LOGI(TAG, "步 %lu 台阶 %u 抬升 %.2f m 爬楼 %.1f s 级/分 %u 可信度 %u 阈值 %.0fcm 气压 %.1f Pa/%.1f℃ 电池 %u%%%s%s",
                     (unsigned long)g_stair.steps, g_stair.stairs, (double)g_stair.climb_m,
                     g_stair.stair_ms / 1000.0, g_stair.cadence, g_stair.conf, (double)(stair_get_min_rise() * 100.0f),
                     (double)g_baro.last_pa, (double)g_baro.last_tc, g_batt,
                     g_imu.ok ? "" : " | 无IMU", g_baro.ok ? "" : " | 无气压");
        }
        vTaskDelay(pdMS_TO_TICKS(5));       /* 5 ms = 200 Hz 主循环 */

    }
}

/* ---------- 上报 ---------- */

static void put16(uint8_t *b, int i, uint16_t v)
{
    b[i] = (uint8_t)(v & 0xFF);
    b[i + 1] = (uint8_t)((v >> 8) & 0xFF);
}

static void put32(uint8_t *b, int i, uint32_t v)
{
    b[i] = (uint8_t)(v & 0xFF);
    b[i + 1] = (uint8_t)((v >> 8) & 0xFF);
    b[i + 2] = (uint8_t)((v >> 16) & 0xFF);
    b[i + 3] = (uint8_t)((v >> 24) & 0xFF);
}

static void build_packet(uint8_t *b)
{
    memset(b, 0, 20);
    put32(b, 0, g_stair.steps);
    put16(b, 4, g_stair.stairs);
    float cm = g_stair.climb_m * 100.0f;
    put16(b, 6, cm > 65535 ? 65535 : (uint16_t)cm);
    uint32_t sec = g_stair.stair_ms / 1000;
    put16(b, 8, sec > 65535 ? 65535 : (uint16_t)sec);
    b[10] = g_stair.cadence;
    b[11] = g_batt;
    b[12] = g_stair.conf;
    uint8_t flags = 0;
    if (g_stair.in_stair) flags |= FLAG_IN_STAIR;
    if (g_stair.baro_ok) flags |= FLAG_BARO_OK;
    if (!g_imu.ok) flags |= FLAG_NO_IMU;
    if (!g_baro.ok) flags |= FLAG_NO_BARO;
    if (g_stair.baro_ok) flags |= FLAG_STAIRS_PRESS;
    b[13] = flags;
    b[14] = g_seq++;
    /* [15..16] 气压 Pa/2（u16，0=无效）  [17..18] 温度 ℃×100（i16）——旧 App 当预留字节忽略 */
    if (g_baro.ok && g_baro.last_pa > 30000.0f && g_baro.last_pa < 120000.0f) {
        uint32_t ph = (uint32_t)(g_baro.last_pa * 0.5f + 0.5f);
        put16(b, 15, ph > 65535 ? 65535 : (uint16_t)ph);
        float tc = g_baro.last_tc * 100.0f;
        int16_t t100 = (int16_t)(tc >= 0 ? tc + 0.5f : tc - 0.5f);
        put16(b, 17, (uint16_t)t100);
    }
    b[19] = 0xA5;
}

/* 从环形缓冲组一帧 0xCE 发出去（攒满 5 个或最老 30 ms 才发，别 100 次/秒空发） */
static void stream_send_one(uint32_t now)
{
    if (!ble_connected()) { g_stream_on = false; g_stream_head = g_stream_tail = 0; return; }
    uint8_t head = g_stream_head, tail = g_stream_tail;
    int avail = (uint8_t)(head - tail);
    if (avail == 0) return;
    int maxn = (ble_mtu() - 3 - STREAM_HDR) / 12;
    if (maxn < 1) return;                        /* MTU 太小：手机先 requestMtu(247) */
    if (maxn > STREAM_CAP - 1) maxn = STREAM_CAP - 1;
    stream_smp_t *oldest = &g_stream_buf[tail % STREAM_CAP];
    if (avail < 5 && (uint32_t)(now - oldest->t_ms) < 30) return;
    int n = avail < maxn ? avail : maxn;
    static uint8_t b[STREAM_HDR + 12 * STREAM_CAP];   // 静态：单写者（report_task），别压 3 KB 任务栈
    b[0] = STREAM_TAG;
    b[1] = ++g_stream_seq;
    b[2] = (uint8_t)n;
    uint32_t t0 = oldest->t_ms;
    b[3] = (uint8_t)(t0 & 0xFF); b[4] = (uint8_t)((t0 >> 8) & 0xFF);
    b[5] = (uint8_t)((t0 >> 16) & 0xFF); b[6] = (uint8_t)((t0 >> 24) & 0xFF);
    uint32_t ph = 0;
    if (g_baro.ok && g_baro.last_pa > 30000.0f && g_baro.last_pa < 120000.0f)
        ph = (uint32_t)(g_baro.last_pa * 0.5f + 0.5f);
    put16(b, 7, (uint16_t)(ph > 65535 ? 65535 : ph));
    put16(b, 9, (uint16_t)(int16_t)lroundf(g_baro.last_tc * 100.0f));
    b[11] = g_stream_itv;                        /* 采样间隔 ms（按请求速率抽取后 5/10/20…） */
    b[12] = 0;
    for (int i = 0; i < n; i++)
        memcpy(&b[STREAM_HDR + 12 * i], g_stream_buf[(tail + i) % STREAM_CAP].v, 12);
    g_stream_tail = (uint8_t)(tail + n);
    g_st_sent += (uint32_t)n; g_st_frames++;
    ble_notify(b, (size_t)(STREAM_HDR + 12 * n));
}

static void report_task(void *arg)
{
    (void)arg;
    uint8_t pkt[20];
    uint32_t last_pkt = 0;
    while (1) {
        uint32_t t = now_ms();
        if (t - last_pkt >= 1000) {              /* 结果包仍是 1 Hz，老 App 不受影响 */
            last_pkt = t;
            battery_update();
            build_packet(pkt);
            ble_notify(pkt, sizeof(pkt));
        }
        if (g_stream_on) stream_send_one(t);     /* 原始 IMU 流：10 ms 节拍送 */
        static uint32_t last_log;
        if (t - last_log >= 2000) {
            last_log = t;
            if (g_stream_on)
                ESP_LOGI(TAG, "stream: pushed=%lu sent=%lu frames=%lu avail=%d mtu=%d",
                         (unsigned long)g_st_pushed, (unsigned long)g_st_sent,
                         (unsigned long)g_st_frames, (int)(uint8_t)(g_stream_head - g_stream_tail), ble_mtu());
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* 爬楼/计步参数表：App 通过 RX 0x05 <id> <lo> <hi> 改，存 NVS 掉电保留。
 * 默认值与范围与 main/stair.c 的 stair_set_param 一致。 */
typedef struct {
    uint8_t id;
    uint16_t def, lo, hi;
    const char *name;
} stair_param_def_t;

static const stair_param_def_t k_stair_params[] = {
    {1,   10,   0,     40,    "台阶识别高度cm"},
    {2,   35,   10,    60,    "单步最大计入cm"},
    {3,   6000, 1000,  30000, "爬楼保持ms"},
    {4,   350,  100,   800,   "窗口最大半宽ms"},
    {5,   100,  50,    300,   "窗口最小半宽ms"},
    {6,   30,   20,    150,   "计步阈值下限0.01g"},
    {7,   45,   20,    100,   "计步比例%"},
    {8,   250,  150,   1500,  "最小步间隔ms"},
    {9,   1,    0,     1,     "姿态投影计步0/1"},
    {10,  100,  10,    500,   "姿态校正增益0.01/s"},
    {11,  1,    0,     1,     "陀螺零偏标定0/1"},
    {12,  1,    0,     2,     "加速度量程0:4g1:8g2:16g"},
    {13,  1,    0,     3,     "陀螺量程0:2501:5002:10003:2000"},
    {14,  1,    0,     2,     "ODR0:50 1:100 2:200Hz"},
    {15,  0,    0,     65535, "一层→二层气压差0.01Pa"},
    {16,  0,    0,     100,   "这一层固定台阶数"},
};
#define N_STAIR_PARAMS (sizeof(k_stair_params) / sizeof(k_stair_params[0]))

static const stair_param_def_t *stair_param_def(uint8_t id)
{
    for (size_t i = 0; i < N_STAIR_PARAMS; i++)
        if (k_stair_params[i].id == id) return &k_stair_params[i];
    return NULL;
}

/* A single NVS scalar makes the pair one persisted value, not two independently
 * visible updates. Legacy p1/p2 keys are still read on first boot after upgrade. */
static const char *CALIB_PAIR_KEY = "calib_pair";

static bool stair_pair_save(uint8_t p1, uint8_t p2)
{
    nvs_handle_t h;
    esp_err_t rc = nvs_open("stair", NVS_READWRITE, &h);
    if (rc == ESP_OK) {
        uint32_t packed = (uint32_t)p1 | ((uint32_t)p2 << 8);
        rc = nvs_set_u32(h, CALIB_PAIR_KEY, packed);
        if (rc == ESP_OK) rc = nvs_commit(h);
        nvs_close(h);
    }
    if (rc != ESP_OK) ESP_LOGW(TAG, "标定参数写入 NVS 失败: %s", esp_err_to_name(rc));
    return rc == ESP_OK;
}

static bool stair_pair_apply(uint8_t p1, uint8_t p2)
{
    /* Both ranges were validated before storage; these setters have no I/O. */
    return apply_stair_param(1, p1) && apply_stair_param(2, p2);
}

static void stair_param_save(uint8_t id, uint16_t v)
{
    char key[8];
    snprintf(key, sizeof(key), "p%u", (unsigned)id);
    nvs_handle_t h;
    if (nvs_open("stair", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u16(h, key, v);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void stair_params_load(void)
{
    nvs_handle_t h;
    bool opened = nvs_open("stair", NVS_READONLY, &h) == ESP_OK;
    uint32_t pair = 0;
    const bool pair_read = opened && nvs_get_u32(h, CALIB_PAIR_KEY, &pair) == ESP_OK;
    const unsigned p1 = pair & 0xff, p2 = pair >> 8;
    const bool have_pair = pair_read && p1 >= 3 && p1 <= 40 && p2 >= 10 && p2 <= 60;
    for (size_t i = 0; i < N_STAIR_PARAMS; i++) {
        const stair_param_def_t *d = &k_stair_params[i];
        uint16_t v = d->def;
        char key[8];
        snprintf(key, sizeof(key), "p%u", (unsigned)d->id);
        if (have_pair && d->id <= 2) {
            v = d->id == 1 ? (uint16_t)p1 : (uint16_t)p2;
        } else if (opened) {
            uint16_t stored = 0;
            if (nvs_get_u16(h, key, &stored) == ESP_OK && stored >= d->lo && stored <= d->hi) v = stored;

        }
        if (!apply_stair_param(d->id, v))
            ESP_LOGW(TAG, "参数 %u=%u 无效，用默认 %u", (unsigned)d->id, (unsigned)v, (unsigned)d->def);
    }
    if (opened) nvs_close(h);
    ESP_LOGI(TAG, "参数：识别高度%ucm 单步上限%ucm 保持%ums 半窗%u~%ums 计步下限0.%02ug 比例%u%% 步间隔%ums",
             stair_get_param(1), stair_get_param(2), stair_get_param(3),
             stair_get_param(5), stair_get_param(4),
             stair_get_param(6), stair_get_param(7), stair_get_param(8));
    ESP_LOGI(TAG, "楼层标定：ΔP=%u.%02u Pa · %u 级（0=未标定，按 16.7cm/级）",
             (unsigned)(stair_get_param(15) / 100), (unsigned)(stair_get_param(15) % 100),
             (unsigned)stair_get_param(16));
    ESP_LOGI(TAG, "参数：姿态投影%d 校正增益%.2f/s 零偏标定%d IMU量程 sel=%u/%u ODRsel=%u",
             g_att_step ? 1 : 0, (double)g_att_kp, g_att_bias_auto ? 1 : 0,
             g_imu_acc_sel, g_imu_gyr_sel, g_imu_odr_sel);
}

static void on_cmd(const uint8_t *data, size_t len)
{
    uint8_t cmd = data[0];
    if (cmd == 0x02) {
        stair_clear_session(&g_stair);
        ESP_LOGI(TAG, "命令：清零");
    } else if (cmd == 0x04) {
        stair_rebase_baro();
        ESP_LOGI(TAG, "命令：气压基准复位");
    } else if (cmd >= 0x06 && cmd <= 0x08) {
        if (len != 1 && !(len == 3 && cmd != 0x06)) return;
        calib_cmd_t req = { .cmd = cmd };
        if (len == 3) req.token = (uint16_t)data[1] | ((uint16_t)data[2] << 8);
        if (!g_calib_cmds || xQueueSend(g_calib_cmds, &req, 0) != pdPASS)
            ESP_LOGW(TAG, "标定命令队列不可用");
    } else if (cmd == 0x10 && len >= 2) {
        uint16_t hz = (len >= 3) ? (uint16_t)(data[1] | (data[2] << 8)) : (uint16_t)data[1];
        if (hz == 0) {
            g_stream_on = false;
            ESP_LOGI(TAG, "命令：停止原始 IMU 流");
        } else {
            if (hz > 200) hz = 200;              /* 主循环 5 ms = 200 Hz 上限 */
            g_stream_req_hz = hz;
            g_stream_head = g_stream_tail = 0;
            g_stream_seq = 0;
            g_st_pushed = g_st_sent = g_st_frames = 0;
            g_stream_on = true;
            ESP_LOGI(TAG, "命令：开始原始 IMU 流（要 %u Hz；MTU=%d → 每帧最多 %d 样本）",
                     (unsigned)hz, ble_mtu(), (ble_mtu() - 3 - STREAM_HDR) / 12);
        }
    } else if (cmd == 0x0B && len >= 1) {
        g_raw_dump_on = false;
        g_raw_n = 0;
        g_raw_mark = 0;
        g_raw_on = true;
        ESP_LOGI(TAG, "命令：开始录原始数据（20 Hz，最多 %d 条）", RAW_CAP);
    } else if (cmd == 0x0C && len >= 1) {
        g_raw_on = false;
        g_raw_total = g_raw_n;
        ESP_LOGI(TAG, "命令：停止录原始数据，共 %u 条（%.1f s）",
                 (unsigned)g_raw_total, (double)g_raw_total * 0.05);
    } else if (cmd == 0x0D && len >= 3) {
        g_raw_token = (uint16_t)(data[1] | (data[2] << 8));
        g_raw_idx = 0;
        g_raw_dump_on = true;
        ESP_LOGI(TAG, "命令：回传原始数据 %u 条 token=%u", (unsigned)g_raw_total, (unsigned)g_raw_token);
    } else if (cmd == 0x0E && len >= 2) {
        g_raw_mark |= (uint8_t)(1u << (data[1] & 7));
        ESP_LOGI(TAG, "命令：打标记 %u", (unsigned)data[1]);
    } else if (cmd == 0x09 && len >= 2) {
        /* 楼层标定：记当前（1 s 平滑）气压为第 data[1] 层（0=一层 1=二层） */
        uint8_t slot = data[1];
        if (slot < 2 && g_pa_lp_init) {
            g_floor_mark[slot] = g_pa_lp;
            g_floor_mark_ok[slot] = true;
            ESP_LOGI(TAG, "命令：记%s气压 = %.2f Pa", slot ? "二层" : "一层", (double)g_pa_lp);
        } else {
            ESP_LOGW(TAG, "命令：记楼层气压失败（slot=%u baro=%d）", (unsigned)slot, g_pa_lp_init ? 1 : 0);
        }
    } else if (cmd == 0x0A && len >= 3) {
        /* 楼层标定收尾：0x0A <N lo> <N hi>，用两层气压差 ÷ N 得到每级气压并存 NVS */
        int n = (int)data[1] | ((int)data[2] << 8);
        float dp = fabsf(g_floor_mark[0] - g_floor_mark[1]);
        if (!g_floor_mark_ok[0] || !g_floor_mark_ok[1]) {
            ESP_LOGW(TAG, "命令：楼层标定缺一层或二层气压，请先记一层、二层");
        } else if (n < 3 || n > 100) {
            ESP_LOGW(TAG, "命令：楼层标定级数 %d 超出 3~100", n);
        } else if (dp < 2.0f || dp > 300.0f) {
            ESP_LOGW(TAG, "命令：两层气压差 %.2f Pa 不合理（2~300 Pa）", (double)dp);
        } else {
            uint16_t cpa = (uint16_t)lroundf(dp * 100.0f);
            if (apply_stair_param(15, cpa) && apply_stair_param(16, (uint16_t)n)) {
                stair_param_save(15, cpa);
                stair_param_save(16, (uint16_t)n);
                ESP_LOGI(TAG, "楼层标定完成：ΔP=%.2f Pa · %d 级 → 每级 %.3f Pa (%.1f cm)",
                         (double)dp, n, (double)dp / n, (double)(dp / n) * 8.43);
            }
        }
    } else if (cmd == 0x05 && len >= 2) {
        uint8_t id = data[1];
        if (id == 0) {
            uint8_t ack[8];
            if (calibration_save_request(data, len, ack, stair_pair_save, stair_pair_apply))
                ble_notify(ack, sizeof(ack));
            return;
        }
        if (len != 4) return;
        uint16_t v = (uint16_t)data[2] | ((uint16_t)data[3] << 8);
        const stair_param_def_t *d = stair_param_def(id);
        if (!d) {
            ESP_LOGW(TAG, "命令：未知参数 id=%u", (unsigned)id);
            return;
        }
        if (v < d->lo || v > d->hi) {
            ESP_LOGW(TAG, "命令：%s=%u 超出 %u~%u，忽略", d->name, (unsigned)v, (unsigned)d->lo, (unsigned)d->hi);
            return;
        }
        if (id <= 2) {
            uint8_t p1 = id == 1 ? (uint8_t)v : (uint8_t)stair_get_param(1);
            uint8_t p2 = id == 2 ? (uint8_t)v : (uint8_t)stair_get_param(2);
            if (!stair_pair_save(p1, p2) || !apply_stair_param(id, v)) return;
        } else {
            if (!apply_stair_param(id, v)) return;
            stair_param_save(id, v);
        }
        ESP_LOGI(TAG, "命令：%s = %u", d->name, (unsigned)v);
    }
}

/* 上电预检：在 I2C 接管引脚之前，先用内部下拉/内部上拉各读一次 SDA/SCL。
 * 模块板载 4.7k~10k 上拉到自身 3V3，内部下拉(≈45k)压不住它 → 读到 1；
 * 线断开/没供电/没上拉时内部下拉会把脚拉到 0 → 读到 0。这样不开万用表
 * 就能区分「总线没接上」和「地址不对」。 */
static void bus_preflight(void)
{
    const int pins[2] = {PIN_SDA, PIN_SCL};
    const char *nm[2] = {"SDA", "SCL"};
    for (int i = 0; i < 2; i++) {
        gpio_config_t c = {
            .pin_bit_mask = 1ULL << pins[i],
            .mode = GPIO_MODE_INPUT,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .pull_up_en = GPIO_PULLUP_DISABLE,
        };
        gpio_config(&c);
        vTaskDelay(pdMS_TO_TICKS(5));
        int pd = gpio_get_level(pins[i]);
        c.pull_down_en = GPIO_PULLDOWN_DISABLE;
        c.pull_up_en = GPIO_PULLUP_ENABLE;
        gpio_config(&c);
        vTaskDelay(pdMS_TO_TICKS(5));
        int pu = gpio_get_level(pins[i]);
        g_pf_pd[i] = pd;
        g_pf_pu[i] = pu;
        if (pd == 1 && pu == 1) {
            ESP_LOGI(TAG, "预检 %s(GPIO%d): 外上拉存在，线通到模块", nm[i], pins[i]);
        } else if (pd == 0 && pu == 1) {
            ESP_LOGW(TAG, "预检 %s(GPIO%d): 无外上拉——线没接上/模块没供电/该脚不是 %s", nm[i], pins[i], nm[i]);
        } else if (pd == 0 && pu == 0) {
            ESP_LOGE(TAG, "预检 %s(GPIO%d): 被拉死在 0V——对地短路或接到了 GND", nm[i], pins[i]);
        } else {
            ESP_LOGE(TAG, "预检 %s(GPIO%d): 常高——可能短到 3V3", nm[i], pins[i]);
        }
    }
    /* 互短检查：开漏拉低 SDA，看 SCL 是否被一起拉低 */
    gpio_config_t co = {
        .pin_bit_mask = 1ULL << PIN_SDA,
        .mode = GPIO_MODE_OUTPUT_OD,
    };
    gpio_config(&co);
    gpio_set_level(PIN_SDA, 0);
    vTaskDelay(pdMS_TO_TICKS(5));
    g_pf_short = (gpio_get_level(PIN_SCL) == 0);
    gpio_set_level(PIN_SDA, 1);
    vTaskDelay(pdMS_TO_TICKS(5));
    if (g_pf_short) ESP_LOGE(TAG, "预检：SDA 拉低时 SCL 也变低——SDA/SCL 短路在一起了");

    /* 位操作（bit-bang）探测 0x68 / 0x69：不经 ESP 的 I2C 外设，排除驱动问题。
     * 开漏输出 1=释放（靠外部上拉），0=拉低；约 100 kHz。 */
    /* 必须 INPUT_OUTPUT_OD：纯 OUTPUT_OD 下输入缓冲关掉，gpio_get_level 恒读 0，
     * 会把「无应答」误读成「有 ACK」（这坑实际踩过）。 */
    gpio_config_t cb = {
        .pin_bit_mask = (1ULL << PIN_SDA) | (1ULL << PIN_SCL),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
    };
    gpio_config(&cb);
    gpio_set_level(PIN_SDA, 1);
    gpio_set_level(PIN_SCL, 1);
    esp_rom_delay_us(20);
    int idle_ok = (gpio_get_level(PIN_SDA) == 1 && gpio_get_level(PIN_SCL) == 1);
    ESP_LOGW(TAG, "位操作前空闲电平检查：SDA=%d SCL=%d（应 1/1）",
             gpio_get_level(PIN_SDA), gpio_get_level(PIN_SCL));
    (void)idle_ok;
    for (int k = 0; k < 2; k++) {
        uint8_t addr = (k == 0) ? 0x68 : 0x69;
        /* START */
        gpio_set_level(PIN_SDA, 0);
        esp_rom_delay_us(10);
        gpio_set_level(PIN_SCL, 0);
        esp_rom_delay_us(10);
        uint8_t byte = (uint8_t)(addr << 1);     /* 写 */
        for (int b = 7; b >= 0; b--) {
            gpio_set_level(PIN_SDA, (byte >> b) & 1);
            esp_rom_delay_us(5);
            gpio_set_level(PIN_SCL, 1);
            esp_rom_delay_us(10);
            gpio_set_level(PIN_SCL, 0);
            esp_rom_delay_us(5);
        }
        /* 第 9 个时钟：释放 SDA 读 ACK（0=应答） */
        gpio_set_level(PIN_SDA, 1);
        esp_rom_delay_us(5);
        gpio_set_level(PIN_SCL, 1);
        esp_rom_delay_us(5);
        int ack = (gpio_get_level(PIN_SDA) == 0);
        esp_rom_delay_us(5);
        gpio_set_level(PIN_SCL, 0);
        /* STOP */
        gpio_set_level(PIN_SDA, 0);
        esp_rom_delay_us(5);
        gpio_set_level(PIN_SCL, 1);
        esp_rom_delay_us(10);
        gpio_set_level(PIN_SDA, 1);
        esp_rom_delay_us(20);
        g_bb_ack[k] = ack;
        ESP_LOGW(TAG, "位操作探测 0x%02x：%s", addr, ack ? "有 ACK" : "无 ACK");
    }
    /* 恢复成输入，交给 I2C 驱动重新配置 */
    gpio_config_t ci = {
        .pin_bit_mask = (1ULL << PIN_SDA) | (1ULL << PIN_SCL),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&ci);
}

void app_main(void)
{
#if VOFA_OUTPUT
    /* VOFA+ 固件：串口只留 FireWater 数据帧，日志全关（启动期 ROM/boot 输出仍会有几行） */
    esp_log_level_set("*", ESP_LOG_NONE);
    setvbuf(stdout, NULL, _IONBF, 0);
#endif
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    stair_reset(&g_stair);
    stair_params_load();

    bus_preflight();
    ESP_ERROR_CHECK(i2c_bus_init(PIN_SDA, PIN_SCL, I2C_HZ));
    imu_probe();
    imu_apply_cfg();
    baro_probe();

    adc_oneshot_unit_init_cfg_t u = {.unit_id = ADC_UNIT_1};
    adc_oneshot_new_unit(&u, &g_adc);
    adc_oneshot_chan_cfg_t c = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    adc_oneshot_config_channel(g_adc, ADC_CHANNEL_0, &c);

    xTaskCreate(led_task, "led", 2048, NULL, 2, NULL);
    xTaskCreate(btn_task, "btn", 3072, NULL, 3, NULL);
    g_calib_cmds = xQueueCreate(8, sizeof(calib_cmd_t));
    xTaskCreate(sensor_task, "sensor", 4096, NULL, 6, NULL);
    xTaskCreate(report_task, "report", 4096, NULL, 4, NULL);

    g_ble_ok = ble_start(on_cmd);
    if (!g_ble_ok) ESP_LOGE(TAG, "BLE 启动失败（LED 会 5 Hz 快闪）");
    ESP_LOGI(TAG, "启动完成：%s(0x%02x) + %s(0x%02x)，SDA=%d SCL=%d，广播名 %s",
             IMU_NAME, g_imu_dev.addr, BARO_NAME, g_baro_dev.addr, PIN_SDA, PIN_SCL,
             ble_dev_name());
}
