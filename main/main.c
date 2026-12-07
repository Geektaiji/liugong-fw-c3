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
 *   - 20 Hz 读气压（Pa），取每一步前后 ±半步周期的高度差，≥10 cm 记一级台阶；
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
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "ble_svc.h"
#include "i2c_bus.h"
#include "stair.h"

/* ---------------- 传感器选择 ---------------- */
/* 默认走新件；要编旧件（MPU-6050 + SPL06）用
 *   idf.py -DUSE_ICM42688=0 -DUSE_BMP581=0 build   */
#ifndef USE_ICM42688
#define USE_ICM42688 1
#endif
#ifndef USE_BMP581
#define USE_BMP581 1
#endif

#if USE_ICM42688
#include "icm42688.h"
typedef icm42688_t imu_t;
#define IMU_NAME       "ICM-42688-P"
#define IMU_ADDR_MAIN  ICM42688_ADDR
#define IMU_ADDR_ALT   ICM42688_ADDR_ALT
#define imu_init(p, d) icm42688_init((p), (d))
#define imu_read(p, a, g) icm42688_read((p), (a), (g))
#else
#include "mpu6050.h"
typedef mpu_t imu_t;
#define IMU_NAME       "MPU-6050"
#define IMU_ADDR_MAIN  MPU_ADDR
#define IMU_ADDR_ALT   MPU_ADDR
#define imu_init(p, d) mpu_init((p), (d))
#define imu_read(p, a, g) mpu_read((p), (a), (g))
#endif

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

#define FLAG_IN_STAIR 0x01
#define FLAG_BARO_OK 0x02
#define FLAG_CHARGING 0x04
#define FLAG_NO_IMU 0x08
#define FLAG_NO_BARO 0x10

static stair_t g_stair;
static imu_t g_imu;
static baro_t g_baro;
static i2c_dev_t g_imu_dev, g_baro_dev;
static adc_oneshot_unit_handle_t g_adc;
static volatile uint8_t g_batt = 100;
static uint8_t g_seq;
static volatile bool g_ble_ok;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* 传感器探测：先试主地址，不通再试备用地址。焊好线不用重烧固件，3 s 后自己认出来 */
static bool imu_probe(void)
{
    if (i2c_dev_open(&g_imu_dev, IMU_ADDR_MAIN, I2C_HZ) == ESP_OK &&
        imu_init(&g_imu, &g_imu_dev)) {
        return true;
    }
#if (IMU_ADDR_ALT != IMU_ADDR_MAIN)
    if (i2c_dev_open(&g_imu_dev, IMU_ADDR_ALT, I2C_HZ) == ESP_OK &&
        imu_init(&g_imu, &g_imu_dev)) {
        ESP_LOGW(TAG, "%s 应答在备用地址 0x%02x", IMU_NAME, IMU_ADDR_ALT);
        return true;
    }
#endif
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
static void sensor_task(void *arg)
{
    (void)arg;
    uint32_t last_retry = 0, last_log = 0;
    bool scanned = false;

    while (1) {
        uint32_t t = now_ms();

        /* 没找到的传感器每 3 s 重试一次：焊好线不用重新烧固件 */
        if ((!g_imu.ok || !g_baro.ok) && t - last_retry > 3000) {
            last_retry = t;
            if (!g_imu.ok) imu_probe();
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
            }
        }

        /* 加速度 100 Hz */
        if (g_imu.ok) {
            float a[3], g[3];
            if (imu_read(&g_imu, a, g)) {
                stair_feed_accel(&g_stair, t, a[0], a[1], a[2]);
            }
        }

        /* 气压 20 Hz（每 5 个 10 ms 周期读一次，与 BMP581 的 ODR 对齐） */
        static int tick;
        if (++tick >= 5) {
            tick = 0;
            if (g_baro.ok && baro_read(&g_baro)) {
                stair_feed_pressure(&g_stair, t, g_baro.last_pa);
            }
        }

        if (t - last_log > 5000) {
            last_log = t;
            ESP_LOGI(TAG, "步 %lu 台阶 %u 抬升 %.2f m 爬楼 %.1f s 级/分 %u 可信度 %u 气压 %.1f Pa/%.1f℃ 电池 %u%%%s%s",
                     (unsigned long)g_stair.steps, g_stair.stairs, (double)g_stair.climb_m,
                     g_stair.stair_ms / 1000.0, g_stair.cadence, g_stair.conf,
                     (double)g_baro.last_pa, (double)g_baro.last_tc, g_batt,
                     g_imu.ok ? "" : " | 无IMU", g_baro.ok ? "" : " | 无气压");
        }
        vTaskDelay(pdMS_TO_TICKS(10));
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
    b[13] = flags;
    b[14] = g_seq++;
    b[19] = 0xA5;
}

static void report_task(void *arg)
{
    (void)arg;
    uint8_t pkt[20];
    while (1) {
        battery_update();
        build_packet(pkt);
        ble_notify(pkt, sizeof(pkt));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static void on_cmd(uint8_t cmd)
{
    if (cmd == 0x02) {
        stair_clear_session(&g_stair);
        ESP_LOGI(TAG, "命令：清零");
    } else if (cmd == 0x04) {
        stair_rebase_baro();
        ESP_LOGI(TAG, "命令：气压基准复位");
    }
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    stair_reset(&g_stair);

    ESP_ERROR_CHECK(i2c_bus_init(PIN_SDA, PIN_SCL, I2C_HZ));
    imu_probe();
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
    xTaskCreate(sensor_task, "sensor", 4096, NULL, 6, NULL);
    xTaskCreate(report_task, "report", 3072, NULL, 4, NULL);

    g_ble_ok = ble_start(on_cmd);
    if (!g_ble_ok) ESP_LOGE(TAG, "BLE 启动失败（LED 会 5 Hz 快闪）");
    ESP_LOGI(TAG, "启动完成：%s(0x%02x) + %s(0x%02x)，SDA=%d SCL=%d，广播名 %s",
             IMU_NAME, IMU_ADDR_MAIN, BARO_NAME, BARO_ADDR_MAIN, PIN_SDA, PIN_SCL,
             ble_dev_name());
}
