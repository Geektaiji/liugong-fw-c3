#include "icm42688.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "sensor_conv.h"

static const char *TAG = "icm";

#define REG_DEVICE_CONFIG      0x11
#define REG_PWR_MGMT0          0x4E
#define REG_GYRO_CONFIG0       0x4F
#define REG_ACCEL_CONFIG0      0x50
#define REG_GYRO_ACCEL_CONFIG0 0x52
#define REG_DATA_1D            0x1D   /* TEMP_DATA1，后面接 ACCEL/GYRO 共 14 字节 */
#define REG_WHO_AM_I           0x75

#define BIT_SOFT_RESET 0x01

/* PWR_MGMT0：ACCEL_MODE=3(低噪声) GYRO_MODE=3(低噪声) 位在 [1:0] 与 [3:2] */
#define PWR_ACCEL_LN 0x03
#define PWR_GYRO_LN  0x0C
#define PWR_MODE_MASK (PWR_ACCEL_LN | PWR_GYRO_LN)

/* FS_SEL 左移 5 位；ODR 编码见数据手册：0x09=50Hz 0x08=100Hz 0x07=200Hz */
#define ODR_100HZ      0x08

#define ACC_FS_CODES  { (2 << 5), (1 << 5), (0 << 5) }          /* sel 0/1/2 = ±4/8/16 g */
#define ACC_LSB_VALS  { 8192.0f, 4096.0f, 2048.0f }
#define GYR_FS_CODES  { (3 << 5), (2 << 5), (1 << 5), (0 << 5) } /* sel 0/1/2/3 = ±250/500/1000/2000 dps */
#define GYR_LSB_VALS  { 131.072f, 65.536f, 32.768f, 16.384f }
#define ODR_CODES     { 0x09, 0x08, 0x07 }                       /* sel 0/1/2 = 50/100/200 Hz */
#define ODR_HZ_VALS   { 50, 100, 200 }

/* ±500 dps 下陀螺启动到低噪声要 30 ms，加速度 10 ms，留够余量再读数据 */
#define IMU_STARTUP_MS 50

static bool read_whoami(icm42688_t *m)
{
    uint8_t v = 0;
    if (i2c_rd(&m->i2c, REG_WHO_AM_I, &v, 1) != ESP_OK) return false;
    m->whoami = v;
    return true;
}

bool icm42688_init(icm42688_t *m, i2c_dev_t *dev)
{
    memset(m, 0, sizeof(*m));
    m->i2c = *dev;
    m->ok = false;

    if (!i2c_ping(&m->i2c)) {
        ESP_LOGW(TAG, "0x%02x 没有应答（接线或供电？）", m->i2c.addr);
        return false;
    }
    if (!read_whoami(m)) {
        ESP_LOGW(TAG, "读 WHO_AM_I 失败");
        return false;
    }
    /* 0x47 = ICM-42688-P；0x42 = ICM-42605；0x44/0x56 = 42686/IIM42653，寄存器布局相同 */
    if (!ICM42688_ID_IS_ICM(m->whoami)) {
        ESP_LOGW(TAG, "WHO_AM_I=0x%02x（期望 0x47），仍按 ICM-4268x 寄存器布局试",
                 m->whoami);
    }
    ESP_LOGI(TAG, "ICM 芯片 ID=0x%02x（%s）", m->whoami,
             m->whoami == 0x42 ? "ICM-42605" : (m->whoami == 0x47 ? "ICM-42688-P" : "其它兼容片"));

    /* 软复位：先回到确定的寄存器状态，免得模块上电时残留旧配置 */
    if (i2c_wr(&m->i2c, REG_DEVICE_CONFIG, BIT_SOFT_RESET) != ESP_OK) {
        ESP_LOGW(TAG, "软复位写失败");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(3));          /* 手册：复位 1 ms，留 3 ms */
    for (int i = 0; i < 5; i++) {          /* 复位后 I2C 要缓一下才回到正常 */
        if (read_whoami(m) && ICM42688_ID_IS_ICM(m->whoami)) break;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (!ICM42688_ID_IS_ICM(m->whoami)) {
        ESP_LOGW(TAG, "复位后 WHO_AM_I=0x%02x 仍不对，放弃", m->whoami);
        return false;
    }

    /* 量程与速率可以带传感器处于关闭状态时写，先写再开电源模式 */
    if (!icm42688_configure(m, 1, 1, 1)) return false;    /* 默认 ±8g / ±500dps / 100Hz */
    /* UI 滤波带宽 = ODR/2（0x0 = 最大带宽）；脚步冲击是低频，带宽留着更不容易削峰 */
    esp_err_t e3 = i2c_wr(&m->i2c, REG_GYRO_ACCEL_CONFIG0, 0x00);
    esp_err_t e4 = i2c_wr(&m->i2c, REG_PWR_MGMT0, PWR_MODE_MASK);
    if (e3 || e4) {
        ESP_LOGW(TAG, "配置写失败 (%s %s)", esp_err_to_name(e3), esp_err_to_name(e4));
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(IMU_STARTUP_MS));

    /* 电源模式读回确认 */
    uint8_t p0 = 0;
    if (i2c_rd(&m->i2c, REG_PWR_MGMT0, &p0, 1) != ESP_OK || (p0 & PWR_MODE_MASK) != PWR_MODE_MASK) {
        ESP_LOGW(TAG, "PWR_MGMT0 配置没落地：0x%02x", p0);
        return false;
    }

    /* icm42688_read() 会先检查 m->ok，这里要先放行再验一次首次读数 */
    m->ok = true;
    float a[3], g[3];
    if (!icm42688_read(m, a, g)) {
        ESP_LOGW(TAG, "首次读数失败");
        return false;
    }

    m->ok = true;
    {
        const int accg[] = {4, 8, 16};
        const int gyrd[] = {250, 500, 1000, 2000};
        const int odrs[] = {50, 100, 200};
        ESP_LOGI(TAG, "%s ok: WHO_AM_I=0x%02x, ±%dg/±%ddps, %d Hz, 首读 |a|=%.3f g",
                 m->whoami == 0x42 ? "ICM-42605" : "ICM-42688", m->whoami,
                 accg[m->acc_sel], gyrd[m->gyr_sel], odrs[m->odr_sel],
                 (double)sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]));
    }
    return true;
}

bool icm42688_read(icm42688_t *m, float acc[3], float gyr[3])
{
    if (!m->ok) return false;

    uint8_t b[14];   /* TEMP[2] ACCEL X/Y/Z[6] GYRO X/Y/Z[6]，大端 */
    esp_err_t err = i2c_rd(&m->i2c, REG_DATA_1D, b, sizeof(b));
    if (err != ESP_OK) {
        /* 只打第一次：ICM-42605 上 14 字节突发读挂掉时，顺便看单字节/分块读能不能过 */
        static bool logged;
        if (!logged) {
            logged = true;
            uint8_t t1 = 0, t2 = 0;
            esp_err_t e1 = i2c_rd(&m->i2c, 0x1D, &t1, 1);
            esp_err_t e2 = i2c_rd(&m->i2c, 0x1F, &t2, 1);
            ESP_LOGW(TAG, "读数据寄存器失败: %s（单读 0x1D=%s 0x1F=%s，值 0x%02x/0x%02x）",
                     esp_err_to_name(err), esp_err_to_name(e1), esp_err_to_name(e2), t1, t2);
        }
        m->ok = false;              /* 掉线，交给上层重连 */
        return false;
    }

    float acc_lsb = m->acc_lsb_per_g > 0 ? m->acc_lsb_per_g : ICM_ACC_LSB_PER_G;
    float gyr_lsb = m->gyr_lsb_per_dps > 0 ? m->gyr_lsb_per_dps : ICM_GYR_LSB_PER_DPS;
    for (int i = 0; i < 3; i++) {
        acc[i] = (float)icm_be16(&b[2 + i * 2]) / acc_lsb;
        gyr[i] = (float)icm_be16(&b[8 + i * 2]) / gyr_lsb;
    }
    return true;
}

bool icm42688_configure(icm42688_t *m, uint8_t acc_sel, uint8_t gyr_sel, uint8_t odr_sel)
{
    static const uint8_t acc_codes[] = ACC_FS_CODES;
    static const float acc_lsb[] = ACC_LSB_VALS;
    static const uint8_t gyr_codes[] = GYR_FS_CODES;
    static const float gyr_lsb[] = GYR_LSB_VALS;
    static const uint8_t odr_codes[] = ODR_CODES;

    if (acc_sel > 2) acc_sel = 1;
    if (gyr_sel > 3) gyr_sel = 1;
    if (odr_sel > 2) odr_sel = 1;

    uint8_t g = gyr_codes[gyr_sel] | odr_codes[odr_sel];
    uint8_t a = acc_codes[acc_sel] | odr_codes[odr_sel];
    if (i2c_wr(&m->i2c, REG_GYRO_CONFIG0, g) != ESP_OK ||
        i2c_wr(&m->i2c, REG_ACCEL_CONFIG0, a) != ESP_OK) {
        ESP_LOGW(TAG, "量程/速率写失败");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
    uint8_t g0 = 0, a0 = 0;
    if (i2c_rd(&m->i2c, REG_GYRO_CONFIG0, &g0, 1) != ESP_OK ||
        i2c_rd(&m->i2c, REG_ACCEL_CONFIG0, &a0, 1) != ESP_OK ||
        g0 != g || a0 != a) {
        ESP_LOGW(TAG, "量程/速率没落地：GYRO_CONFIG0=0x%02x(期望 0x%02x) ACCEL_CONFIG0=0x%02x(期望 0x%02x)",
                 g0, g, a0, a);
        return false;
    }
    m->acc_sel = acc_sel;
    m->gyr_sel = gyr_sel;
    m->odr_sel = odr_sel;
    m->acc_lsb_per_g = acc_lsb[acc_sel];
    m->gyr_lsb_per_dps = gyr_lsb[gyr_sel];
    return true;
}
