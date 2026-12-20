#include "icm42688.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "sensor_conv.h"

static const char *TAG = "icm";

/* ---- ICM-42688 系列（WHO_AM_I 0x47/0x42/0x44/0x56）---- */
#define REG_DEVICE_CONFIG      0x11
#define REG_PWR_MGMT0          0x4E
#define REG_GYRO_CONFIG0       0x4F
#define REG_ACCEL_CONFIG0      0x50
#define REG_GYRO_ACCEL_CONFIG0 0x52
#define REG_DATA_1D            0x1D   /* TEMP_DATA1，后面接 ACCEL/GYRO 共 14 字节 */

/* ---- ICM-42670-P（WHO_AM_I 0x67）---- 寄存器地址整体不同（DS-000451，bmp 版手册同名寄存器） */
#define REG_42670_SIGNAL_PATH_RESET 0x02   /* bit4 = SOFT_RESET_DEVICE_CONFIG */
#define REG_42670_PWR_MGMT0         0x1F
#define REG_42670_GYRO_CONFIG0      0x20
#define REG_42670_ACCEL_CONFIG0     0x21
#define REG_42670_GYRO_CONFIG1      0x23   /* [2:0] GYRO_UI_FILT_BW */
#define REG_42670_ACCEL_CONFIG1     0x24   /* [6:4] ACCEL_UI_AVG  [2:0] ACCEL_UI_FILT_BW */
#define REG_42670_DATA_09           0x09   /* TEMP_DATA1，后面接 ACCEL/GYRO 共 14 字节 */

#define REG_WHO_AM_I 0x75

#define BIT_SOFT_RESET       0x01
#define BIT_42670_SOFT_RESET 0x10

/* PWR_MGMT0：ACCEL_MODE=3(低噪声) GYRO_MODE=3(低噪声) 位在 [1:0] 与 [3:2]，两代相同 */
#define PWR_ACCEL_LN 0x03
#define PWR_GYRO_LN  0x0C
#define PWR_MODE_MASK (PWR_ACCEL_LN | PWR_GYRO_LN)

/* FS_SEL 左移 5 位，两代编码相同 */
#define ACC_FS_CODES  { (2 << 5), (1 << 5), (0 << 5) }          /* sel 0/1/2 = ±4/8/16 g */
#define ACC_LSB_VALS  { 8192.0f, 4096.0f, 2048.0f }
#define GYR_FS_CODES  { (3 << 5), (2 << 5), (1 << 5), (0 << 5) } /* sel 0/1/2/3 = ±250/500/1000/2000 dps */
#define GYR_LSB_VALS  { 131.072f, 65.536f, 32.768f, 16.384f }
/* ODR[3:0]：42688 系列 0x09=50Hz 0x08=100Hz 0x07=200Hz；42670-P 0x0A=50Hz 0x09=100Hz 0x08=200Hz */
#define ODR_CODES     { 0x09, 0x08, 0x07 }                       /* sel 0/1/2 = 50/100/200 Hz */
#define ODR_CODES_70  { 0x0A, 0x09, 0x08 }

/* ±500 dps 下陀螺启动到低噪声要 30 ms，加速度 10 ms；42670-P 手册要求陀螺 ON 后保持 ≥45 ms */
#define IMU_STARTUP_MS      50
#define IMU_STARTUP_MS_70   60

static const char *chip_name(uint8_t id)
{
    switch (id) {
    case 0x47: return "ICM-42688-P";
    case 0x42: return "ICM-42605";
    case 0x44: return "ICM-42686-P";
    case 0x56: return "IIM-42653";
    case 0x67: return "ICM-42670-P";
    default:   return "ICM 兼容片";
    }
}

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
    if (!ICM42688_ID_IS_ANY(m->whoami)) {
        ESP_LOGW(TAG, "WHO_AM_I=0x%02x 不认识，没按 ICM 系列处理", m->whoami);
    }
    m->is_42670 = (m->whoami == ICM42670_WHO_AM_I_VAL);
    ESP_LOGI(TAG, "IMU 芯片 ID=0x%02x（%s）", m->whoami, chip_name(m->whoami));

    /* 软复位：先回到确定的寄存器状态，免得模块上电时残留旧配置 */
    esp_err_t er;
    if (m->is_42670) {
        er = i2c_wr(&m->i2c, REG_42670_SIGNAL_PATH_RESET, BIT_42670_SOFT_RESET);
    } else {
        er = i2c_wr(&m->i2c, REG_DEVICE_CONFIG, BIT_SOFT_RESET);
    }
    if (er != ESP_OK) {
        ESP_LOGW(TAG, "软复位写失败");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(5));          /* 手册：复位 1 ms，留 5 ms */
    for (int i = 0; i < 5; i++) {          /* 复位后 I2C 要缓一下才回到正常 */
        if (read_whoami(m) && ICM42688_ID_IS_ANY(m->whoami)) break;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (!ICM42688_ID_IS_ANY(m->whoami)) {
        ESP_LOGW(TAG, "复位后 WHO_AM_I=0x%02x 仍不对，放弃", m->whoami);
        return false;
    }
    m->is_42670 = (m->whoami == ICM42670_WHO_AM_I_VAL);

    /* 量程与速率可以带传感器处于关闭状态时写，先写再开电源模式 */
    if (!icm42688_configure(m, 1, 1, 1)) return false;    /* 默认 ±8g / ±500dps / 100Hz */
    /* UI 滤波带宽 = 最大（脚步冲击是低频，带宽留着更不容易削峰） */
    esp_err_t e3, e4;
    if (m->is_42670) {
        e3 = i2c_wr(&m->i2c, REG_42670_GYRO_CONFIG1, 0x00);   /* GYRO_UI_FILT_BW=0 旁路 */
        if (e3 == ESP_OK) e3 = i2c_wr(&m->i2c, REG_42670_ACCEL_CONFIG1, 0x40);  /* avg=32x(默认) 滤波旁路 */
        e4 = i2c_wr(&m->i2c, REG_42670_PWR_MGMT0, PWR_MODE_MASK);
    } else {
        e3 = i2c_wr(&m->i2c, REG_GYRO_ACCEL_CONFIG0, 0x00);
        e4 = i2c_wr(&m->i2c, REG_PWR_MGMT0, PWR_MODE_MASK);
    }
    if (e3 || e4) {
        ESP_LOGW(TAG, "配置写失败 (%s %s)", esp_err_to_name(e3), esp_err_to_name(e4));
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(m->is_42670 ? IMU_STARTUP_MS_70 : IMU_STARTUP_MS));

    /* 电源模式读回确认 */
    uint8_t p0 = 0;
    const uint8_t reg_pwr = m->is_42670 ? REG_42670_PWR_MGMT0 : REG_PWR_MGMT0;
    if (i2c_rd(&m->i2c, reg_pwr, &p0, 1) != ESP_OK || (p0 & PWR_MODE_MASK) != PWR_MODE_MASK) {
        ESP_LOGW(TAG, "PWR_MGMT0(0x%02x) 配置没落地：0x%02x", reg_pwr, p0);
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
                 chip_name(m->whoami), m->whoami,
                 accg[m->acc_sel], gyrd[m->gyr_sel], odrs[m->odr_sel],
                 (double)sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]));
    }
    return true;
}

bool icm42688_read(icm42688_t *m, float acc[3], float gyr[3])
{
    if (!m->ok) return false;

    const uint8_t reg_data = m->is_42670 ? REG_42670_DATA_09 : REG_DATA_1D;
    uint8_t b[14];   /* TEMP[2] ACCEL X/Y/Z[6] GYRO X/Y/Z[6]，大端 */
    esp_err_t err = i2c_rd(&m->i2c, reg_data, b, sizeof(b));
    if (err != ESP_OK) {
        /* 只打第一次：14 字节突发读挂掉时，顺便看单字节读能不能过 */
        static bool logged;
        if (!logged) {
            logged = true;
            uint8_t t1 = 0, t2 = 0;
            esp_err_t e1 = i2c_rd(&m->i2c, reg_data, &t1, 1);
            esp_err_t e2 = i2c_rd(&m->i2c, (uint8_t)(reg_data + 2), &t2, 1);
            ESP_LOGW(TAG, "读数据寄存器(0x%02x)失败: %s（单读 0x%02x=%s 0x%02x=%s，值 0x%02x/0x%02x）",
                     reg_data, esp_err_to_name(err), reg_data, esp_err_to_name(e1),
                     (unsigned)(reg_data + 2), esp_err_to_name(e2), t1, t2);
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
    static const uint8_t odr_codes70[] = ODR_CODES_70;

    if (acc_sel > 2) acc_sel = 1;
    if (gyr_sel > 3) gyr_sel = 1;
    if (odr_sel > 2) odr_sel = 1;

    const uint8_t odr = m->is_42670 ? odr_codes70[odr_sel] : odr_codes[odr_sel];
    const uint8_t reg_g = m->is_42670 ? REG_42670_GYRO_CONFIG0 : REG_GYRO_CONFIG0;
    const uint8_t reg_a = m->is_42670 ? REG_42670_ACCEL_CONFIG0 : REG_ACCEL_CONFIG0;

    uint8_t g = gyr_codes[gyr_sel] | odr;
    uint8_t a = acc_codes[acc_sel] | odr;
    if (i2c_wr(&m->i2c, reg_g, g) != ESP_OK ||
        i2c_wr(&m->i2c, reg_a, a) != ESP_OK) {
        ESP_LOGW(TAG, "量程/速率写失败");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
    uint8_t g0 = 0, a0 = 0;
    if (i2c_rd(&m->i2c, reg_g, &g0, 1) != ESP_OK ||
        i2c_rd(&m->i2c, reg_a, &a0, 1) != ESP_OK ||
        g0 != g || a0 != a) {
        ESP_LOGW(TAG, "量程/速率没落地：GYRO_CONFIG0(0x%02x)=0x%02x(期望 0x%02x) ACCEL_CONFIG0(0x%02x)=0x%02x(期望 0x%02x)",
                 reg_g, g0, g, reg_a, a0, a);
        return false;
    }
    m->acc_sel = acc_sel;
    m->gyr_sel = gyr_sel;
    m->odr_sel = odr_sel;
    m->acc_lsb_per_g = acc_lsb[acc_sel];
    m->gyr_lsb_per_dps = gyr_lsb[gyr_sel];
    return true;
}
