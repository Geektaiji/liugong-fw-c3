#include "hxy_icm42688.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "sensor_conv.h"

static const char *TAG = "hxy";

#define REG_WHO_AM_I   0x01
#define REG_PWR_CTRL   0x7D
#define REG_SOFT_RST   0x4A
#define REG_ACC_CONF   0x40
#define REG_ACC_RANGE  0x41
#define REG_GYR_CONF   0x42
#define REG_GYR_RANGE  0x43
#define REG_DATA_STAT  0x0B
#define REG_DATA_0C    0x0C   /* ACC X/Y/Z + GYR X/Y/Z，共 12 字节，大端 */
#define REG_STEP_CFG   0x3A

#define SOFT_RST_MAGIC 0xA5
#define PWR_ALL_ON     0x0E   /* TEMP_EN | ACC_EN | GYR_EN */
#define CONF_HIPERF_AVG4 0xA0 /* bit7 高性能 | BWP=010(NORM_AVG4) */

/* 量程编码（HXY 版：00 ±2g, 01 ±4g, 10 ±8g, 11 ±16g） */
#define ACC_FS_CODES   { 0x01, 0x02, 0x03 }             /* sel 0/1/2 = ±4/8/16 g */
#define GYR_FS_CODES   { 0x03, 0x02, 0x01, 0x00 }       /* sel 0/1/2/3 = ±250/500/1000/2000 dps */
#define ODR_CODES      { 0x07, 0x08, 0x09 }             /* sel 0/1/2 = 50/100/200 Hz */
/* 实测灵敏度是手册表的一半，见头文件说明 */
#define ACC_LSB_VALS   { 4096.0f, 2048.0f, 1024.0f }
#define GYR_LSB_VALS   { 131.072f, 65.536f, 32.768f, 16.384f }

static bool read_whoami(hxy42688_t *m)
{
    uint8_t v = 0;
    if (i2c_rd(&m->i2c, REG_WHO_AM_I, &v, 1) != ESP_OK) return false;
    m->whoami = v;
    return true;
}

bool hxy42688_init(hxy42688_t *m, i2c_dev_t *dev)
{
    memset(m, 0, sizeof(*m));
    m->i2c = *dev;
    m->ok = false;

    if (!i2c_ping(&m->i2c)) {
        ESP_LOGW(TAG, "0x%02x 没有应答", m->i2c.addr);
        return false;
    }
    if (!read_whoami(m) || m->whoami != HXY42688_WHO_AM_I_VAL) {
        ESP_LOGW(TAG, "WHO_AM_I(0x01)=0x%02x，不是 HXY 版 0x6A", m->whoami);
        return false;
    }

    /* 软复位，清掉上电残留 */
    if (i2c_wr(&m->i2c, REG_SOFT_RST, SOFT_RST_MAGIC) != ESP_OK) {
        ESP_LOGW(TAG, "软复位写失败");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    for (int i = 0; i < 5; i++) {
        if (read_whoami(m) && m->whoami == HXY42688_WHO_AM_I_VAL) break;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (m->whoami != HXY42688_WHO_AM_I_VAL) {
        ESP_LOGW(TAG, "复位后 WHO_AM_I=0x%02x 不对", m->whoami);
        return false;
    }

    /* 手册：0x7D 先写 0x0E 并延时 10 ms，之后再做其它配置；
     * 实测关着（PWR_CTRL=0）时写 ACC_CONF/ACC_RANGE 不落地，必须先开再配。 */
    if (i2c_wr(&m->i2c, REG_PWR_CTRL, PWR_ALL_ON) != ESP_OK) {
        ESP_LOGW(TAG, "PWR_CTRL 写失败");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    if (!hxy42688_configure(m, 1, 1, 1)) return false;   /* 默认 ±8g / ±500dps / 100Hz */

    uint8_t p = 0;
    if (i2c_rd(&m->i2c, REG_PWR_CTRL, &p, 1) != ESP_OK || (p & PWR_ALL_ON) != PWR_ALL_ON) {
        ESP_LOGW(TAG, "PWR_CTRL(0x7D)=0x%02x 没落地", p);
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(50));   /* 等第一帧数据 */

    m->ok = true;
    float a[3], g[3];
    if (!hxy42688_read(m, a, g)) {
        ESP_LOGW(TAG, "首次读数失败");
        return false;
    }
    uint8_t st = 0;
    i2c_rd(&m->i2c, REG_DATA_STAT, &st, 1);
    const int accg[] = {4, 8, 16};
    const int gyrd[] = {250, 500, 1000, 2000};
    const int odrs[] = {50, 100, 200};
    ESP_LOGI(TAG, "HXY ICM-42688P ok: WHO_AM_I=0x%02x @0x%02x, ±%dg/±%ddps, %d Hz, STAT=0x%02x, "
                  "首读 a=(%.3f %.3f %.3f) g |a|=%.3f gyro=(%.2f %.2f %.2f) dps",
             m->whoami, m->i2c.addr, accg[m->acc_sel], gyrd[m->gyr_sel], odrs[m->odr_sel], st,
             (double)a[0], (double)a[1], (double)a[2],
             (double)sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]),
             (double)g[0], (double)g[1], (double)g[2]);
    return true;
}

bool hxy42688_configure(hxy42688_t *m, uint8_t acc_sel, uint8_t gyr_sel, uint8_t odr_sel)
{
    static const uint8_t acc_codes[] = ACC_FS_CODES;
    static const float acc_lsb[] = ACC_LSB_VALS;
    static const uint8_t gyr_codes[] = GYR_FS_CODES;
    static const float gyr_lsb[] = GYR_LSB_VALS;
    static const uint8_t odr_codes[] = ODR_CODES;

    if (acc_sel > 2) acc_sel = 1;
    if (gyr_sel > 3) gyr_sel = 1;
    if (odr_sel > 2) odr_sel = 1;

    const uint8_t odr = odr_codes[odr_sel];
    const uint8_t acc_conf = CONF_HIPERF_AVG4 | odr;
    const uint8_t gyr_conf = CONF_HIPERF_AVG4 | odr;
    const uint8_t acc_range = acc_codes[acc_sel];
    const uint8_t gyr_range = gyr_codes[gyr_sel];

    if (i2c_wr(&m->i2c, REG_ACC_CONF, acc_conf) != ESP_OK ||
        i2c_wr(&m->i2c, REG_ACC_RANGE, acc_range) != ESP_OK ||
        i2c_wr(&m->i2c, REG_GYR_CONF, gyr_conf) != ESP_OK ||
        i2c_wr(&m->i2c, REG_GYR_RANGE, gyr_range) != ESP_OK) {
        ESP_LOGW(TAG, "量程/速率写失败");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(2));

    uint8_t a0 = 0, ar0 = 0, g0 = 0, gr0 = 0;
    if (i2c_rd(&m->i2c, REG_ACC_CONF, &a0, 1) != ESP_OK ||
        i2c_rd(&m->i2c, REG_ACC_RANGE, &ar0, 1) != ESP_OK ||
        i2c_rd(&m->i2c, REG_GYR_CONF, &g0, 1) != ESP_OK ||
        i2c_rd(&m->i2c, REG_GYR_RANGE, &gr0, 1) != ESP_OK ||
        a0 != acc_conf || ar0 != acc_range || g0 != gyr_conf || gr0 != gyr_range) {
        ESP_LOGW(TAG, "配置没落地：ACC_CONF 0x%02x(期望 0x%02x) ACC_RANGE 0x%02x(期望 0x%02x) "
                      "GYR_CONF 0x%02x(期望 0x%02x) GYR_RANGE 0x%02x(期望 0x%02x)",
                 a0, acc_conf, ar0, acc_range, g0, gyr_conf, gr0, gyr_range);
        return false;
    }
    m->acc_sel = acc_sel;
    m->gyr_sel = gyr_sel;
    m->odr_sel = odr_sel;
    m->acc_lsb_per_g = acc_lsb[acc_sel];
    m->gyr_lsb_per_dps = gyr_lsb[gyr_sel];
    return true;
}

bool hxy42688_read(hxy42688_t *m, float acc[3], float gyr[3])
{
    if (!m->ok) return false;

    uint8_t b[12];   /* ACC X/Y/Z H/L + GYR X/Y/Z H/L，大端 */
    if (i2c_rd(&m->i2c, REG_DATA_0C, b, sizeof(b)) != ESP_OK) {
        m->ok = false;
        return false;
    }
    float acc_lsb = m->acc_lsb_per_g > 0 ? m->acc_lsb_per_g : 2048.0f;
    float gyr_lsb = m->gyr_lsb_per_dps > 0 ? m->gyr_lsb_per_dps : 65.536f;
    for (int i = 0; i < 3; i++) {
        acc[i] = (float)icm_be16(&b[i * 2]) / acc_lsb;
        gyr[i] = (float)icm_be16(&b[6 + i * 2]) / gyr_lsb;
    }
    return true;
}
