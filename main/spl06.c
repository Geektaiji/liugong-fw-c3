#include "spl06.h"

#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "spl06";

#define REG_PRS_B2   0x00
#define REG_TMP_B2   0x03
#define REG_PRS_CFG  0x06
#define REG_TMP_CFG  0x07
#define REG_MEAS_CFG 0x08
#define REG_CFG_REG  0x09
#define REG_ID       0x0D
#define REG_COEF     0x10

/* 32 Hz / 32 倍过采样：手册表 7，32 倍对应 516096 */
#define KP32 516096.0f
#define KT32 516096.0f

#define PRS_CFG_32HZ_32X  ((5 << 4) | 5)          /* rate=32Hz, prc=32x */
#define TMP_CFG_32HZ_32X  (0x80 | (5 << 4) | 5)   /* tmp_ext=1（用内部温感）, 32Hz, 32x */

static int32_t s24(const uint8_t *b)
{
    int32_t v = ((int32_t)b[0] << 16) | ((int32_t)b[1] << 8) | b[2];
    if (v & 0x800000) v |= ~0xFFFFFF;             // 24 位补码符号扩展
    return v;
}

static int32_t s20(uint32_t v)
{
    if (v & 0x80000) v |= ~0xFFFFF;
    return (int32_t)v;
}

static int16_t s16(uint32_t v)
{
    return (int16_t)(v & 0xFFFF);
}

static int16_t s12(uint32_t v)
{
    if (v & 0x800) v |= ~0xFFF;
    return (int16_t)v;
}

bool spl06_init(spl06_t *s, i2c_dev_t *dev)
{
    memset(s, 0, sizeof(*s));
    s->i2c = *dev;
    s->ok = false;

    if (!i2c_ping(&s->i2c)) {
        ESP_LOGW(TAG, "0x%02x 没有应答（接线或供电？）", s->i2c.addr);
        return false;
    }
    if (i2c_rd(&s->i2c, REG_ID, &s->id, 1) != ESP_OK) {
        ESP_LOGW(TAG, "读 ID 失败");
        return false;
    }
    ESP_LOGI(TAG, "ID=0x%02x (PROD_ID 应为 0x1x)", s->id);

    uint8_t c[18];
    if (i2c_rd(&s->i2c, REG_COEF, c, sizeof(c)) != ESP_OK) {
        ESP_LOGW(TAG, "读校准系数失败");
        return false;
    }
    s->c0  = s12(((uint32_t)c[0] << 4) | (c[1] >> 4));
    s->c1  = s12(((uint32_t)(c[1] & 0x0F) << 8) | c[2]);
    s->c00 = s20(((uint32_t)c[3] << 12) | ((uint32_t)c[4] << 4) | (c[5] >> 4));
    s->c10 = s20(((uint32_t)(c[5] & 0x0F) << 16) | ((uint32_t)c[6] << 8) | c[7]);
    s->c01 = s16(((uint32_t)c[8] << 8) | c[9]);
    s->c11 = s16(((uint32_t)c[10] << 8) | c[11]);
    s->c20 = s16(((uint32_t)c[12] << 8) | c[13]);
    s->c21 = s16(((uint32_t)c[14] << 8) | c[15]);
    s->c30 = s16(((uint32_t)c[16] << 8) | c[17]);
    s->kp = KP32;
    s->kt = KT32;

    /* 系数常常是 0（空片/通信错），先挡掉，否则补偿出来的气压是荒唐数 */
    if (s->c00 == 0 && s->c10 == 0 && s->c0 == 0 && s->c1 == 0) {
        ESP_LOGW(TAG, "校准系数全 0，芯片可能没接好");
        return false;
    }

    i2c_wr(&s->i2c, REG_PRS_CFG, PRS_CFG_32HZ_32X);
    i2c_wr(&s->i2c, REG_TMP_CFG, TMP_CFG_32HZ_32X);
    i2c_wr(&s->i2c, REG_CFG_REG, 0x00);            // 不做结果移位、不开 FIFO
    i2c_wr(&s->i2c, REG_MEAS_CFG, 0x07);           // 连续测气压+温度
    vTaskDelay(pdMS_TO_TICKS(60));                 // 等首个结果

    s->ok = true;
    ESP_LOGI(TAG, "SPL06 ok: 32Hz/32x，kP=%.0f，c00=%ld c10=%ld", (double)s->kp,
             (long)s->c00, (long)s->c10);
    return true;
}

bool spl06_read(spl06_t *s)
{
    if (!s->ok) return false;

    uint8_t meas = 0;
    if (i2c_rd(&s->i2c, REG_MEAS_CFG, &meas, 1) != ESP_OK) {
        s->ok = false;
        return false;
    }
    if ((meas & 0x30) != 0x30) {                   // bit5 温度就绪 + bit4 气压就绪
        return false;                              // 还没出新数据，下一轮再取
    }

    uint8_t b[6];
    if (i2c_rd(&s->i2c, REG_PRS_B2, b, sizeof(b)) != ESP_OK) {
        s->ok = false;
        return false;
    }
    float praw_sc = (float)s24(&b[0]) / s->kp;
    float traw_sc = (float)s24(&b[3]) / s->kt;

    float p = (float)s->c00
              + praw_sc * ((float)s->c10 + praw_sc * ((float)s->c20 + praw_sc * (float)s->c30))
              + traw_sc * (float)s->c01
              + traw_sc * praw_sc * ((float)s->c11 + praw_sc * (float)s->c21);
    float t = (float)s->c0 * 0.5f + (float)s->c1 * traw_sc;

    if (!(p > 30000.0f && p < 120000.0f)) {        // 30–120 kPa 之外的都当垃圾
        return false;
    }
    s->last_pa = p;
    s->last_tc = t;
    return true;
}
