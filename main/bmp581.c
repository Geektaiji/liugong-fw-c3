#include "bmp581.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "sensor_conv.h"

static const char *TAG = "bmp";

#define REG_CHIP_ID    0x01
#define REG_INT_SOURCE 0x15
#define REG_INT_STATUS 0x27
#define REG_STATUS     0x28
#define REG_OSR_CONFIG 0x36
#define REG_ODR_CONFIG 0x37
#define REG_CMD        0x7E
#define REG_DATA_1D    0x1D   /* TEMP_XLSB 起连续 6 字节 */

#define CMD_SOFT_RESET 0xB6

#define STATUS_NVM_RDY   0x02
#define INT_SOURCE_DRDY  0x01   /* INT_SOURCE.drdy_data_reg_en：不清它 INT_STATUS.DRDY 永远不置位 */
#define INT_STATUS_DRDY  0x01
#define INT_STATUS_POR   0x10

/* OSR：温度 2 倍、压力 32 倍（0.06 Pa 级噪声，约 0.5 cm 高度），压力使能 */
#define OSR_TEMP_2X   0x01
#define OSR_PRESS_32X (0x05 << 3)
#define PRESS_EN      0x40

#define ODR_20HZ      (0x15 << 2)
#define DEEP_DISABLE  0x80
#define POWMODE_NORMAL 0x01

bool bmp581_init(bmp581_t *b, i2c_dev_t *dev)
{
    memset(b, 0, sizeof(*b));
    b->i2c = *dev;
    b->ok = false;

    if (!i2c_ping(&b->i2c)) {
        ESP_LOGW(TAG, "0x%02x 没有应答（接线或供电？）", b->i2c.addr);
        return false;
    }
    if (i2c_rd(&b->i2c, REG_CHIP_ID, &b->id, 1) != ESP_OK) {
        ESP_LOGW(TAG, "读 CHIP_ID 失败");
        return false;
    }
    if (b->id != BMP581_CHIP_ID && b->id != BMP581_CHIP_ID_ALT) {
        ESP_LOGW(TAG, "CHIP_ID=0x%02x（期望 0x50/0x51），不是 BMP581", b->id);
        return false;
    }

    /* 软复位，等 2 ms；随后必须等 NVM 加载完才能配置 */
    if (i2c_wr(&b->i2c, REG_CMD, CMD_SOFT_RESET) != ESP_OK) {
        ESP_LOGW(TAG, "软复位写失败");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(5));

    /* 复位完成后 INT_STATUS.por=1（Bosch 官方 API 就是这么确认复位的）。
     * INT_STATUS 是**读后清零**：这里必须读掉那一次 POR，否则 init 后第一次
     * read 会读到 POR=1 被当成"芯片掉电复位"，进而反复重配死循环。 */
    {
        uint8_t is = 0;
        if (i2c_rd(&b->i2c, REG_INT_STATUS, &is, 1) == ESP_OK) {
            if (!(is & INT_STATUS_POR)) {
                ESP_LOGW(TAG, "复位后 INT_STATUS=0x%02x 没看到 POR 位（0x10），继续", is);
            }
        }
    }

    bool nvm_ok = false;
    for (int i = 0; i < 20; i++) {
        uint8_t st = 0;
        if (i2c_rd(&b->i2c, REG_STATUS, &st, 1) == ESP_OK && (st & STATUS_NVM_RDY)) {
            nvm_ok = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (!nvm_ok) {
        ESP_LOGW(TAG, "NVM 一直没就绪（STATUS 读不到或芯片没供好电）");
        return false;
    }

    if (i2c_wr(&b->i2c, REG_OSR_CONFIG, OSR_TEMP_2X | OSR_PRESS_32X | PRESS_EN) != ESP_OK ||
        i2c_wr(&b->i2c, REG_ODR_CONFIG, DEEP_DISABLE | ODR_20HZ | POWMODE_NORMAL) != ESP_OK) {
        ESP_LOGW(TAG, "配置写失败");
        return false;
    }
    /* INT_SOURCE 复位值是 0x00：数据就绪中断源默认关闭，此时就算轮询 INT_STATUS，
     * DRDY 位也永远是 0（POR 位例外）。这里不用 INT 引脚，但仍要把 drdy 使能打开，
     * 否则 INT_STATUS 读出来恒 0x00，表现为"有数据却永远等不到 DRDY"。 */
    if (i2c_wr(&b->i2c, REG_INT_SOURCE, INT_SOURCE_DRDY) != ESP_OK) {
        ESP_LOGW(TAG, "INT_SOURCE 写失败");
        return false;
    }

    /* 回读核对：ODR/POWERMODE 写失败会停在 standby，表现为"一直没新数据" */
    uint8_t osr = 0, odr = 0;
    if (i2c_rd(&b->i2c, REG_OSR_CONFIG, &osr, 1) != ESP_OK ||
        i2c_rd(&b->i2c, REG_ODR_CONFIG, &odr, 1) != ESP_OK) {
        ESP_LOGW(TAG, "配置回读失败");
        return false;
    }
    if (!(osr & PRESS_EN) || (odr & 0x03) != POWMODE_NORMAL) {
        ESP_LOGW(TAG, "配置没落地：OSR_CONFIG=0x%02x ODR_CONFIG=0x%02x（POWERMODE=%u）",
                 osr, odr, (unsigned)(odr & 0x03));
        return false;
    }

    /* 等第一个有效转换结果：20 Hz 下一个周期 50 ms，最多等 ~500 ms */
    b->ok = true;
    bool got = false;
    for (int i = 0; i < 25 && b->ok; i++) {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (bmp581_read(b)) { got = true; break; }
    }
    if (!got) {
        ESP_LOGW(TAG, "BMP581 ID=0x%02x 配置已写入但 500 ms 内没读到有效数据（POWERMODE 或供电？）", b->id);
        b->ok = false;
        return false;
    }
    ESP_LOGI(TAG, "BMP581 ok: ID=0x%02x, 20 Hz/32x, 首读 %.2f Pa (%.2f °C)",
             b->id, (double)b->last_pa, (double)b->last_tc);
    return true;
}

bool bmp581_read(bmp581_t *b)
{
    if (!b->ok) return false;

    uint8_t st = 0;
    if (i2c_rd(&b->i2c, REG_INT_STATUS, &st, 1) != ESP_OK) {
        b->ok = false;
        return false;
    }
    if (st & INT_STATUS_POR) {
        /* 芯片自己复位过（掉电/复位脚抖动），配置丢了，交给上层重连重配 */
        ESP_LOGW(TAG, "芯片报告上电复位，重新初始化");
        b->ok = false;
        return false;
    }
    if (!(st & INT_STATUS_DRDY)) return false;   /* 这一轮没有新样本，正常 */

    uint8_t d[6];
    if (i2c_rd(&b->i2c, REG_DATA_1D, d, sizeof(d)) != ESP_OK) {
        b->ok = false;
        return false;
    }

    int32_t traw = bmp_s24(d[0], d[1], d[2]);
    uint32_t praw = bmp_u24(d[3], d[4], d[5]);
    float t = bmp_temp_c(traw);
    float p = bmp_press_pa(praw);

    /* 量程外一律当垃圾：I2C 假读、芯片没供好电、寄存器还没更新都会掉到这里 */
    if (!(p > 30000.0f && p < 120000.0f) || !(t > -40.0f && t < 85.0f)) {
        b->bad_cnt++;
        if (b->bad_cnt == 1 || b->bad_cnt % 100 == 0) {
            ESP_LOGW(TAG, "读数超量程 p=%.1f Pa t=%.2f °C（累计 %lu 次）",
                     (double)p, (double)t, (unsigned long)b->bad_cnt);
        }
        return false;
    }

    b->last_pa = p;
    b->last_tc = t;
    return true;
}
