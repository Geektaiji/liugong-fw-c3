#include "icm42688.h"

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

/* FS_SEL 左移 5 位；ODR 编码 0x08 = 100 Hz */
#define GYRO_FS_500DPS (2 << 5)
#define ACCEL_FS_8G    (1 << 5)
#define ODR_100HZ      0x08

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
    /* 0x47 = ICM-42688-P；0x44/0x56 是 686/IIM42653 的 ID，寄存器布局相同 */
    if (m->whoami != ICM42688_WHO_AM_I_VAL && m->whoami != 0x44 && m->whoami != 0x56) {
        ESP_LOGW(TAG, "WHO_AM_I=0x%02x（期望 0x47），仍按 ICM-4268x 寄存器布局试",
                 m->whoami);
    }

    /* 软复位：先回到确定的寄存器状态，免得模块上电时残留旧配置 */
    if (i2c_wr(&m->i2c, REG_DEVICE_CONFIG, BIT_SOFT_RESET) != ESP_OK) {
        ESP_LOGW(TAG, "软复位写失败");
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(3));          /* 手册：复位 1 ms，留 3 ms */
    for (int i = 0; i < 5; i++) {          /* 复位后 I2C 要缓一下才回到正常 */
        if (read_whoami(m) && m->whoami == ICM42688_WHO_AM_I_VAL) break;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (m->whoami != ICM42688_WHO_AM_I_VAL && m->whoami != 0x44 && m->whoami != 0x56) {
        ESP_LOGW(TAG, "复位后 WHO_AM_I=0x%02x 仍不对，放弃", m->whoami);
        return false;
    }

    /* 量程与速率可以带传感器处于关闭状态时写，先写再开电源模式 */
    esp_err_t e1 = i2c_wr(&m->i2c, REG_GYRO_CONFIG0, GYRO_FS_500DPS | ODR_100HZ);
    esp_err_t e2 = i2c_wr(&m->i2c, REG_ACCEL_CONFIG0, ACCEL_FS_8G | ODR_100HZ);
    /* UI 滤波带宽 = ODR/2（0x0 = 最大带宽）；脚步冲击是低频，带宽留着更不容易削峰 */
    esp_err_t e3 = i2c_wr(&m->i2c, REG_GYRO_ACCEL_CONFIG0, 0x00);
    esp_err_t e4 = i2c_wr(&m->i2c, REG_PWR_MGMT0, PWR_MODE_MASK);
    if (e1 || e2 || e3 || e4) {
        ESP_LOGW(TAG, "配置写失败 (%s %s %s %s)", esp_err_to_name(e1), esp_err_to_name(e2),
                 esp_err_to_name(e3), esp_err_to_name(e4));
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(IMU_STARTUP_MS));

    /* 读回确认：配错的量程会让读数差 2/4/8 倍，必须回读核对 */
    uint8_t g0 = 0, a0 = 0, p0 = 0;
    if (i2c_rd(&m->i2c, REG_GYRO_CONFIG0, &g0, 1) != ESP_OK ||
        i2c_rd(&m->i2c, REG_ACCEL_CONFIG0, &a0, 1) != ESP_OK ||
        i2c_rd(&m->i2c, REG_PWR_MGMT0, &p0, 1) != ESP_OK) {
        ESP_LOGW(TAG, "配置回读失败");
        return false;
    }
    if (g0 != (GYRO_FS_500DPS | ODR_100HZ) || a0 != (ACCEL_FS_8G | ODR_100HZ) ||
        (p0 & PWR_MODE_MASK) != PWR_MODE_MASK) {
        ESP_LOGW(TAG, "配置没落地：GYRO_CONFIG0=0x%02x ACCEL_CONFIG0=0x%02x PWR_MGMT0=0x%02x",
                 g0, a0, p0);
        return false;
    }

    float a[3], g[3];
    if (!icm42688_read(m, a, g)) {
        ESP_LOGW(TAG, "首次读数失败");
        return false;
    }

    m->ok = true;
    ESP_LOGI(TAG, "ICM42688 ok: WHO_AM_I=0x%02x, ±8g/±500dps, %d Hz, 首读 |a|=%.3f g",
             m->whoami, ICM42688_ODR_HZ, (double)(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]));
    return true;
}

bool icm42688_read(icm42688_t *m, float acc[3], float gyr[3])
{
    if (!m->ok) return false;

    uint8_t b[14];   /* TEMP[2] ACCEL X/Y/Z[6] GYRO X/Y/Z[6]，大端 */
    if (i2c_rd(&m->i2c, REG_DATA_1D, b, sizeof(b)) != ESP_OK) {
        m->ok = false;              /* 掉线，交给上层重连 */
        return false;
    }

    for (int i = 0; i < 3; i++) {
        acc[i] = icm_accel_raw_to_g(icm_be16(&b[2 + i * 2]));
        gyr[i] = icm_gyro_raw_to_dps(icm_be16(&b[8 + i * 2]));
    }
    return true;
}
