#include "mpu6050.h"

#include "esp_log.h"

static const char *TAG = "mpu";

#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75

bool mpu_init(mpu_t *m, i2c_dev_t *dev)
{
    m->i2c = *dev;
    m->ok = false;
    m->whoami = 0;

    if (!i2c_ping(&m->i2c)) {
        ESP_LOGW(TAG, "0x%02x 没有应答（接线或供电？）", m->i2c.addr);
        return false;
    }
    if (i2c_rd(&m->i2c, REG_WHO_AM_I, &m->whoami, 1) != ESP_OK) {
        ESP_LOGW(TAG, "读 WHO_AM_I 失败");
        return false;
    }
    /* MPU-6050 是 0x68；MPU-6500 是 0x70，MPU-9250 是 0x71。都按同一套寄存器用 */
    if (m->whoami != 0x68 && m->whoami != 0x70 && m->whoami != 0x71) {
        ESP_LOGW(TAG, "WHO_AM_I=0x%02x，不像 MPU 系列", m->whoami);
        return false;
    }

    i2c_wr(&m->i2c, REG_PWR_MGMT_1, 0x00);      // 唤醒，内部 8 MHz 时钟
    i2c_wr(&m->i2c, REG_SMPLRT_DIV, 4);         // 1 kHz / (1+4) = 200 Hz
    i2c_wr(&m->i2c, REG_CONFIG, 0x03);          // DLPF 42 Hz（挡电机与脚步高频）
    i2c_wr(&m->i2c, REG_GYRO_CONFIG, 0x08);     // ±500 °/s
    i2c_wr(&m->i2c, REG_ACCEL_CONFIG, 0x10);    // ±8 g（落地冲击大）

    m->ok = true;
    ESP_LOGI(TAG, "MPU ok: WHO_AM_I=0x%02x, ±8g/±500dps, 200Hz, DLPF 42Hz", m->whoami);
    return true;
}

bool mpu_read(mpu_t *m, float acc[3], float gyr[3])
{
    if (!m->ok) return false;
    uint8_t b[14];
    if (i2c_rd(&m->i2c, REG_ACCEL_XOUT_H, b, sizeof(b)) != ESP_OK) {
        m->ok = false;          // 掉线了，交给上层重连
        return false;
    }
    for (int i = 0; i < 3; i++) {
        int16_t raw = (int16_t)((b[i * 2] << 8) | b[i * 2 + 1]);
        acc[i] = raw / 4096.0f;             // ±8g → 4096 LSB/g
        raw = (int16_t)((b[8 + i * 2] << 8) | b[8 + i * 2 + 1]);
        gyr[i] = raw / 65.5f;               // ±500°/s → 65.5 LSB/(°/s)
    }
    return true;
}
