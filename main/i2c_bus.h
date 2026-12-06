/* I2C 总线与读写小工具：MPU-6050（0x68）与 SPL06-001（0x76/0x77）共用一条总线。
 * 用 IDF 5.x 的新驱动 driver/i2c_master.h；引脚按接线图：SDA=GPIO4，SCL=GPIO5。 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

typedef struct {
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t dev;
    uint8_t addr;
    bool open;
} i2c_dev_t;

esp_err_t i2c_bus_init(int sda_gpio, int scl_gpio, uint32_t hz);
esp_err_t i2c_dev_open(i2c_dev_t *d, uint8_t addr, uint32_t hz);
esp_err_t i2c_rd(i2c_dev_t *d, uint8_t reg, uint8_t *out, size_t n);
esp_err_t i2c_wr(i2c_dev_t *d, uint8_t reg, uint8_t val);
bool i2c_ping(i2c_dev_t *d);
/* 扫一遍总线上 0x00..0x7F，把地址填进 out（返回个数）。只用于开机日志 */
int i2c_scan(uint8_t *out, int max);
