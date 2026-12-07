#include "i2c_bus.h"

#include "esp_log.h"

static const char *TAG = "i2c";
static i2c_master_bus_handle_t s_bus = NULL;

esp_err_t i2c_bus_init(int sda_gpio, int scl_gpio, uint32_t hz)
{
    if (s_bus) return ESP_OK;
    i2c_master_bus_config_t cfg = {
        .i2c_port = -1,                 // 自动选口
        .sda_io_num = sda_gpio,
        .scl_io_num = scl_gpio,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,   // 模块自带 4.7k/10k，内部上拉只是兜底
    };
    esp_err_t err = i2c_new_master_bus(&cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bus init failed: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "I2C ready: SDA=%d SCL=%d %lu Hz", sda_gpio, scl_gpio, (unsigned long)hz);
    return ESP_OK;
}

esp_err_t i2c_dev_open(i2c_dev_t *d, uint8_t addr, uint32_t hz)
{
    if (!s_bus) return ESP_ERR_INVALID_STATE;

    /* 同一个地址已经开过就直接复用。传感器没接时上层每 3 s 重试一次，
     * 每次都 add_device 会不断泄漏 bus 上的 device handle。 */
    if (d->open && d->dev && d->addr == addr) return ESP_OK;
    if (d->open && d->dev) {
        i2c_master_bus_rm_device(d->dev);      /* 换地址（0x46 → 0x47 这种）：先摘旧的 */
        d->dev = NULL;
        d->open = false;
    }

    d->addr = addr;
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = hz,
    };
    esp_err_t err = i2c_master_bus_add_device(s_bus, &cfg, &d->dev);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "add device 0x%02x failed: %s", addr, esp_err_to_name(err));
        d->open = false;
        return err;
    }
    d->open = true;
    return ESP_OK;
}

esp_err_t i2c_rd(i2c_dev_t *d, uint8_t reg, uint8_t *out, size_t n)
{
    if (!d || !d->open) return ESP_ERR_INVALID_STATE;
    return i2c_master_transmit_receive(d->dev, &reg, 1, out, n, 100);
}

esp_err_t i2c_wr(i2c_dev_t *d, uint8_t reg, uint8_t val)
{
    if (!d || !d->open) return ESP_ERR_INVALID_STATE;
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(d->dev, buf, 2, 100);
}

bool i2c_ping(i2c_dev_t *d)
{
    if (!d || !d->open) return false;
    return i2c_master_probe(s_bus, d->addr, 50) == ESP_OK;
}

int i2c_scan(uint8_t *out, int max)
{
    if (!s_bus) return 0;
    int n = 0;
    for (uint8_t a = 0x08; a < 0x78 && n < max; a++) {
        if (i2c_master_probe(s_bus, a, 20) == ESP_OK) out[n++] = a;
    }
    return n;
}
