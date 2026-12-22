#include "ota_ble.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include "sdkconfig.h"

#if !CONFIG_SECURE_SIGNED_ON_UPDATE
#error "BLE OTA requires ESP-IDF signature verification on update"
#endif

static const char *TAG = "ota_ble";
static esp_ota_handle_t s_handle;
static const esp_partition_t *s_part;
static uint32_t s_size, s_next;
static bool s_active;

bool ota_ble_active(void) { return s_active; }

void ota_ble_abort(void)
{
    if (s_active) esp_ota_abort(s_handle);
    s_active = false;
}

static void restart_after_reply(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(750));
    esp_restart();
}

bool ota_ble_handle(const uint8_t *d, size_t n)
{
    if (!d || n < 1) return false;
    if (d[0] == 0xF0) {
        if (n != 5 || s_active) return false;
        memcpy(&s_size, d + 1, 4);
        if (s_size < 4096 || s_size > 0x300000) return false;
        s_part = esp_ota_get_next_update_partition(NULL);
        if (!s_part || s_size > s_part->size || esp_ota_begin(s_part, s_size, &s_handle) != ESP_OK) return false;
        s_next = 0; s_active = true;
        ESP_LOGW(TAG, "OTA 开始 size=%lu（仅接受 ESP-IDF 签名镜像）", (unsigned long)s_size);
        return true;
    }
    if (d[0] == 0xF1) {
        if (!s_active || n <= 5) return false;
        uint32_t off; memcpy(&off, d + 1, 4);
        if (off != s_next || n - 5 > 240 || off + n - 5 > s_size) return false;
        if (esp_ota_write(s_handle, d + 5, n - 5) != ESP_OK) return false;
        s_next += (uint32_t)(n - 5); return true;
    }
    if (d[0] == 0xF2) {
        if (!s_active || n != 1 || s_next != s_size) return false;
        esp_err_t e = esp_ota_end(s_handle);
        s_active = false;
        if (e != ESP_OK) { ESP_LOGE(TAG, "签名/镜像校验失败: %s", esp_err_to_name(e)); return false; }
        e = esp_ota_set_boot_partition(s_part);
        if (e != ESP_OK) { ESP_LOGE(TAG, "切换启动分区失败: %s", esp_err_to_name(e)); return false; }
        ESP_LOGW(TAG, "OTA 完成，重启进入新固件");
        if (xTaskCreate(restart_after_reply, "ota_restart", 2048, NULL, 3, NULL) != pdPASS) {
            ESP_LOGE(TAG, "重启任务创建失败；请手工重启");
        }
        return true;
    }
    return false;
}
