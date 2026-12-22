#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Signed-image BLE OTA protocol. The ESP-IDF image signature is the trust boundary.
 * F0: begin, LE32 total image size
 * F1: chunk, LE32 offset, up to 240 bytes
 * F2: finish (no payload); esp_ota_end verifies the signed image before boot switch.
 */
bool ota_ble_handle(const uint8_t *data, size_t len);
bool ota_ble_active(void);
void ota_ble_abort(void);
