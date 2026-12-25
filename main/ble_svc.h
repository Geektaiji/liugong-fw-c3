/* BLE：把爬楼读数发给手机 App（刘工计步 v1.7.0 的「连接蓝牙硬件」）。
 * 服务 6E400010-B5A3-F393-E0A9-E50E24DCCA9E
 *   RX 6E400011 (write)   0x02 清零 / 0x04 气压基准复位 / 0x05 <cm> 设置台阶识别高度(3~40cm)
 *   TX 6E400012 (notify)  每 1 s 一包 20 字节小端（格式见 App 的 StairPacket.java）
 * 广播里放 128 位服务 UUID（App 按它过滤），名字放 scan response。 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void (*ble_cmd_cb_t)(const uint8_t *data, size_t len);

bool ble_start(ble_cmd_cb_t on_cmd);
void ble_notify(const uint8_t *data, size_t len);
bool ble_connected(void);
int  ble_mtu(void);
const char *ble_dev_name(void);
