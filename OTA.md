# 刘工 C3 OTA 原型

## 设计

Android 设置页的「固件升级」只连接已绑定的主设备，先读取 OTA 协议版本 `01 01 A5`，再逐帧发送本地 `.bin`：`F0 + uint32_le(size)`，`F1 + uint32_le(offset) + data`（数据不超过 240 字节且不超过协商 MTU），`F2` 完成。设备将镜像写入非运行分区；`esp_ota_end()` 验签通过并成功设置启动分区后，才对 `F2` 返回写入成功，随后重启。断开连接时会终止未完成的传输。App 确认的是板端验签与分区切换请求，不等于新固件已运行；需重连或查看串口确认。

当前实现是**原型**：BLE 现有链路尚未做配对/链路加密，安全边界是签名镜像；攻击者可阻断或擦写到失败，但不能让未签名镜像启动。生产前应增加 BLE bonding/白名单和版本回滚策略。

## 签名

IDF 5.4.2 支持 `CONFIG_SECURE_SIGNED_APPS_NO_SECURE_BOOT=y` 与 `CONFIG_SECURE_SIGNED_ON_UPDATE_NO_SECURE_BOOT=y`，不烧 eFuse secure boot，但 OTA API 验证签名。`ota_signing_key.pem` 只从本地安全位置提供，已加入 `.gitignore`；不要将测试私钥、生产私钥或声称生产签名的产物提交/发布。

本地测试可生成一次性 key（仅 scratch）：

```bash
umask 077
D=$(mktemp -d "$TMPDIR/liugong-ota.XXXXXX")
espsecure.py generate_signing_key --version 2 "$D/test-key.pem"
printf 'CONFIG_SECURE_BOOT_SIGNING_KEY="%s/test-key.pem"\n' "$D" > "$D/sign.defaults"
idf.py -B "$D/build" -D IDF_TARGET=esp32c3 -D "SDKCONFIG=$D/sdkconfig" \
    -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;$D/sign.defaults" build
```

## 首次 USB 迁移（保留 NVS）

当前旧固件是 single-app 4MB；`partitions_ota.csv` 将 NVS 保持在 `0x9000`、大小 `0x6000`，新增 `otadata` 并使用 `ota_0/ota_1`。首次必须 USB 写入**完整镜像集合**，不能只写 app：

1. 先备份全片（示例端口，勿盲写）：`esptool.py --chip esp32c3 -p /dev/ttyUSB0 read_flash 0x0 0x400000 backup-before-ota.bin`。
2. 确认 `build/flash_args` 的分区地址与 `partitions_ota.csv` 一致，确认设备是 4MB。
3. 用 `idf.py -p /dev/ttyUSB0 flash` 写 bootloader、partition-table、初始 app；这会重建分区表但不会主动擦除 NVS。不要使用 `erase-flash`。
4. 上电后确认串口日志和 `otadata` 选择正常，再由 App 发送同一签名体系的 OTA app。

风险：跨分区布局迁移不是硬件验证；若旧版本把数据写在非 NVS 区、分区表实际不同、或误用整片擦除，数据会丢失。恢复只能用 USB 备份/重烧；无硬件验证前不要对现场设备执行。

## 验证状态

已加入固件协议、双 OTA 分区、签名验证配置和独立 Android Activity。未 flash、未 publish、未声称硬件成功。