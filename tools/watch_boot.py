#!/usr/bin/env python3
"""插上/复位后自动抓日志 + 同时扫 BLE。
用法：python tools/watch_boot.py [秒数]
掉线（重新枚举）会自己重开端口，所以拔插 USB 也不会丢。
"""
import subprocess
import sys
import threading
import time

import serial

PORT = "/dev/ttyACM0"
DUR = int(sys.argv[1]) if len(sys.argv) > 1 else 60

ble_out = []


def ble_scan():
    t0 = time.time()
    while time.time() - t0 < DUR:
        try:
            r = subprocess.run(["bluetoothctl", "--timeout", "12", "scan", "on"],
                               capture_output=True, text=True, timeout=20)
            for line in r.stdout.splitlines():
                if "LG-STEP" in line or "10:20:BA" in line.upper():
                    ble_out.append(line.strip())
        except Exception:
            time.sleep(2)


th = threading.Thread(target=ble_scan, daemon=True)
th.start()

print(f"== 监听 {DUR} s：现在请拔插 USB（或按 RST）==", flush=True)
t0 = time.time()
buf = b""
while time.time() - t0 < DUR:
    try:
        s = serial.Serial(PORT, 115200, timeout=0.2)
    except Exception:
        time.sleep(0.5)
        continue
    try:
        s.dtr = False
        s.rts = False
    except Exception:
        pass
    while time.time() - t0 < DUR:
        try:
            d = s.read(8192)
        except Exception:
            print("[掉线，等重新枚举]", flush=True)
            break
        if d:
            buf += d
            txt = d.decode("utf-8", "replace")
            for line in txt.splitlines():
                if line.strip():
                    print("  " + line.strip(), flush=True)
    try:
        s.close()
    except Exception:
        pass

print("== BLE 扫描结果 ==", flush=True)
print("\n".join(ble_out) if ble_out else "（没扫到 LG-STEP / 10:20:BA）")
print("== 串口总共收到", len(buf), "字节 ==")
