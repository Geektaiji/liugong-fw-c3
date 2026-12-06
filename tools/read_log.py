#!/usr/bin/env python3
"""esptool 硬复位（此时串口是关的）→ 等 2 s → 再打开串口读日志。
这样复位瞬间 CDC 不是打开状态，ROM 不会把启动请求当成下载请求。"""
import subprocess
import time

import serial

PORT = "/dev/ttyACM0"

print("== 1. esptool 硬复位（串口关闭）==")
r = subprocess.run(["esptool", "--port", PORT, "--no-stub", "--after", "hard_reset",
                    "chip-id"], capture_output=True, text=True)
print(r.stdout.strip().splitlines()[-1] if r.stdout else r.stderr[-200:])

time.sleep(2.0)

print("== 2. 打开串口读 8 s ==")
try:
    s = serial.Serial(PORT, 115200, timeout=0.2)
except Exception as e:
    print("open fail:", e)
    raise SystemExit
s.dtr = False
s.rts = False
t0 = time.time()
buf = b""
while time.time() - t0 < 8:
    try:
        d = s.read(8192)
    except Exception as e:
        print("[掉线]", e)
        break
    if d:
        buf += d
s.close()
print(buf.decode("utf-8", "replace")[:4000])
