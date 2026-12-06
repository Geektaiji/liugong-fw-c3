#!/usr/bin/env python3
# 找出能让 C3 正常启动的 DTR/RTS 组合：CDC 固定引脚电平 + JTAG 复位，再看串口 banner。
import subprocess
import time

import serial

PORT = "/dev/ttyACM0"


def jtag_reset():
    # 不给 shutdown 命令，靠 timeout 结束 openocd（reset run 在 1 s 内就做完了）
    subprocess.run(
        ["timeout", "6", "openocd", "-f", "board/esp32c3-builtin.cfg",
         "-c", "init; reset run"],
        capture_output=True, text=True)


def probe(dtr, rts, dur=3.5):
    s = serial.Serial(PORT, 115200, timeout=0.2)
    s.dtr = dtr
    s.rts = rts
    time.sleep(0.2)
    jtag_reset()
    time.sleep(0.4)
    t0 = time.time()
    buf = b""
    while time.time() - t0 < dur:
        try:
            d = s.read(8192)
        except Exception:
            break
        if d:
            buf += d
    s.close()
    t = buf.decode("utf-8", "replace")
    boot = [l.strip() for l in t.splitlines() if "boot:" in l]
    app = [l.strip() for l in t.splitlines()
           if ("step:" in l or "BLE" in l or "启动" in l or "I2C" in l)]
    return boot[:1], app[:4], len(t)


for dtr in (False, True):
    for rts in (False, True):
        boot, app, n = probe(dtr, rts)
        print(f"dtr={int(dtr)} rts={int(rts)}  ({n} bytes) boot={boot} app={app}")
