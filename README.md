# 刘工计步 · 爬楼传感器固件（ESP32-C3 + ICM-42688-P + BMP-581）

配合手机 App [Geektaiji/liugong-jibu](https://github.com/Geektaiji/liugong-jibu) v1.7.0 使用：
App 爬楼页的「连接蓝牙硬件」搜到本设备后，台阶数 / 楼层 / 爬楼用时以本设备读数为准。

传感器两套硬件共用一份代码，`main/main.c` 顶部两个开关切换：

| 开关 | =1（当前默认） | =0（旧件，仍可编） |
|---|---|---|
| `USE_ICM42688` | ICM-42688-P，±8 g / ±500 dps / 100 Hz | MPU-6050 |
| `USE_BMP581` | BMP-581，20 Hz / 32 倍过采样，片内已补偿 | SPL06-001 |

IMU 运行期自动认件，不用改开关重编：正牌 ICM-42688/42605/42670 在 0x68/0x69（WHO_AM_I 0x75），
**华轩阳 HXY 版 ICM-42688P 在 0x19/0x18（WHO_AM_I 0x01=0x6A，另一套寄存器表）**，MPU 在 0x68/0x69。

## 现在到哪一步了（2026-12-07）

```
[x] 硬件选型、引脚分配、接线图（PDF 在 App 仓库 docs/爬楼传感器接线图.pdf）
[x] 固件骨架：I2C + 爬楼判定 + NimBLE GATT + 按键/LED/电池（原 MPU-6050 + SPL06）
[x] 编译通过（IDF 5.4.2，app 586 KB，分区余量 62%），烧写并校验 hash
[x] 板上跑起来：BLE 广播 LG-STEP-2010，手机 App 已成功连接（用户确认）
[x] ICM-42688-P + BMP-581 驱动写完，编译通过（588 KB，62% 余量），主机单测全绿
[x] 新件焊上后烧录验证读数（2026-12-19：ICM-42605 0x42 + BMP-581 0x47 都认到，气压 102245 Pa / 17.8 ℃，20 Hz 稳定输出）
[ ] 实走标定：站立噪声 / 5 级踏高 / 10 层漂移
[ ] 可选改进：BLE 发射功率 +9 dBm、广播名后缀修正、ZUPT 积分
```

**还没解决的问题（都不影响当前使用）**

| 事项 | 影响 | 处理 |
|---|---|---|
| 广播名后缀是 `-2010`（实际 MAC 尾部 `b2a2`） | 只是不好看，不影响连接 | 下次刷固件时一起改（`ble_svc.c` 取地址字节的顺序） |
| BLE 发射功率默认 0 dBm | 近距离够用；远距离或金属环境会掉 | 手机连不稳时再拉到 +9 dBm |
| 传感器未接，日志每 3 s 报"还没认到传感器" | 正常现象，不影响 BLE | 焊上线就会自己认出来（每 3 s 重试 I2C，不用重烧） |

## 标定录制（2026-12-22，配 App v1.8.3）

```
RX 0x06   开始标定：清零会话 + 取气压零点 + 开始录每一步（0xCA 帧）
RX 0x07   停止标定，开始把记录倒出（20 ms 一条，20 ms 间隔）
RX 0x08   重发记录（App 没接全时用）
```

- 记录每条**步事件**（不只台阶）：`t_ms u32 | rise_cm i16 | peak_cg u16 | gap_ms u16 | yaw_ddeg i16 | flags u8`（14 B，最多 160 条）
- 0xCA 帧 20 字节：`[0]=0xCA [1]=seq [2]=total [3]=0 [4..17]=记录 [19]=0x5A`，走原 TX 通知；老 App 因尾字节不是 0xA5 会忽略
- 开机后静置 3 s 自动取一次零点（步数为 0 时）；长按 / 0x04 复位仍保留
- 转角 yaw = 陀螺绕重力轴积分，用来认平台转弯

## 硬件

```
ESP32-C3 SuperMini   SDA=GPIO4  SCL=GPIO5   （两颗传感器共用一条 I2C，400 kHz）

新版（默认）
ICM-42688-P 模块     VCC/GND/SCL/SDA 四根线即可；AD0→板上跳接，0x68 或 0x69（固件两个都试）；
                     CS 板上已上拉＝I2C 模式，别动；INT1→GPIO3（未用）
BMP-581 (SEN0667)    VCC/GND/SCL/SDA 四根线即可；**CSB、SDO 悬空**——这两个脚只在 SPI 模式有效，
                     地址靠板上 0x47/0x46 焊盘（出厂 0x47），固件 0x47/0x46 都试；
                     不要用 SDO 拉 GND 改地址（SDO 是 SPI 数据脚，会跟板上焊盘打架）
                     供电只吃 3.3 V，别接 5 V

旧版（开关置 0）
MPU-6050 (GY-521)    AD0→GND = 0x68；INT→GPIO3（未用）
SPL06-001            SDO→GND = 0x76（0x77）；CSB→3V3（I2C 模式）

按键 GPIO10 → GND     短按清零 / 长按 1 s 气压基准复位
LED  GPIO1            广播中 1 Hz 闪 / 已连接常亮 / 没传感器双闪 / BLE 起不来 5 Hz 快闪
电池 ADC GPIO0        VBAT 100k/100k 分压
别用 GPIO2/8/9（strapping）、GPIO18/19（原生 USB）、GPIO20/21（UART0 调试）
```

**地址别记混**：ICM-42688 / ICM-42605 / MPU-6050 都是 0x68（`WHO_AM_I`(0x75) 分别
0x47 / **0x42** / 0x68 区分；42686=0x44、IIM42653=0x56 也落在同一寄存器布局里）。
廉价「ICM-42688」模块实测发的是 **ICM-42605** 的片，固件运行期按 WHO_AM_I 自动认件
（0x47/0x42/0x44/0x56 → ICM 路径，0x68/0x70/0x71 → MPU 路径），不用改开关重编。
BMP-581 是 **0x46/0x47**，和 SPL06 的 0x76/0x77 完全不同。接法见图纸
`liugong-jibu/docs/爬楼传感器接线图.pdf`（Rev D，2026-12-08 完整版：I2C + 电源链 + 按键/灯/分压）。

**VOFA+ 看实时波形**：`VOFA_OUTPUT=1` 编出来的固件把日志全关、串口只吐 FireWater 文本帧
（约 90~100 Hz，9 通道）：
`ax,ay,az,gx,gy,gz,|a|,roll,pitch\n`（加速度 g、陀螺 °/s、模长 g、姿态角 °）
```bash
idf.py -B build-vofa -DVOFA_OUTPUT=1 build            # 单独 build 目录，不覆盖正式固件
idf.py -B build-vofa -p /dev/ttyACM0 flash            # 烧 VOFA 版
idf.py -B build -p /dev/ttyACM0 flash                 # 烧回正常固件（build/ 里是正式版）
```
VOFA+ 引擎选 FireWater、波特率 115200；复位瞬间会混进几行 bootloader 日志，清一下缓存即可。

卡尔曼对照版：`idf.py -B build-vofa-kalman -DVOFA_OUTPUT=1 -DVOFA_KALMAN=1 build`。
保留原 9 路，追加第 10～12 路零偏校正后的卡尔曼角速度 X/Y/Z（°/s）、第 13 路绕竖直方向累计转角（°，上电相对值）、第 14 路校准完成标志。上电后固定模块，等第 14 路为 1 再使用后四路测量值；持续微动会影响零偏。对比原始和滤波后的 Z 轴请同时画第 6、12 路，用同一帧和同一时段比较。没有磁力计时第 13 路不是绝对航向，也可能随时间漂移。

主机回归测试：`gcc -Wall -Wextra -Werror -I main tests/test_vofa_kalman.c -lm -o "$TMPDIR/test_vofa_kalman" && "$TMPDIR/test_vofa_kalman"`。

**BMP-581 驱动坑（已踩）**：
1. `INT_STATUS`(0x27) 是**读后清零**，且软复位后 `por` 位(bit4)会自动置 1。init 里若不在复位后
   先读一次 `INT_STATUS` 把它清掉，之后每次 `bmp581_read()` 都会读到 POR=1 被当成"芯片掉电复位"，
   上层重连又软复位 → 每 3 s 死循环一次，永远读不到数。Bosch 官方 API 的 `bmp5_soft_reset()`
   同样是在复位后读 INT_STATUS 确认 POR=1。
2. `INT_SOURCE`(0x15) 复位值 0x00：**drdy 数据就绪中断源默认关闭**，这时 `INT_STATUS.drdy_data_reg`(bit0)
   永远不置位（数据寄存器其实在更新，只是状态位不出来）。不用 INT 引脚也要写 `INT_SOURCE=0x01`。
   自查法：连续读 0x1D..0x22 看数值是否每 50 ms 变化，再对比 INT_STATUS 恒 0x00 即可确认。
3. SEN0667 模块出厂地址是 **0x47**（不是 0x46），开机日志会有一行 `0x46 没有应答`，然后自动切 0x47，
   不是故障。`STATUS`(0x28) 只需等 bit1 nvm_rdy。

**ICM 驱动坑（已踩）**：`icm42688_read()` 开头就 `if (!m->ok) return false`，而 `icm42688_init()` 在
首次读数前 `m->ok` 还是 false ⇒ 初始化永远报「首次读数失败」。修法是在首次读数前置 `m->ok = true`
（失败由 read 自己置回 false）。另外新增芯片类型时，`imu_read_any()` 里选 ICM/MPU 分支的 kind 判断
必须一起覆盖，不然会拿未初始化的 mpu 结构去读、表现为「认到了但 3 s 后又变无 IMU」。

**华轩阳 HXY 版 ICM-42688P（规格书 C46550687，2026-12-23 加，`hxy_icm42688.c/.h`，kind=5）**
和正牌 InvenSense ICM-42688-P 寄存器表完全不一样，别套正牌的代码：
- I2C 地址 `0x19`（SDO/SA0 悬空或接高）/ `0x18`（接地，手册不推荐）；`WHO_AM_I` 在 **0x01 = 0x6A**；
  原来那套 `0x75=0x47` 在这边读出来是 0x00。
- 接线（手册 p44）：VDD(8)/VDDIO(5) 3.3V，各 100nF 到地；GND(6、7) 接地；SDA=SDX(14)、SCL=SCX(13)
  各 4.7k 上拉到 VDDIO；**CSB(12) 接 VDDIO（I2C 模式）**；SA0 悬空/接高；INT1(4)/INT2(9) 可选；
  2/3/10/11 是 OIS 接口悬空。它和 BMP581 共总线（GPIO4/5）不冲突。
- 寄存器：`PWR_CTRL(0x7D)` bit3 TMP/bit2 ACC/bit1 GYR；`ACC_CONF(0x40)` bit7 高性能+BWP[6:4]+ODR[3:0]；
  `ACC_RANGE(0x41)` FS[1:0] 00 ±2g/01 ±4g/10 ±8g/11 ±16g；`GYR_CONF(0x42)`/`GYR_RANGE(0x43)`
  （000 ±2000 / 001 ±1000 / 010 ±500 / 011 ±250 dps）；`SOFT_RST(0x4A)=0xA5`；数据 `0x0C` 起连读 12 字节
  大端（ACC XYZ H/L + GYR XYZ H/L）；`DATA_STAT(0x0B)` bit0 DRDY_ACC/bit1 DRDY_GYR/bit6/7 CONF_ERR；
  `TEMP(0x22/0x23)`：T=raw/512+23℃；`TIME(0x18~0x1A)` 24 位 39.06125us；自带计步 `STEP_CFG(0x3A)` bit0 EN、
  bit2 CLR，`STEP_COUNTER(0x3C/3D)`、`STEP_SRC(0x3B)` bit5:4 状态；特殊寄存器经 `SEG_SEL(0x7F)` 分页。
- **坑 1**：`PWR_CTRL=0`（关着）时写 `ACC_CONF/ACC_RANGE/GYR_CONF` 不落地（回读还是旧值/数据也不变），
  必须按手册先写 `0x7D=0x0E` 等 10ms 再配量程/速率（驱动里就是这个顺序）。
- **坑 2**：实测灵敏度是手册表的一半。四个量程逐个测，静止 |a| 按手册 16 位表算只有 0.47~0.49g；
  统一 ×2 后 0.95~0.97g。驱动 `acc_lsb` 取手册一半：±4g→4096、±8g→2048、±16g→1024 LSB/g。
  手册示例代码那个 `>>4 取 12 位` 也别照抄，它和自己的表对不上。
- 陀螺灵敏度暂按手册（±500dps→65.536 LSB/dps），晃动时能顶到 ±500.0 说明量程/换算没错；
  剧烈动作顶格的话把参数 id13 改 3（±2000 dps）。
- 实测对比（同固件、同 100Hz）：静止噪声 |a| std 1.5mg（100Hz；20Hz 降采样也是 1.5mg），
  昨天正牌 ICM-42670-P 的 20Hz CSV 是 2.3~3.7mg → 噪声不输；但精度差：HXY 静止 |a| 随姿态
  0.96（X 朝下）~1.08（Z 朝上）g（轴间灵敏度差 ~11%），正牌那颗 0.993~0.994g。
  结论：HXY 是便宜能用的克隆片，一般计步够用；要准就先做 6 面 1g 校准，比赛/精测还是用 42670-P。

板子实测：ESP32-C3 rev v0.4，4 MB flash，Wi-Fi MAC `10:20:ba:ad:b2:a0`，BLE MAC `10:20:ba:ad:b2:a2`。
原厂（万物互联 hub）固件整片备份在本机 `fw-backup/c3-hub-1020baadb2a0-4MB.bin`（不进仓库）。

## 两颗新件的关键事实（别按旧芯片的套路写）

**ICM-42688-P**：数据寄存器 0x1D 起连续 14 字节，一次读完 `TEMP[2] + ACCEL[6] + GYRO[6]`，**大端**。
量程/速率：`GYRO_CONFIG0`(0x4F) 与 `ACCEL_CONFIG0`(0x50) 都是 `FS_SEL[7:5] + ODR[3:0]`，
`010`=±500 dps、`001`=±8 g、ODR `1000`=100 Hz。电源模式在 `PWR_MGMT0`(0x4E)：
`ACCEL_MODE[1:0]`、`GYRO_MODE[3:2]`，`11`=低噪声。**写完 0x4E 要等 30 ms 以上**（陀螺启动时间），
否则头几帧是垃圾。软复位 `DEVICE_CONFIG`(0x11) bit0，等 1~3 ms。

**BMP-581**：和 SPL06 最大的区别是**不用读校准系数自己算多项式**——出厂把 NVM 系数写进片内补偿，
0x1D 起 6 字节就是补偿后的结果：温度 24 位有符号、LSB = 1/65536 °C；压力 24 位无符号、LSB = 1/64 Pa。
所以 `bmp581.c` 比 `spl06.c` 短一个数量级，也不会出现"系数全 0 就报废"。
配置在 `OSR_CONFIG`(0x36) 与 `ODR_CONFIG`(0x37)：`POWERMODE[1:0]` 置 1（normal）、
`DEEP_DISABLE`(bit7) 置 1、ODR 20 Hz = `0x15 << 2`。软复位是往 `CMD`(0x7E) 写 `0xB6`，等 2 ms，
**之后必须等 `STATUS`(0x28) bit1 NVM_RDY** 才能配置，否则写进去全无效。

## 算法（与 App 的 StairDetector 同源）

- 加速度 100 Hz，`|a|` 低通估重力 → 线性分量 → 1 s 峰值做自适应阈值 → 三点局部极大判步（最小间隔 300 ms）；
  只用模长，**与传感器安装方向无关**，换 IMU 不用改 `stair.c`；
- 气压 20 Hz → 换相对高度（差分，不依赖绝对基准）；
- **逐级结算**（2026-12-22 起）：自参考平台涨 ≥4 cm 开始一段上升，最高点回落 2.5 cm 或 180 ms 没再涨 1.5 cm 就结算一级（每级 ≈0.02 hPa ≈16.7 cm，踏高自适应）；同一段里涨了多级按 `round(Δh / 踏高)` 补数；
- 平地/电梯/静置：近 4 s 抬升不到 0.75 个踏高 → 不算；近 3 s 没有 IMU 步峰（电梯、静置）→ 不算；
- 台阶抬升之和 = 爬升；楼层 = 爬升 / 3 m；爬楼用时 = 每段第一级到最后一级之间（不含歇脚）；
- 旧版「按每一步 ±半窗判抬升」依赖 IMU 步峰，单腿佩戴只能数到一只脚（24 级只出 7–8），已弃用；
- 允许的局限：下楼不计、>10% 长坡会算成台阶、气压计差的机器偏低。

分辨率够不够：16 cm 一级台阶在海平面约 1.94 Pa 压差，BMP581 一个 LSB 是 0.0156 Pa，
单看量化就有 124 倍余量（见 `tests/host_test.c` 的交叉校验）。

## BLE 协议（改格式时 App 侧 `StairPacket.java` 必须同步）

```
广播：flags + 128 位 Service UUID；名字在 scan response（LG-STEP-xxxx）
Service 6e400010-b5a3-f393-e0a9-e50e24dcca9e
RX      6e400011-… (write)   0x02 清零 / 0x04 气压基准复位
                              0x05 <id> <lo> <hi> 设置参数（u16 小端，存 NVS，id 见下）：
                              1 台阶识别高度cm(3..40,默认10)  2 单步最大计入cm(10..60,默认35)
                              3 爬楼保持ms(1000..30000,默认6000)  4 窗口最大半宽ms(100..800,默认350)
                              5 窗口最小半宽ms(50..300,默认100)  6 计步阈值下限0.01g(20..150,默认55)
                              7 计步动态比例%(20..100,默认55)  8 最小步间隔ms(150..1500,默认300)
                              9 姿态投影计步0/1(默认1)  10 姿态校正增益0.01/s(10..500,默认100)
                              11 陀螺零偏自动标定0/1(默认1)  12 加速度量程 0=4g 1=8g 2=16g(默认1)
                              13 陀螺量程 0=250 1=500 2=1000 3=2000dps(默认1)  14 ODR 0=50 1=100 2=200Hz(默认1)
TX      6e400012-… (notify)  1 Hz，20 字节小端：
  [0..3] 总步数 u32   [4..5] 台阶 u16   [6..7] 抬升 cm u16
  [8..9] 爬楼秒 u16   [10] 级每分 u8    [11] 电量 %
  [12] 可信度 0-100   [13] flags(1 爬楼中/2 气压正常/4 充电/8 无IMU/16 无气压/32 台阶=气压逐级全量计数)
  [14] 序号           [15..16] 气压 Pa/2 u16（0=无效）  [17..18] 温度 ℃×100 i16  [19] 0xA5
  注：15..18 旧固件是预留 0，App 解码时按「气压=0 即无数据」处理，向后兼容。

### 原始 IMU 流（0x10 开、0xCE 帧，2026-12-25 加）
```
主循环 5 ms = 200 Hz；ODR 50/100/200（p14）→ 每 4/2/1 个循环算一个新样本（算法节奏不被重复样本打乱）
RX 0x10 <u16 hz LE>  0=停，>0=开始原始 IMU 流；hz 1..200，按当前新样本率抽取到请求速率
  （ODR=200 时 100 Hz → 每 2 个样本发 1 个，实发 200/100/50 Hz；>100 Hz 时若 ODR 不是 200，
    固件临时把 ODR 抬到 200，停流恢复，不动 NVS 里的 p14）
TX 0xCE 帧（小端，只在开启后发；与 1 Hz 的 0xA5 结果包并存，App 按首字节区分）：
  [0] 0xCE  [1] seq  [2] n 样本数  [3..6] t0 ms u32（第一个样本的时刻）
  [7..8] 气压 Pa/2 u16（0=无）  [9..10] 温度 ℃×100 i16（本帧发出时的最新值）
  [11] 采样间隔 ms（5/10/20…，按抽取后的）  [12] flags=0
  [13..] n × 12 字节：ax,ay,az（mg, int16）gx,gy,gz（0.1 dps, int16）
  n = (MTU-3-13)/12：MTU 256 → 20 个；攒满 5 个或最老样本 30 ms 就发（200 Hz 时 5~6 个/帧、约 29 帧/s）
  手机端必须先 requestMtu(247+)；MTU=23 时固件算不出 n 不会发流（老 App 不受影响）。
  实测（主机 bleak，MTU 256）：请求 200 Hz → 192 Hz（t0 跨度算，帧 5~6 样本，seq 无丢）；
  请求 100 Hz → 97.7 Hz；同窗口 0xA5 结果包 1 Hz 照常。
  （App 1.15.0：连上自动 requestMtu(247)，设置页「原始 IMU 流」按钮开关流并显示实测 Hz/帧/样本/坏帧）
```
```

## 编译 / 烧写

```bash
# 必须用这个 IDF：~/esp/idf-5.4.2 缺 mbedtls 子模块，编不过
unset VIRTUAL_ENV PYTHONHOME PYTHONPATH IDF_PATH IDF_PYTHON_ENV_PATH
source ~/esp/idf-5.4.2-git/export.sh
idf.py set-target esp32c3     # 首次
idf.py build
idf.py -p /dev/ttyACM0 flash  # 写完必须物理复位，见下
```

### 换算逻辑的主机单测（不需要板子）

```bash
cd tests && gcc -std=c11 -Wall -Wextra -I../main host_test.c -lm -o host_test && ./host_test
```

直接 include 固件用的 `main/sensor_conv.h`，验大端拼接、24 位符号扩展、量程换算和台阶信噪比。

### 这块板子的三个坑（血泪）

1. **打开 `/dev/ttyACM0` 就会把芯片踢进下载模式**：board 的 USB-JTAG 自动复位电路把
   "打开串口"当成下载请求，串口里会看到 `rst:0x15 (USB_UART_CHIP_RESET), boot:0x5/0x7 (DOWNLOAD)`。
   想看日志就得**先打开串口、再物理复位**；复位后端口保持打开能正常读到日志。
2. **只有物理复位（拔插 USB / 按 RST）能出下载模式**：esptool 的 `hard_reset`、openocd 的
   `reset run` 都会重新进下载态（下载标志锁在 RTC 里）。GPIO9 实测是高电平，不是启动脚被拉住。
3. **诊断靠 JTAG 不靠串口**：`openocd -f board/esp32c3-builtin.cfg -c "init; halt; reg pc"`
   读 PC——`0x4004xxxx` 是 ROM 下载循环，`0x4200xxxx` 才是 App。

## 目录

```
main/main.c        入口：任务编排（LED / 按键 / 传感器 / 上报）+ 两套传感器的开关
main/stair.c       爬楼判定（纯 C，无 ESP 依赖，方便移植和仿真）
main/icm42688.c    ICM-42688-P 加速度+陀螺
main/bmp581.c      BMP-581 气压计（片内已补偿，直接换算）
main/sensor_conv.h 原始值→物理量的纯换算，主机单测直接 include
main/mpu6050.c     旧件：加速度+陀螺
main/spl06.c       旧件：气压计（按数据手册 5.7 节补偿）
main/ble_svc.c     NimBLE GATT + 广播
main/i2c_bus.c     I2C 新驱动封装（同地址重复 open 直接复用，避免 handle 泄漏）
tests/host_test.c  换算单测，gcc 直接编
tools/probe_reset.py   扫 DTR/RTS 组合找正常启动（诊断用）
tools/read_log.py      esptool 复位后读日志
tools/watch_boot.py    拔插时自动抓日志 + 扫 BLE
tools/ble_probe.sh     从笔记本连设备列 GATT
```
