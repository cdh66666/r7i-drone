# rc10-raw · 六轴原始黑匣子

**编译和主机测试通过，未刷入，未试飞。** 以公开 rc9 为基础，仅变更记录、导出及版本标识，补齐公开快照缺失的编译头文件。v4 融合仅在电脑仿真中运行。没有提交本地 pilot_local.h、密码或固件二进制。

## 记录约定

CSV 原有 55 列顺序保留，末尾新增 9 列。按字段名读取。硬编码 55 列的旧读者需要升级。

| 字段 | 定义 |
|---|---|
| imuUs | QMI 0x35 起 12 字节读取成功且通过全零、全 FF 检查后的本机微秒时刻。属于读取时间，不是硬件曝光时刻。 |
| flowUs | PMW 运动计数读完的本机微秒时间。和 dx、dy、fq、flowSeq 同一份快照。 |
| rawAx / rawAy / rawAz | 传感器寄存器有符号 16 位，4096 count/g。 |
| rawGx / rawGy / rawGz | 传感器寄存器有符号 16 位，64 count/(°/s)。 |
| rawStatus | 位 0 表示 IMU 读成功，位 1 表示启用六面校准，位 2 表示光流已有采样。光流是否为新帧要检查 flowSeq，位 2 不能保证质量。 |

加速度和角速度原始值保留安装轴符号调整、校准、滤波和零偏扣除之前的计数。单次 I²C 读出同时服务控制器和记录。IMU 失败仍按原保护路径提前返回，不产生伪造样本。检查 imuUs 间隔、logTick、lost、evicted，不能单靠连续 logTick 判定没有漏采。两个 us 字段为 32 位，约 71.6 分钟回绕。光流快照可能在 IMU 之后更新，负的 flowAgeUs 不应当前一帧使用。

```sh
python3 docs/validation/decode_raw10.py capture.csv > decoded.csv
python3 -B docs/validation/raw10_test.py
```

解码输出按安装符号和六面校准换算，陀螺仍含零偏，未旋转到世界坐标。缺字段的历史文件明确拒绝。首行、换趟、时间非递增、间隔超过 4 ms 或 logTick 不连续时 gap=1。

## 容量与验证

记录为 140 字节，差分位图从 8 扩为 9 字节，保留最高位标记整行。每页 2040 字节有效载荷，最坏每行 149 字节，每满页至少 13 行。若仍可分配 3621 页，按 500 Hz 估算最坏约 94 秒，实际容量取决于启动时可用 PSRAM、数据压缩率和队列丢帧。主机测试用真实记录结构、编码器与 CSV 格式，4 万条合成记录覆盖跨页、覆盖、截断、极值及回绕，启用未定义行为检查。实机队列、控制周期和无线导出尚未验证。

```sh
arduino-cli compile --jobs 4 --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=16M,PSRAM=opi,PartitionScheme=min_spiffs,USBMode=hwcdc firmware/r7i_flight_cam
```

ESP32 Arduino 3.3.2-cn 公开配置编译占程序空间 1,265,675 B，静态 RAM 64,552 B。编译结果仅用于验证。
