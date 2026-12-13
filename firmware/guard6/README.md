# Guard6 · 2026 年 12 月 13 日调试记录

**实机仍上锁，尚未验证稳定起飞。** [主控源码](firmware/r7i_flight_cam/r7i_flight_cam.ino) 保留刷写时的原始字节，SHA-256 与[构建记录](evidence/version.json)一致。[OTA 回执](evidence/ota-response.json) 返回 HTTP 200，随后[回读](evidence/ota-telemetry.json)显示 `guard=6`。没有从芯片读出整份镜像做逐字节比较。

## 地面实测

![本机控制台实测，前左电机没有有效转速，解锁不可用](evidence/pilot-ground.png)

下表为各采样段内有效回传计数 `tlm` 的末值减首值。时间为北京时间，各段采样时长不同。

| 采样段 | 帧数 | M1 前左 | M2 前右 | M3 后左 | M4 后右 |
| --- | ---: | ---: | ---: | ---: | ---: |
| [刷写前](evidence/ota-telemetry.json) | 9 | 218 | 218 | 217 | 217 |
| [刷写后 16:44:44–16:49:34](evidence/ground-observations.jsonl) | 534 | **0** | 36,002 | 35,959 | 35,946 |
| [再次上电 16:56:48–16:56:55](evidence/esc-history-165648.jsonl) | 40 | **0** | 842 | 839 | 839 |

两段 Guard6 记录中，`arm=0`，四路输出指令 `d` 均为零。M1 没有有效回传，`rpm[0]` 中的零无法证明停转。当前记录只有成功计数，无法区分信号缺失和解码失败，也无法确定故障是否由刷写引起。下一步需要在拆桨、保持上锁的条件下核对 M1 信号与解码记录。

第二次上电后 IMU 重试 4 次，40 帧均报告静置，控制循环 500–501 Hz。自稳模式仍需手动控制油门。偏航角速度闭环参数 `yp=0.8` 已读回，尚无该版本带载效果数据。测距与光流仅监测，未实现自动定高或定点悬停。45 秒静默待机与唤醒仅完成模拟测试，实机因 M1 回传缺失无法确认停转。四路电调永久关闭蜂鸣也未确认。

## 电脑端

[本机服务](console_g6.py) 提供[实时监看](live.html)与[操控页](plan1/pilot.html)。电脑端页面在刷写后增加了按通道判断回传有效性的功能，和固件内嵌网页存在版本差异。缺少新鲜回传时显示 `—`，禁用解锁、静默和手动重校。空格触发急停，四路转速回传未确认前仍显示等待停转。

Windows 上使用已配对设备对应的本地 `firmware/r7i_flight_cam/pilot_local.h`，通过环境变量 `R7I_WLAN_GUID` 与 `R7I_BSSID` 指定专用网卡和目标热点的 BSSID。仓库未包含密钥、网卡标识、BSSID 或固件镜像。新生成的密钥无法操作已经配对的实机。

| 本机入口 | 服务命令 |
| --- | --- |
| 监看 `http://127.0.0.1:8791/` 与操控 `http://127.0.0.1:8791/pilot` | `python console_g6.py` |
| 只读信号曲线 `http://127.0.0.1:8792/` | `python wifi_g6.py` |

<details>
<summary>查看 60 秒 Wi-Fi 曲线和采样数据</summary>

![12 月 13 日 16:52:39 的信号与往返延迟曲线](evidence/wifi-165239.jpg)

[约 60 秒采样](evidence/wifi-165239.json)共 239 次查询，均收到响应。信号中位数 −59 dBm，范围 −77 至 −25 dBm。往返时间中位数 6.0 ms，P95 为 44.4 ms，最大 117.7 ms。该时段实机上锁，数据只描述此次地面采样。[护圈外缘基线](evidence/antenna-A.json) · [曲线页面](wifi.html)

</details>

## 离线复测

在本目录使用 Python 3.10 以上版本。测试环境为 Windows、WSL 的 Ubuntu-22.04 和 g++，浏览器测试使用 Python Playwright 与 Edge。以下测试无需连接实机，输出保存在 `logs/g6-validation/`，不会覆盖 `evidence/`。

```powershell
python verify_bias.py
python verify_flight.py
python verify_console.py
```

- 零偏测试覆盖稳定输入、6 种异常和 [36 组历史角速度向量](fixtures/imu-vectors.jsonl)，检查失败时是否保留原零偏。
- [控制器离线报告](evidence/simulation.json)覆盖 20 万组混控、96 组简化模型，并生成 10,000 帧模拟黑匣子供下一项测试使用。[196 组历史样本](fixtures/yaw-samples.jsonl)来自旧版带桨测试，偏航角速度绝对值峰值为 330.5°/s，包含手持干预，不能用来判断自由飞行稳定性。
- [操控页 25 项测试](evidence/console.json)使用模拟通信，覆盖空格急停、失焦、超时、重启、单路回传缺失及恢复等场景。[桌面模拟截图](evidence/desktop-simulated.png) · [手机模拟截图](evidence/mobile-simulated.png)

## 离线编译

使用安装了 ESP32-S3 支持、VL53L1X 和 Bitcraze PMW3901 库的 Arduino CLI。可通过 `ARDUINO_CLI` 指定可执行文件。`python build_g6.py` 直接编译归档源码，缺少密钥时会生成一对新的本地密钥。输出到 `fb2-guard6/`，不执行刷写。编译产物含密钥，请勿公开。
