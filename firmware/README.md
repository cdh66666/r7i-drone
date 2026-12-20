# R7i 主控源码与调试记录

## rc12-nav6a-bench · 2026-12-20 已烧录并读回

[当前源码](r7i_flight_cam/r7i_flight_cam.ino) · [悬停算法、对照测试和地面检查](../docs/validation/rc12-nav6.md)。机上依次核对 nav5、nav6、nav6a。未解锁或试飞。修改页面后使用 `python docs/validation/pack_pilot6.py --write` 刷新压缩副本。旧飞行台须重新加载，不能将已打开的旧版页面用于操控。

超级悬停仿真见 [super-hover.md](../docs/validation/super-hover.md)。候选控制器未接入源码，避免把平均值改善误当成完整验收通过。

## rc12-nav5-bench · 2026-12-20 已被 nav6 系列替代

[失联悬停、重连和返航试验](../docs/validation/rc12-nav5.md)。取代 nav4 的 900 ms 页面自动降落和 2.5 s 机载定高失联降落策略。健康条件下等待重连至最后有效杆量后 5 秒。仅在独立仿真中试验了光流返航。

## rc12-nav4-bench · 2026-12-20 仅离线候选

[nav3 掉落复盘及验证](../docs/validation/rc12-nav4.md)。停止使用 nav3 复飞。候选版将页面释放控制、请求降落和紧急停桨分开，缩短失联后的旧杆量保留时间，并增加结束来源记录。未上机，未实飞。

## rc12-nav3 · 2026-12-20 已烧录并读回

[贴地起飞检查和离线验证](../docs/validation/rc12-nav3.md) · [随后试飞的黑匣子](../docs/validation/rc12-nav3-flight.csv)。连续近地回波可用于识别地面。从地面相对零点启动，收到与上升运动相符的连续测距后接回定高。机主报告此次试飞出现掉落。

## rc12-nav2 · 2026-12-20 已烧录并读回

[地面测距诊断](../docs/validation/rc12-nav2.md)。下视距离、时间戳、状态、序号改为整帧读取。飞行台同时显示测距与光流检查结果。电机未解锁。该版本的起飞前测距持续低于门槛。

## rc12-nav1 · 2026-12-20 已烧录并读回

[实机升级记录](../docs/validation/rc12-nav1.md) · [nav1 源码](https://github.com/cdh66666/r7i-drone/tree/efb47c9/firmware/r7i_flight_cam)。升级前读回 rc10-test3，已归档两次机载记录。新版本保留 test3 的触地和低压保护，增加起飞前测距检查。重启后未解锁，未实飞。

## rc12-nav · 2026-12-20 水平导航候选

[初版源码](https://github.com/cdh66666/r7i-drone/tree/3884473/firmware/r7i_flight_cam) · [光流和刹停状态](r7i_flight_cam/navigation12.h) · [审核报告与闭环视频](../r6/a4.md)。初版只做编译和主机回归。A4 预测内环仅供离线研究。

接口变更涉及旧调参客户端。读取时保留 altMm 高度目标，移除无效的 altP、altD、flowP。提交这四个字段中的任意一个都会在修改参数前返回 HTTP 400。网页起飞仍设为 50 cm。光流就绪和导航均要求质量至少 25，最长有效帧龄 40 ms。解锁仍有其他联锁。

## rc11-filter · 传感器预处理候选

[rc11 快照](https://github.com/cdh66666/r7i-drone/tree/5726548/firmware/r7i_flight_cam) · [控制前滤波和新增 10 列说明](../r6/review.md)。编译与主机测试通过，未刷入。闭环仿真仍有漂移。

## rc10-raw · 黑匣子采集候选

[rc10 快照](https://github.com/cdh66666/r7i-drone/tree/d287614/firmware/r7i_flight_cam) 新增校准前六轴计数、IMU 与光流微秒时间戳、采样状态。[字段、容量和测试](../docs/validation/raw10.md) · [解码器](../docs/validation/decode_raw10.py)。已编译，未刷机。保留 rc9 控制算法，[v4 融合](../r6/fusion.md)仅在离线模拟器运行。

[当前实装 R6](../r6/README.md) 已拆护架，12 月 18 日换装 EVE 50PL，含电池约 142.9 g。离线 robust 实验与下列机载候选分开维护。部分本地数据表头标为 rc9，缺少关联的刷写和版本读回证据，暂不计入实飞验收。

## 2026 年 12 月 19 日 · v12.40 离线候选（rc2→rc9），未刷机、未实飞

[rc9 历史快照](https://github.com/cdh66666/r7i-drone/tree/d7da98d/firmware/r7i_flight_cam) 未确认刷入或实飞。机上最后已知版本仍是 v12.39-r（12-18 实飞过一次，36.1 s）。

- rc2：修触地保护与控制确认；离线高度映射 35 cm → 351.6 mm；Wi-Fi 直连 600 次读，中位 12 ms、最大 63 ms。
- rc3：4,502 个松杆窗离线回放——最差位置跨度 48 mm X / 32 mm Y，平均光流质量 134.8，姿态误差 1.67° roll / 1.57° pitch；据此把水平位置环自然频率从 0.70 提到 0.85 rad/s（离线依据，不是飞行验证）。
- rc4：验收口径——自动起飞默认 50 cm，松杆 10 s 累积水平漂移 ≤50 mm（最大偏移另记）。旧 v12.39-r 记录不过关：574 mm 累积路径、121 mm 最大偏移、指令空档最长 1,542 ms。
- rc5：弱 Wi-Fi 杆量请求超时放宽到 900 ms；2.5 s 失联自动降落不变；电机与 DShot 代码未动。
- rc9：加触地保护与推力斜坡；`accept_hover.py` 拒收拼接控制空档的窗口。

详见 [v12.40 离线验证记录](../docs/validation/v12.40-rc2.md)、[accept_hover.py](../docs/validation/accept_hover.py) 和 [v12.39-r 黑匣子](../docs/validation/v12.39-r-blackbox-verified.csv)。

## 2026 年 12 月 13 日 · Guard6（已过时）

[实机源码、电脑端操控页与测试记录](guard6/README.md) 已独立归档。Guard6 已刷入并读回状态，M1 回传缺失，实机仍上锁。请用该目录的构建脚本复现此版本。

## 历史版本 · 12 月 8 日

[2026 年 12 月 8 日源码快照](r7i_flight_cam/r7i_flight_cam.ino) 按原文件归档。尚未从主控核验板上程序与此快照是否一致。此版本包含开放无线调试接口，不宜在不受信任的网络环境下使用。

快照 SHA-256 为 \`ECFEEF9F45D2869364571D0D3903E56E9939E67170A64181CF8704810B4090AC\`。

## 生成脚本与存档的区别

[生成脚本](make_r7i_cam.py) 读取[基础源码](r7i_flight/r7i_flight.ino)。仓库副本已移除开发机绝对路径，生成结果写入独立的 \`generated/\` 目录，避免覆盖快照。

脚本使用 Python 3.10 以上版本和 [Bluejay v0.21.0](https://github.com/bird-sanctuary/bluejay/releases/tag/v0.21.0) 的 \`A_H_25_48_v0.21.0.hex\`、\`A_H_25_96_v0.21.0.hex\`。两份外部输入由环境变量 \`BLUEJAY_DIR\` 指定，默认位于本目录的 \`bluejay/\` 下。设定 \`GENERATE_ONLY=1\` 可仅生成源码。编译时通过 \`ARDUINO_CLI\` 指定可执行文件，默认从 PATH 查找。

12 月 8 日的生成脚本修改时间晚于快照。离线重新生成后，差异集中在电调配置页的强制恢复逻辑，生成结果比快照多 229 字节。两者应分别追溯。本次只验证生成与差异，未编译、刷写或试飞。

## 实机记录

- 12 月 5 日，主控有姿态、光流、气压及测距数据。记录中提到姿态跳变和 USB 接触不稳，当晚上传修订后未完成复核。
- [12 月 12 日原始记录和参数快照](logs/2026-12-12) 共 271 个遥测样本，时间为 UTC+8。文件名前缀 \`static-\` 的 151 条含人工移动，不能用整段估算静止漂移。前缀 \`rest-\` 的 120 条为三轮静置复测。
- 所有样本均未解锁，四路指令和报告转速均为零。四路回传计数增加，无法据此判断实际旋向、负载电流或温升。静置合加速度约 1.13 g，需复核标定。未验证历史抖动和高电流问题是否已排除。
