# 星猫无人机 R7i · R6 无护架实装版

**2026-12-30 · 悬停 V2 候选版**　[飞行台与验证记录](docs/HOVER_V2.md) · [原始悬停数据对照](docs/validation/hover_baseline.md)

本分支从交接提交 `a72012b` 继续开发。新版可在隔离模拟台体验。机载固件已通过编译，尚未在这台飞机上验证。以下为旧版本的历史记录。

**2026-12-20 当时实机 · `rc12-nav6a-bench`**　已烧录并读回，含定高失联等待、水平位移和悬停控制更新、紧凑遥测与压缩首页。新版飞行台已验证，外接供电锁生效，未解锁试飞。摔后检查与拆桨台架验证仍待完成。[飞控与通信实测](docs/validation/rc12-nav6.md) · [单轴悬停仿真](docs/validation/hover6-comparison.png)

**2026-12-20 超级仿真验收**　已建立 500 Hz、142.9 g、光流延迟/偏置/掉帧、IMU 偏差、电机延迟和扰动注入环境。超级候选降低了平均偏移，却降低了联合验收通过数量，未刷入实机。[问题地图和逐场结果](docs/validation/super-hover.md) · [可视化](docs/validation/super-hover-dashboard.png)

**2026-12-20 失联处理更新**　机主确认掉落前没有额外操作，操控与图传均卡顿。`rc12-nav5-bench` 已在后续更新中烧录并被 nav6 系列替代。定高飞行中断联先刹停，等待重连，未获得可靠起点时超时缓降。返航仅做了仿真实验。[失联和重连验证](docs/validation/rc12-nav5.md) · [对照图](docs/validation/nav5-comparison.png)

**2026-12-20 试飞后暂停复飞**　试飞版本为 `rc12-nav3`。机主报告持续漂移后掉落。已取回全部 9,550 帧，末帧仍有高度及动力，停桨来源未记录。旧控制台在多种非急停操作下可能发送停桨请求。`rc12-nav4-bench` 为离线候选，未上机。[事故复盘与修复验证](docs/validation/rc12-nav4.md) · [实机记录图](docs/validation/nav3-review.png)

**2026-12-20 试飞前贴地检查**　实机已升级并读回 `r7i-v12.40-rc12-nav3`。静置时原始测距 9–12 mm，36 次近地判断全部通过，27 次整机自检通过，另 9 次光流未就绪。[地面记录、仿真和限制](docs/validation/rc12-nav3.md)

**2026-12-20 早前检查**　`r7i-v12.40-rc12-nav2` 静置测距连续 36 次为 11–14 mm，低于应用层的 15 mm 下限。保持上锁，未起飞。[测距诊断和现场记录](docs/validation/rc12-nav2.md)

**2026-12-20 实机更新**　已无线烧录并读回 `r7i-v12.40-rc12-nav1`，未解锁或试飞。重启后测距未通过起飞检查。升级前从 `rc10-test3` 取回两段机载记录共 17,456 帧。[版本核对、实飞记录及 5.72 Hz 摇摆分析](docs/validation/rc12-nav1.md)

**2026-12-20 审核**　[新旧固件水平闭环对照视频](r6/logs/rc12.mp4) · [摇摆排查、松杆测试和局限](r6/a4.md) · [黑匣子字段](r6/review.md)。rc12-nav 已编译，未刷入。松杆回摆减小，刹车角速度增大。带扰动双轴仿真仍未通过悬停验收。

**2026-12-19 更新**　含电池整机约 **142.9 g**（机主估计）。12 月 18 日换装 1S 亿纬 EVE INR21700/50PL。实机已拆护架和护架螺钉，无独立三相线夹，保留四台 1104 电机、四副三叶桨和三相线。

[![12 月 18 日 R6 实装照片，绿色电池、白色绑带和浅绿机架](r6/airframe.jpg)](r6/airframe.jpg)

**[R6 彩色 Blender 模型](r6/R6-50PL.blend) · [15 秒对照视频](r6/logs/fusion.mp4) · [参数、轨迹和复现方法](r6/fusion.md) · [电路板调试包](hardware/R7i_debug_20261213.zip) · [固件与遥测](firmware/README.md)**

**定点悬停尚未通过验收。** 目标为 50 cm 高度松杆连续 10 秒水平累计路程 ≤ 50 mm，最大偏移 < 5 mm，同时降低高频抖动。[v4 离线融合](r6/fusion.md)沿用 142.9 g 四电机模型，加入模拟水平 IMU 和扰动观测。日志拟合模型的 1,728 次运行中，累计路程中位数从 233.7 降到 156.3 mm，最大偏移中位数从 60.4 降到 40.6 mm。实机效果未验证。

[![R6 同扰动对照，绿色为 v4，橙色为 v3](r6/logs/fusion.png)](r6/logs/fusion.mp4)

## 2026-12-19 · rc10-raw 黑匣子候选

[原始六轴数据、时间戳和解码方法](docs/validation/raw10.md) · [rc10 快照](https://github.com/cdh66666/r7i-drone/tree/d287614/firmware/r7i_flight_cam)。已编译和主机测试，未刷机。控制律保持 rc9，v4 融合仍仅供仿真。

## 2026-12-19 · v12.40 离线候选（rc9），未刷机、未实飞

**机上最后已知版本是 v12.39-r**（2026-12-18 实飞过一次，36.1 s）。v12.40 rc2→rc9 目前只有离线回放和台架依据，没有上机记录。

- **v12.40 改了什么**：rc2 修触地保护与控制确认；rc3 用 4,502 个松杆窗离线回放把水平位置环自然频率从 0.70 提到 0.85 rad/s（最差位置跨度 48 mm X / 32 mm Y，姿态误差 1.7°/1.6°）；rc4 定验收口径——自动起飞默认 50 cm、松杆 10 s 累积水平漂移 ≤50 mm，旧 v12.39-r 实飞记录不过关（574 mm 累积路径、121 mm 最大偏移、最长 1.5 s 指令空档）；rc5 弱 Wi-Fi 杆量超时放宽到 900 ms（2.5 s 失联自动降落不变）；rc9 加触地保护和推力斜坡，hover 验收拒收拼接控制空档。
- [rc9 历史源码](https://github.com/cdh66666/r7i-drone/tree/d7da98d/firmware/r7i_flight_cam) · [v12.40 离线验证记录](docs/validation/v12.40-rc2.md) · [固件与遥测](firmware/README.md)。

## 2026-12-13 · Guard6 已刷入，实机仍上锁（已过时）

> 已过时：12-18 起机上为 v12.39-r 并已实飞，见上方 12-19 进度。以下保留 12-13 当时的记录。

**M1 前左电机转速未知。** 刷写前四路回传均有增长。刷写后两次上电共采集 574 帧，M1 有效回传计数始终为 0，另外三路持续增长。故障原因待查。操控页用 `—` 标记缺失值，保持解锁禁用。

[Guard6 源码与复测说明](firmware/guard6/README.md) · [刷写前后对照](firmware/guard6/evidence/ota-telemetry.json) · [操控页](firmware/guard6/plan1/pilot.html) · [Wi-Fi 实测曲线](firmware/guard6/evidence/wifi-165239.jpg)

![实机上锁时的操控页，M1 回传缺失，另外三路报告零转速](firmware/guard6/evidence/pilot-ground.png)

实机地面记录显示控制循环为 500–501 Hz，第二次上电后 IMU 自动重试 4 次并通过。当前是自稳、手动油门模式。偏航角速度闭环已启用，带载效果和稳定起飞尚未验证。自动定高、定点悬停尚未实现。

## 历史机型 · 12 月 12 日 R4P 带护圈版

[历史彩色 STEP](cad/R7i_R4P_20261212.zip) · [历史整机图](docs/img/r4p-hero.jpg)。下列尺寸仅适用于 R4P。

![R4P 俯视、仰视和正视图](docs/img/r4p-views.jpg)

历史整机图和三视图由 `R7i_R4P_Color.step` 直接渲染，配色用于区分零件。[查看随包原图](docs/img/r4p-original.png)

| 在装配树中查找 | 对应部件 |
| --- | --- |
| `F01_Frame` · `F02_Guard` | 机架、护圈 |
| `A01_Cell` · `A02_Camera` | 电池、摄像头 |
| `M01_1104` 至 `M04_1104` · `P01_3016` 至 `P04_3016` | 四台电机、四片桨 |
| `B01_Main_KiCad` · `B02_ESC_KiCad` | 主控板、四合一电调板 |

用 OpenCascade 重新导入后，整机外廓为 **180.60 × 180.60 × 41.75 mm**。742 个实体均通过单体几何有效性检查，计数包含板上元件。尚未验证装配干涉、结构强度或打印适配性。

> **电调板尺寸待实测**　R4P 模型中的板边为 34 × 34 mm，1127c 订单资料为 36 × 36 mm。核对安装空间时请以实板为准。

## 电路板速查

[接口与故障速查](hardware/debug-20261213/guide.txt) · [全板引脚与器件 CSV](hardware/debug-20261213/pins.csv) · [v26b KiCad 源工程](hardware/R7i_v26b.zip)

点击图片可查看正反面大图。定位图来自 1127c 装配预览，原理图采用 11 月 25 日整板版。主控表中另有生产飞针网络，电调和舵机扩展板缺少同批飞针表。

| 主控 | 四合一电调 | 舵机扩展 |
| :---: | :---: | :---: |
| [![主控正反面](hardware/debug-20261213/main.jpg)](hardware/debug-20261213/main.jpg) | [![电调正反面](hardware/debug-20261213/esc.jpg)](hardware/debug-20261213/esc.jpg) | [![舵机扩展正反面](hardware/debug-20261213/servo.jpg)](hardware/debug-20261213/servo.jpg) |
| [主控原理图 PDF](hardware/debug-20261213/main.pdf) | [电调原理图 PDF](hardware/debug-20261213/esc.pdf) | [舵机扩展原理图 PDF](hardware/debug-20261213/servo.pdf) |

| 主控位号 | 器件 | 采集内容 |
| --- | --- | --- |
| U4 | QMI8658A | 三轴角速度、加速度 |
| U5 | SPA06-003 | 气压 |
| U6 | VL53L1X | 下视距离 |
| U8 | PMW3901MB-TXQT | 光流 |

这里列出硬件配置。气压、下视距离和光流的连续有效读数仍待核验。

<details>
<summary>展开查看 v26b 三块板的外层走线</summary>

![从左到右依次为主控、电调和选装舵机板的外层走线](docs/img/boards.png)

从左至右为主控、电调和选装舵机板。橙色为顶层走线，蓝色为底层走线，浅色圆点为过孔。各板独立缩放，省略内层、焊盘和铺铜。

</details>

<details>
<summary>历史设计 · A3 1127c V2 机架、回充座与概念动画</summary>

以下参数只对应 A3 历史方案。[下载机架与底座](cad/R7i_A3_1127c_V2.zip) · [观看 12 秒概念动画](docs/R7i_A3_intro_12s.mp4)

[![A3 概念动画封面](docs/img/intro.jpg)](docs/R7i_A3_intro_12s.mp4)

| 项目 | 参数 |
| --- | --- |
| 轴距 | 102 × 102 mm |
| 涵道 | 内径 Ø81.30 mm，吊耳到桨盘最小净空 1.57 mm |
| 电池 | 亿纬 21700 50E，1S 5000mAh，机顶纵置 |
| 动力 | 1104 8600KV + Gemfan 3016 三叶桨 |
| 视觉 | PMW3901 光流 + OV2640 摄像头 |
| 重量 | 机上打印件约 45 g，整机预估约 169 g |
| 电路 | 主控 + 电调 + 选装舵机，三块板，发版 v26b |

## 机架与停靠座

<table>
<tr>
<td width="50%"><img src="docs/img/cover.png" alt="整机停靠"><br>全包涵道与机顶电池</td>
<td><img src="docs/img/dock.png" alt="充电座"><br>自动回充底座</td>
</tr>
</table>

![侧视图展示机顶电池、机身和底座的相对高度](docs/img/side.png)

![机架六视图](docs/img/views.png)

</details>

## 历史机载调试网页 · 12 月 8 日版

| 姿态与 IMU | 四路电机 | 控制参数 |
| --- | --- | --- |
| ![姿态页](docs/img/att.png) | ![电机页](docs/img/mot.png) | ![参数页](docs/img/par.png) |

以上是 12 月 8 日源码在浏览器中离线回放的界面，数据来自 [12 月 12 日静置记录](firmware/logs/2026-12-12)。原版电机页高亮 20%，实际初始指令为 15%，请勿依赖高亮判断输出。

## 实机姿态复测

![手动抬机头、抬右侧和顺时针转动时的三轴变化](docs/img/attitude-retest.png)

手动抬机头时俯仰增加约 32°，抬右侧时横滚降至约 −41°，顺时针旋转时航向增加约 99°。这次复测使用临时姿态参数，断电后需重新核对。曲线记录的是人工移动，未验证空中稳定性。

[固件目录](firmware/README.md) 同时保留 12 月 8 日源码、12 月 12 日未解锁遥测和 12 月 13 日 Guard6 刷写与地面复测记录。
