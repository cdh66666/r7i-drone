# R7i 光流悬停对照

[ESP-Drone 硬件](https://github.com/espressif/esp-drone/blob/master/docs/en/rst/hardware.rst)与 R7i 使用相同的 PMW3901、VL53L1X 组合。参考 [Crazyflie 光流采集](https://github.com/bitcraze/crazyflie-firmware/blob/master/src/deck/drivers/src/flowdeck_v1v2.c)与[观测方程](https://github.com/bitcraze/crazyflie-firmware/blob/master/src/modules/src/kalman_core/mm_flow.c)，重点检查每帧积分时长、坐标轴、离群样本以及角速度和安装位置引起的运动。[ArduPilot 标定](https://ardupilot.org/copter/docs/common-optical-flow-sensor-setup.html)独立比对旋转和光流。不能直接移植异机标定值。

[INAV 室内演示](https://www.bilibili.com/video/BV16g411T7Zb/) · [Crazyflie 官方演示](https://www.youtube.com/watch?v=90Eho7ocZfg) · [地面材质和光照的影响](https://www.bitcraze.io/2023/11/go-with-the-flow-relative-positioning-with-the-flow-deck/) · [HereFlow 无 GPS 飞行](https://www.youtube.com/watch?v=MKJB_7cA_0s)。仅核对视频说明与配套资料，无逐帧位置测量。

## 旧实飞记录

在 r6 运行 python rotation_audit.py。取 v12.39-r 的 241422–275074 ms 段，1671 个新帧。用序号变化的首行估计帧时刻，陀螺按帧间隔插值平均。比较换算为 20 ms 的补偿后光流计数一阶差分 RMS。仅用 263296 ms 之前拟合，之后验证。

| 方法 | X | Y |
|---|---:|---:|
| 按候选固件旋转系数近似 | 2.170 | 2.600 |
| 按帧长缩放旋转项 | 2.172 | 2.514 |
| 训练段逐轴拟合增益和时移 | 2.101 | 2.563 |

训练选择 X 0.807、Y 0.797，均为零附加延迟。含机体平移和偏航，时间戳只是近似。差分对恒偏不敏感，不能说明累计漂移变好，未写入飞控。前一份理论报告中的协方差由历史残差构造，不能视为器件精度上限。

## 机载前摄

当前源码 JPEG 图传与抓拍可输出 320×240，缺 PSRAM 时 160×120。参考 [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono) 的时间对齐、外参和失效检测。若使用自然场景，应先离线检验同一悬停关键帧的跟踪、相机与 IMU 时间戳、视差和尺度可观测性。没有可靠深度时只报告像素残差，不能以单目像素漂移充当毫米位移。未接入控制。
