# R7i 无人机第二阶段悬停调优 — 工程交接文档（2026-12-29）

> 适用分支：`feat/hover-yaw-height-fix`（HEAD：`05b7600` + 本文档提交）  
> 当前机载已刷固件：`05b7600`（已通过 OTA 验证上线）  
> 本地 Pro GCS 控制台：`python D:\cc_work\r7i-drone\gcs_server.py`（`http://127.0.0.1:8090/`）

---

## 1. 当前实测状态（一句话总结）

- **已解决**：姿态发散与离地猛冲翻机已彻底治好。`05b7600` 实飞 2.3s（离地爬到 `155mm`）全程姿态非常平：**`pitch +0.2° ~ +0.8°`、`roll -1.9° ~ +0.4°`、`yaw` 漂移仅 `0.6°`**，无发散、无翻机、无掉压重启。
- **当前唯一未闭合项**：离地慢飘（黑匣子中整趟 **`px = 0.0 / py = 0.0`**，说明下视 PMW3901 光流反馈尚未在离地后拉动位置/速度估计）。

---

## 2. 最新 6 笔核心修复提交（均已验证编译与 OTA）

1. **`154c85c`** `fix(r7i): add mandatory PixArt PMW3901 initRegisters sequence so optical flow outputs live motion`
   - 补齐 PMW3901 上电复位 + PixArt 官方 73 条性能寄存器初始化序列（缺失时 `dx/dy` 恒为 0）。
2. **`a071d0b`** `fix(r7i): align PMW3901 axes (dy,-dx) with navigation12.h, add live gyro derotation and UDP ARM/REBOOT`
   - 加入陀螺仪实时去旋转，并给 UDP `14551` 增加 `ARM` / `REBOOT` 远程自愈指令（80 端口卡死时无需人工拔电）。
3. **`3de85a9`** `fix(r7i): align EKF pitch/roll acceleration & velocity-loop signs with physical R7i frame`
   - 对齐 `cf_ekf.h` 物理加速度与速度环方向：`pitch+` = 抬头（向 `-x` 加速），`roll+` = 右滚（向 `+y` 加速）。
4. **`05cc97e`** `fix(r7i): negate both PMW3901 flow axes (-dy, -dx) verified from blackbox flight log`
   - 修正光流两轴方向与机体坐标系的符号匹配。
5. **`9832812`** `fix(r7i): overdamped hover gains (+/-9.2 deg clamp), remove front-cam VIO conflict on px/py, continuous liftoff pos weight`
   - 外环改为过阻尼 + 安全倾角限幅（`kp_pos=0.9`, `kp_vel=16°/(m/s)`, `ki_vel=2.5°/(m·s)`, `±9.2°`）；
   - 移除前视相机 VIO 对下视光流 `px/py` 的冲突拉扯；
   - 遵循「无硬开关」原则，离地位置环权重改为随高度连续平滑过渡。
6. **`05b7600`** `fix(r7i): replace broken 0x16 burst with Bitcraze 50us PMW3901 register read, add soft squal=0 gate, fix gyro derotation signs, expose fdx/fdy/fq`
   - 将缺少 `t_SRAD` 延时的 `0x16` 单次 13 字节 Motion_Burst 替换为 `Bitcraze_PMW3901` 标准的 `0x02..0x07` 逐寄存器读取（`50µs` 间隔）；
   - `updateFlow()` 增加连续 `squal` 软权重（`q_soft = q^2 / (q^2 + 0.04)`，`fq=0` 时权重为 0，杜绝近地盲区零光流减陀螺仪引发的正反馈发散）；
   - 修正陀螺仪去旋转符号：`pred_nx = scale * ((vx*r33)/z + OMEGA_FACTOR * gy)`，`pred_ny = scale * ((vy*r33)/z - OMEGA_FACTOR * gx)`；
   - 在 `/api/state` 遥测中直接暴露原始 **`fdx / fdy / fq`**，支持不解锁（`arm=0`）手举实测光流。

---

## 3. 接手后的第一步（最直接、最高效）

在**不解锁、不转桨（`arm=0`）**状态下，请星猫把无人机举到离地约 **30cm** 高处并前后左右缓慢晃动，连续轮询 `http://192.168.4.1/api/state`（绕过代理）检查实时 **`fdx / fdy / fq`**：

- **情况 A：`fq == 0` 且 `fdx == 0, fdy == 0` 纹丝不动**
  - 说明 PMW3901 SPI 读取仍未拿到真实运动帧。优先排查 `firmware/r7i_espidf/main/sensors_hw.h` 中 SPI3 CS 时序 / `Product_ID (0x00 == 0x49)` 读回校验 / `0x02` Motion 位 bit7（`0x80`）检查 / `PMW3901` 供电与镜头焦距（注意离地 `<80mm` 为光学盲区，必须在 `250–500mm` 处测）。
- **情况 B：`fq > 30` 且手推时 `fdx / fdy` 灵敏跳变**
  - 先用手推方向 100% 复核：往前推（`+x`）看 `fdx/fdy` 哪一轴为正、往右推（`+y`）看哪一轴为正，并与 `cf_ekf.h` 的 `updateFlow()` 及去旋转方向逐项核对；
  - 确认刚才 2.3s 试飞中 `px/py == 0` 是因为离地仅 `155mm` 且时间短、还是 `updateFlow()` 高度/软权重门控过保守导致 `px/py` 未更新；
  - 对照仓库内此前稳定悬停 28 秒的历史参考代码（`r7i_flight_cam.ino` / `navigation12.h`）核对光流比例系数与高度耦合项，先过离线闭环仿真再 OTA 试飞。

---

## 4. 必须遵守的现场工程与协作规范

1. **安全与授权**：
   - OTA 刷固件已获星猫明确授权（无需逐次请示），**但绝不自主解锁或转桨**；每次需要星猫上手试飞时，用**大字明确提醒**。
   - 1S 电池可用范围 `2.7V–4.2V`，`3.5–3.65V` 实测悬停压降仅 `~60mV`，不要把 `3.53V` 当作欠压阻塞。
2. **网络与 OTA 铁律**：
   - 本机（星猫台式）用 **USB 无线网卡 `WLAN 2`** 连 `R7i-Drone`，**绝不动主网络（`WLAN` / `SCF-Corp`）或 Clash Verge 代理**。
   - OTA 刷机前暂停 `gcs_server.py`（避免 socket 竞争），使用：
     ```powershell
     curl.exe --noproxy "*" --limit-rate 120K -F "file=@firmware/r7i_espidf/build/r7i_espidf.bin" http://192.168.4.1/api/ota
     ```
     限速 `120K` 防止 ESP32-S3 LWIP TCP 接收缓冲溢出；刷完后立刻重启 `gcs_server.py`。
   - 每次喊星猫测试前，必须实测 `http://127.0.0.1:8090/` 返回 `HTTP 200` 且 `/api/state` 为 `online=true`；不要在桌面重复打开多个浏览器窗口。
3. **代码原则**：
   - 除安全联锁（解锁、故障/失联断桨、急停）外，**不写硬阈值开关**，优先连续权重、状态估计、在线自适应与扰动观测。
   - 不直接改 `main` 分支；密钥和令牌不进仓库、不进聊天。
