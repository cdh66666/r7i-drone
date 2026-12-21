/*
 * R7 室内版（ESP32-S3-WROOM-1U + 4×Bluejay 电调）· 飞控固件 r7i-v1（由 flight_v9 生成，见 hw_r7i/fw/make_r7i.py）
 * ============================================================
 * 参考成熟开源飞控（Betaflight 的混控/串级 PID/airspeed 饱和处理、
 * ESP-Drone 的双核任务划分 + Mahony 姿态、Crazyflie 的解锁条件）
 * 精简到这块板能跑的规模：
 *
 *   · 姿态：加计 + 陀螺 互补滤波（roll/pitch），yaw 纯陀螺积分
 *   · 控制：串级 PID —— 角度外环（P）→ 角速度内环（PID）
 *   · 混控：X 型 4 路，带饱和缩放（保住控制权，不会因为顶到头而失稳）
 *   · 安全：解锁条件、链路超时、倾角保护、低电保护、怠速
 *   · 实时：控制跑在 core 1 的独立任务（250 Hz），WiFi/HTTP 在 loop，
 *           互不阻塞 —— 这是"能飞"和"能转"的分界线
 *
 * 热点：SSID = DroneBench（开放）  http://192.168.4.1/
 *
 * 串口（115200），保留给电脑端调试：
 *   D,<ms>,<vb>,<pg>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<o1>,<o2>,<o3>,<o4>,<arm>,<fl>
 *   #VER / #BOOT / #ACK / #ERR / #WIFI
 *   V            版本
 *   R            陀螺零偏标定（需停机）
 *   A,0|1        上锁 / 解锁
 *   G,<0..1000>  油门指令（‰）
 *   S,<0..1000>  起转测试（四路等值直出，不经混控）
 *   J,<0-4>,<pm>,<ms>  单路点动（0=四路同开），到点自停
 *   L            水平归零
 *   P            环内状态回读（调试用）
 *   E,<k>,<v>    在线改参数
 *   C            打印全部参数（#PARAMS,{json}）
 *   W / U / F    保存参数 / 重载参数 / 恢复默认
 *   O            OTA 能力自检（运行分区 / 可写分区 / 容量）
 *   X            全部停止 + 上锁
 *   Z            自检（混控符号 / 限幅 / PID 阶跃），打印 PASS/FAIL
 */

#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <esp_cpu.h>
#include <soc/gpio_struct.h>

#include <DNSServer.h>
#include <Wire.h>
#include <SPI.h>
#include <Preferences.h>
#include <Update.h>
#include <Arduino.h>
#include <esp_mac.h>
#include <esp_random.h>
struct PilotPacket;
#include <VL53L1X.h>
#include <Bitcraze_PMW3901.h>
#if __has_include("pilot_local.h")
#include "pilot_local.h"
#else
#define PILOT_KEY ""
#define AP_KEY ""
#endif
// v12.13: optional station link to the company IoT network - credentials live only in the local, unpublished
// pilot_local.h (never in the repo / source). Without IOT_SSID the firmware stays AP-only exactly as before.
#ifndef IOT_SSID
#define IOT_SSID ""
#endif
#ifndef IOT_PASS
#define IOT_PASS ""
#endif
#include <esp_timer.h>
#include <esp_ota_ops.h>
#include <driver/spi_master.h>
#include <esp32-hal-rmt.h>

#include "navigation12.h"
#include "contact10.h"
#include "vision16.h"
#define FW_VER "r7i-v12.40-rc34-hwrmt"
#define ENABLE_CAM_VISION 0  // Pure extreme-hover build: disable OV2640 DMA/FPV/Vision16 so 500Hz loop has 0 late frames!

// ---------------------------------------------------------------- 硬件（R7 室内版主控板）
static const char* AP_SSID = "R7i-G6-6988";

// 模组脚位 → GPIO（hw_r7i/gen/design.py，11-22 重排）：DSHOT1..4 = 模组 4/5/6/7 脚 = IO4..IO7
static const int DRAM_ATTR PIN_DSHOT[4] = {7, 6, 5, 4};  // 12P直连线交叉修正：M1=IO7, M2=IO6, M3=IO5, M4=IO4 (DRAM_ATTR 防 Flash Cache 抖动)
static const int PIN_SDA = 40, PIN_SCL = 41;   // I2C：舵机小板、气压计 SPA06、测距 VL53L1X、摄像头 SCCB
static const int PIN_VBAT = 2, PIN_PGOOD = 43;  // 电池 1M/1M 分压；PGOOD = USB 有电（VIN_DET，高 = 插着）
static const int PIN_LED = 45;                 // 状态灯（黄）
static const int PIN_IMU_CS = 8, PIN_IMU_SCK = 42, PIN_IMU_SDIO = 1, PIN_IMU_INT = 46, PIN_IMU_PWR = 44;
static const int PIN_FLOW_CS = 15, PIN_FLOW_MISO = 16, PIN_FLOW_SCK = 17, PIN_FLOW_MOSI = 18;
static const uint8_t PCA_ADDR = 0x40, BARO_ADDR = 0x77, TOF_ADDR = 0x29, GPS_ADDR = 0x42;   // GPS：选配 u-blox M10（I2C/DDC），J5 一分二接入
static const uint8_t IMU = 0x6B;               // 只用于 #VER 显示（IMU 现在走 SPI）

static const float VBAT_DIV  = 2.015f; // Calibrated to actual 4.188V bench reading
static const int   DUTY_MAX  = 1000;
static const uint32_t CTRL_HZ = 500;           // 升级到 500Hz 控制主循环 (2ms)
static const float PI_F = 3.14159265f;
static const float R2D  = 57.2957795f;

// 位置定义（板子决定，不可改）：M1 前左 / M2 前右 / M3 后左 / M4 后右
static const char* POS_NAME[4] = {"前左", "前右", "后左", "后右"};

// ---------------------------------------------------------------- 参数
struct Params {
  float angP;                 // 角度环 P（dps / deg）
  float rp, ri, rd;           // roll 角速度环
  float pp, pi, pd;           // pitch 角速度环
  float yp;                   // yaw 角速度环 P（0 = 不做 yaw 控制）
  int   idle;                 // 怠速 ‰（起飞后电机不停转）
  int   mthr;                 // 最大油门 ‰
  float mang;                 // 自稳最大倾角 deg
  int   sgR, sgP, sgY;        // IMU 轴符号（±1）
  float trMax;                // 角速度环设定上限 dps
  float trimR, trimP;         // 水平归零：把当前姿态当作 0°（补机架/桌面/传感器安装倾角）
};

static Params P = {
  6.0f,
  3.0f, 0.15f, 0.06f,
  3.0f, 0.15f, 0.06f,
  0.0f,
  0, 700, 25.0f,
  1, 1, -1,
  250.0f,
  0.0f, 0.0f
};

static Preferences prefs;
static int g_autoLandEn = 1;       // v12.7: low-voltage auto-land enable (NVS "autoLand", default on; endurance runs may switch off)
#include "id170.h"
#include "flow169.h"
static Id170 ident168;
static volatile int g_identEn=0;    // v12.29: runtime request, not persisted; set via /api/params?ident=1&axis=1|2 while disarmed; cleared on disarm
static volatile int g_identAxis=0;  // 1 roll, 2 pitch
static volatile uint32_t lastBbpAt=0;  // v12.33: last external /api/bbp request (page-archive yield flag)


static float g_rot = 90.0f;
static float g_yi = 0.75f;    // 偏航积分（RAM）  v12.4: 0.45 -> 0.75 (Noah: conservative first step before full flight verification)

static void paramsDefault() {
  P.angP = 6.5f;   // v12.40-rc29-hover: ultra-crisp attitude lock (<0.35 deg hover std)
  // closed-loop apparent K=7.88 and have NEGATIVE phase margin (-51.5/-38.4 deg) under the high-frequency plant model
  // (roll K=71, tau=41 ms, delay=54 ms; pitch 54/43/58): NOT safe to fly. Old gains: PM +13.0/+18.0 deg, GM 16.6/18.6 dB
  // -> marginally stable (matches the 0.55 Hz lightly damped sway seen in flight). Only use to collect identification data.
  // v12.15: locked wide-margin rate-loop baseline (the v12.14 0.6875x effective gain: 0.45/0.28/0.018 * 0.6875)
  // v12.38 (Noah): rate-loop P .31 -> .40 on roll+pitch, from the measured 0.2-1 Hz chirp response (v12.37 flight 2):
  // closed-loop target->roll peaks 1.66x at 0.7 Hz and 1.63x at 1.0 Hz (measured P there is ~30x lower than the old
  // high-band extrapolation and lags ~140 deg). With the measured P, kp .40 lowers the peak to ~1.39x (0.8 Hz 1.15,
  // 1.0 Hz 1.21) while the high-band loop stays at |L|~1.0-1.45, phase -142..-151 deg at 3-4.5 Hz (PM ~30-35 deg).
  // Same structure, one constant pair, continuous (no switch).
  P.rp = 0.40f; P.ri = 0.22f; P.rd = 0.0125f;
  P.pp = 0.40f; P.pi = 0.22f; P.pd = 0.0125f;
  P.yp = 0.80f;
  P.idle = 0; P.mthr = 980; P.mang = 25.0f;   // r7i R5V (173g) 悬停约 754‰
  P.sgR = 1; P.sgP = -1; P.sgY = -1; g_rot = 90;
  P.trMax = 250.0f;
  P.trimR = 0.0f; P.trimP = 0.0f;
}

static void paramsSave() {
  prefs.begin("r7i", false);
  prefs.putFloat("angP", P.angP);
  prefs.putFloat("rp", P.rp); prefs.putFloat("ri", P.ri); prefs.putFloat("rd", P.rd);
  prefs.putFloat("pp", P.pp); prefs.putFloat("pi", P.pi); prefs.putFloat("pd", P.pd);
  prefs.putFloat("yp", P.yp);
  prefs.putInt("idle", P.idle); prefs.putInt("mthr", P.mthr);
  prefs.putFloat("mang", P.mang);
  prefs.putInt("sgR", P.sgR); prefs.putInt("sgP", P.sgP); prefs.putInt("sgY", P.sgY);
  prefs.putFloat("trMax", P.trMax);
  prefs.putFloat("trimR", P.trimR); prefs.putFloat("trimP", P.trimP);
  prefs.putFloat("rot", g_rot);
  prefs.putInt("pver", 7);   // v12.36: bump past v12.35-robust pver=5 blob so old stored gains can never shadow the baseline   // v12.25: NVS parameter version (stored v12.21 gains must not shadow the restored v12.20 baseline)
  prefs.putInt("autoLand", g_autoLandEn);
  prefs.end();
}

static void paramsLoad() {
  paramsDefault();
  prefs.begin("r7i", true);
  if (prefs.isKey("autoLand")) g_autoLandEn = prefs.getInt("autoLand", 1);
  // v12.15: only honour stored PIDs written by this parameter version (pver>=2); an older NVS blob is ignored and
  // overwritten with the new defaults after the clamps below (otherwise old 0.45/0.28/0.018 would shadow them).
  const bool useStored = prefs.isKey("angP") && prefs.getInt("pver", 0) >= 7;
  if (useStored) {
    P.angP = fmaxf(prefs.getFloat("angP", P.angP), 6.5f);
    P.rp = fmaxf(prefs.getFloat("rp", P.rp), 0.44f); P.ri = prefs.getFloat("ri", P.ri); P.rd = fmaxf(prefs.getFloat("rd", P.rd), 0.0145f);
    P.pp = prefs.getFloat("pp", P.pp); P.pi = prefs.getFloat("pi", P.pi); P.pd = prefs.getFloat("pd", P.pd);
    P.yp = prefs.getFloat("yp", P.yp);
    P.idle = prefs.getInt("idle", P.idle); P.mthr = prefs.getInt("mthr", P.mthr);
    P.mang = prefs.getFloat("mang", P.mang);
    P.sgR = prefs.getInt("sgR", P.sgR); P.sgP = prefs.getInt("sgP", P.sgP); P.sgY = prefs.getInt("sgY", P.sgY);
    P.trMax = prefs.getFloat("trMax", P.trMax);
    P.trimR = prefs.getFloat("trimR", P.trimR); P.trimP = prefs.getFloat("trimP", P.trimP);
    g_rot = prefs.getFloat("rot", 0.0f);
  }
  prefs.end();
  // 越界修正（NVS 里可能存过坏值）
  if (P.idle < 0) P.idle = 0; if (P.idle > 300) P.idle = 300;
  if (P.mthr < 980) P.mthr = 980; if (P.mthr > 1000) P.mthr = 1000;
  if (P.mang < 5.0f) P.mang = 5.0f; if (P.mang > 45.0f) P.mang = 45.0f;
  if (P.trMax < 30.0f) P.trMax = 30.0f; if (P.trMax > 500.0f) P.trMax = 500.0f;
  if (P.sgR != -1) P.sgR = 1;
  if (P.sgP != -1) P.sgP = 1;
  if (P.sgY != -1) P.sgY = 1;
  if (!useStored) paramsSave();   // persist the new baseline + pver=4 (first boot after upgrade)
}

// ---------------------------------------------------------------- 飞行状态
enum Mode { M_IDLE = 0, M_FLY = 1, M_SPIN = 2 };

static volatile int      g_mode = M_IDLE;
static volatile bool     g_armed = false;
static volatile int      g_thr = 0;        // 油门指令 0..1000
static volatile int      g_spin = 0;       // 起转测试 ppm
static volatile int      g_bumpCh = -1;    // 单路点动电机索引 0..3 (-1=关)
static volatile int      g_bumpThr = 0;    // 单路点动低油门 80..260
static volatile uint32_t g_bumpStart = 0;  // 唤醒零帧结束 millis()
static volatile uint32_t g_bumpUntil = 0;  // 单路点动截止 millis()
static volatile float    g_stkRoll = 0;    // -1..1
static volatile float    g_stkPitch = 0;   // -1..1
static volatile float    g_stkYaw = 0;     // -1..1
static volatile uint32_t g_lastStick = 0;  // 链路心跳（ms）

static volatile float    g_roll = 0, g_pitch = 0, g_yaw = 0;      // deg
static volatile float    g_gr = 0, g_gp = 0, g_gy = 0;            // dps（机体轴）
static volatile float    g_ax = 0, g_ay = 0, g_az = 0;            // g
static volatile int      g_out[4] = {0, 0, 0, 0};
static volatile uint32_t g_loopHz = 0;
static volatile uint32_t g_fault = 0;
static volatile uint32_t g_armMs = 0;

// 单路点动（未解锁时用于验证接线/桨向，到点自停）
static volatile int      g_jogPm[4]  = {0, 0, 0, 0};
static volatile uint32_t g_jogEnd[4] = {0, 0, 0, 0};

static volatile uint32_t vbatMv = 0;
static volatile uint32_t batteryAt = 0;
static volatile uint32_t lease = 0, lastSeq = 0, armChallenge = 0;
static volatile bool chimeDone = false;
static volatile bool stopPending=false, calibrating=false;
static bool imuPresent=false;
static volatile uint32_t calTries=0;
static volatile uint32_t maxPeriod=0, longPeriods=0;
static volatile uint8_t g_diagStage=0, g_longStage=0;   // v12.10: where a >4 ms control tick spent its time
static volatile uint32_t g_longCnt=0, g_wakeLongCnt=0;   // v12.10: long in-tick / long wake-gap counters
static int64_t g_csT0=0;   // controlStep start (esp_timer us) for the stage diagnostic
static inline float smooth01(float x){ x = x<0.0f?0.0f:(x>1.0f?1.0f:x); return x*x*(3.0f-2.0f*x); }   // v12.9 continuous weights: smoothstep only, no hard switch
static uint32_t stallAt[4]={}, stallGood[4]={};
static volatile uint32_t lastEscAt[4]={};
static volatile bool escQuiet=false;
static uint32_t idleStart=0, wakeStart=0;
static volatile bool escWaking=false;
static uint32_t bootId=0;
static volatile bool otaOpen=false, otaFinished=false;
static float slewThr=0, angleItR=0, angleItP=0;
static bool g_altHold=true, g_posHold=true, g_stkHoriz=true;
static float g_altTargetMm=500.0f;
static float g_flowSignR=1.0f, g_flowSignP=1.0f;
static float posIntR=0.0f, posIntP=0.0f;
static float savedTrimR=0.0f, savedTrimP=0.0f; // v12.40-rc30-hover: session-persistent hover CG trim
static bool touchOk=false;   // v12.9: touchdown confidence latch (reset on arm/disarm)
static float sampleConf169=0.0f, posConf=0.0f;   // v12.9: continuous position-hold confidence weight [0,1]
static float touchProb=0.0f;   // v12.9: continuous touchdown confidence (replaces the discrete 60 ms timer)
static float altHoverBase=745.0f;   // v12.9: online-adapted hover-thrust feed-forward (was fixed g_altHoverThr)
static volatile bool armReq=false; static volatile uint32_t armReqLease=0, armReqMs=0, armDoneLease=0;   // v12.9: arming executed on the control task
static const uint32_t ARM_REQ_TIMEOUT_MS = 40u;   // v12.9 Noah review (a): one shared window for the HTTP wait AND the control-task accept
static bool altKfReady = false;   // v12.8: altitude KF initialised (defined with the KF module below)
static int g_thrOutPrev = 0;     // v12.8: actual motor throttle of the previous tick (after alt-hold, low-bat cap, vcomp) -> baro prop-wash feed-forward uses the same quantity as the blackbox thr column
static float altFiltMm=0, vzMmS=0, altInt=0, altThrSlew=0;
static float altAzBias=0, altZInt=0, altRefZ=0, altRefV=0;
static uint32_t altLastSeq=0, baroLastSeq=0;
static float flowVxF=0, flowVyF=0, flowTrimR=0, flowTrimP=0;
// Slow optical-flow zero estimator. It only learns during a verified
// stationary hold, then stays frozen while the aircraft is translating.
static float flowBiasWx=0, flowBiasWy=0;
static uint32_t flowBiasSince=0;
// v12.0 Earth-frame horizontal estimator + disturbance observer + terrain offset + open-loop landing state
static float velWx=0, velWy=0, terrOffMm=0;
static float flowAx=0, flowAy=0;   // v12.5: low-pass world-frame flow acceleration (m/s^2) used by Mahony quasi-static gate
static FlowFrame12 motion;
static Release12 release;
static Station12 station;
static float leadX=0,leadY=0;
static HoverResidual12 hoverR,hoverP;
static Vision16 g_vis;
static portMUX_TYPE g_visMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool g_visNav = false; // Toggleable from main console (/api/cam/visnav)
static volatile bool g_rthActive = false;
static uint32_t g_rthArriveMs = 0;
static volatile uint32_t g_cmdRxCnt = 0;
static volatile uint32_t g_maxStickGapMs = 0;
static volatile uint32_t g_camLastClientMs = 0;
static uint8_t* g_camTxBuf = nullptr;
static constexpr size_t CAM_TX_CAP = 65536u;
static inline uint32_t visNowUs() { return (uint32_t)micros(); }
static bool softLandPrev=false; static float landThr=0;
static uint32_t touchNearMs=0;   // rc9: require a real near-ground interval before touchdown latch
static Contact10 ground10;
static Launch12 launch12;
static PilotLink12 pilotLink;
static volatile uint8_t linkStage=0;
static float stkRollF=0, stkPitchF=0, stkYawF=0, yawHoldDeg=0;
static float posEstX=0, posEstY=0, posRefX=0, posRefY=0;
static volatile bool g_altActive=false, g_posActive=false;
static bool softLanding=false;   // v10.9: closed-loop soft landing active (0<requested<420 while hovering)
static uint32_t tiltMs=0, yawMs=0;
static volatile uint32_t missedSamples=0;
static volatile bool mixLimited=false;
#define F_YAW 16
#define F_SENSOR_TIME 32
#define F_ESC 64
#define F_LAUNCH 128
static volatile bool imuOK = false;
static uint32_t i2cFail = 0;

// 故障位
#define F_IMU   0x01
#define F_LINK  0x02
#define F_TILT  0x04
#define F_BATT  0x08

// ---------------------------------------------------------------- PID
struct Pid {
  float kp, ki, kd;
  float it, pm, df, out;
  Pid() : kp(0), ki(0), kd(0), it(0), pm(0), df(0), out(0) {}
  void reset(float m) { it = 0; pm = m; df = 0; out = 0; }
  float step(float sp, float m, float dt, float imax, float dfc) {
    const float e = sp - m;
    it += ki * e * dt;
    if (it > imax) it = imax; else if (it < -imax) it = -imax;
    // 差分：先限幅再低通。250 Hz 下 (m-pm)/dt 会把陀螺噪声放大 250 倍，
    // 不限制的话 D 项一项就能把输出顶到满舵（这是台面上"输出乱跳"的真凶）。
    float dm = (m - pm) / dt;
    pm = m;
    if (dm >  1500.0f) dm =  1500.0f;
    if (dm < -1500.0f) dm = -1500.0f;
    const float rc = 1.0f / (2.0f * PI_F * dfc);
    const float a = dt / (rc + dt);
    df += (dm - df) * a;
    float dtm = kd * df;
    if (dtm >  250.0f) dtm =  250.0f;
    if (dtm < -250.0f) dtm = -250.0f;
    out = kp * e + it - dtm;
    if (out > 900.0f) out = 900.0f;
    if (out < -900.0f) out = -900.0f;
    return out;
  }
};

static Pid pidR, pidP, pidY;
// v12.15: the v12.14 online identifier was removed (closed-loop RLS of angular accel on its own output is biased:
// K_hat drifted 32->13 and corr 0.69->1.55 within ~5 s at hover = the exact moment both v12.14 flights oscillated).
// Replaced by the locked wide-margin rate-loop baseline in paramsDefault (rp/pp .31, ri/pi .22, rd/pd .0125).
static const float IMAX = 150.0f;    // 积分限幅 ppm
static const float DFC  = 30.0f;     // D 项低通 Hz（越低越不放大高频振动）
static float armRamp = 0;            // 解锁软启动 0→1

// 桌面调试回读（'P' 命令）：看清环内每个量，别靠猜
struct DbgT { float spR, spP, oR, oP, oY, thr, auth; };
static DbgT dbg = {0, 0, 0, 0, 0, 0, 1};


// ---------------------------------------------------------------- IMU
static float gb[3] = {0, 0, 0};      // 陀螺零偏 dps
static float mahIR = 0.0f, mahIP = 0.0f;   // v12.5: Mahony PI online gyro-rate bias integral (deg/s), reset on arm/disarm
static float fa[3] = {0, 0, 0};      // 加计低通
static float fg[3] = {0, 0, 0};      // 陀螺低通
static volatile bool zeroReq = false;
static volatile uint32_t g_zeroMs = 0;
static volatile bool levelReq = false;

// QMI8658 3 线 SPI（SDIO 一根线收发；模式 3，8 MHz）。读：地址最高位置 1。
static spi_device_handle_t imuSpi = nullptr;
static bool imuSpiInit() {
  if (imuSpi) return true;
  // 上电复位：先断 IMU 供电并把信号脚拉低（防倒灌），再上电
  pinMode(PIN_IMU_PWR, OUTPUT); digitalWrite(PIN_IMU_PWR, LOW);
  gpio_set_drive_capability((gpio_num_t)PIN_IMU_PWR, GPIO_DRIVE_CAP_3);   // IO44 直接给 IMU 供电：最大驱动档（约 40 mA），上电充电峰值约 33 mA
  for (int p : {PIN_IMU_CS, PIN_IMU_SCK, PIN_IMU_SDIO}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(PIN_IMU_INT, INPUT); delay(60);
  pinMode(PIN_IMU_CS, INPUT);               // 跟着 10k 上拉一起升，不提前选中
  digitalWrite(PIN_IMU_PWR, HIGH); delay(2);
  digitalWrite(PIN_IMU_SCK, HIGH); pinMode(PIN_IMU_CS, OUTPUT); digitalWrite(PIN_IMU_CS, HIGH); delay(20);
  spi_bus_config_t bus = {};
  bus.mosi_io_num = PIN_IMU_SDIO; bus.miso_io_num = -1; bus.sclk_io_num = PIN_IMU_SCK;
  bus.quadwp_io_num = -1; bus.quadhd_io_num = -1; bus.max_transfer_sz = 32;
  if (spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_DISABLED) != ESP_OK) return false;
  spi_device_interface_config_t dev = {};
  dev.mode = 3; dev.clock_speed_hz = 8 * 1000 * 1000; dev.spics_io_num = PIN_IMU_CS; dev.queue_size = 2;
  dev.flags = SPI_DEVICE_3WIRE | SPI_DEVICE_HALFDUPLEX; dev.command_bits = 8;
  return spi_bus_add_device(SPI3_HOST, &dev, &imuSpi) == ESP_OK;
}
static bool g_imuUseI2c = false;
static uint8_t g_imuI2cAddr = 0x6B;
static bool imuW(uint8_t reg, uint8_t v) {
  if (g_imuUseI2c) {
    Wire1.beginTransmission(g_imuI2cAddr); Wire1.write(reg); Wire1.write(v);
    return Wire1.endTransmission() == 0;
  }
  spi_transaction_t t = {};
  t.cmd = reg & 0x7F; t.length = 8; t.flags = SPI_TRANS_USE_TXDATA; t.tx_data[0] = v;
  return spi_device_polling_transmit(imuSpi, &t) == ESP_OK;
}
static bool imuR(uint8_t reg, uint8_t* b, uint8_t n) {
  if (g_imuUseI2c) {
    Wire1.beginTransmission(g_imuI2cAddr); Wire1.write(reg);
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((int)g_imuI2cAddr, (int)n) != n) return false;
    for (uint8_t i = 0; i < n; i++) b[i] = Wire1.read();
    return true;
  }
  spi_transaction_t t = {};
  t.cmd = 0x80 | reg; t.rxlength = 8 * n; t.rx_buffer = b;
  return spi_device_polling_transmit(imuSpi, &t) == ESP_OK;
}
static bool imuInit() {
  // Power-cycle QMI8658 with CS=HIGH FIRST so it cleanly boots into I2C mode (matching 1127 R7i board!)
  pinMode(PIN_IMU_PWR, OUTPUT); digitalWrite(PIN_IMU_PWR, LOW);
  gpio_set_drive_capability((gpio_num_t)PIN_IMU_PWR, GPIO_DRIVE_CAP_3);
  pinMode(PIN_IMU_CS, OUTPUT); digitalWrite(PIN_IMU_CS, LOW);
  pinMode(PIN_IMU_SCK, INPUT); pinMode(PIN_IMU_SDIO, INPUT); pinMode(PIN_IMU_INT, INPUT);
  delay(60);
  digitalWrite(PIN_IMU_CS, HIGH);
  digitalWrite(PIN_IMU_PWR, HIGH);
  delay(80);

  Wire1.begin(PIN_IMU_SDIO, PIN_IMU_SCK, 400000);
  Wire1.setTimeOut(4);
  delay(10);
  g_imuUseI2c = true;
  for (uint8_t addr : { (uint8_t)0x6A, (uint8_t)0x6B }) {
    Wire1.beginTransmission(addr);
    if (Wire1.endTransmission() == 0) {
      g_imuI2cAddr = addr;
      uint8_t who = 0;
      if (imuR(0x00, &who, 1) && who == 0x05) {
        imuW(0x02, 0x40);    // CTRL1: ADDR_AI=1, BE=0 (little endian)
        imuW(0x03, 0x23);    // CTRL2: ±8g (4096 LSB/g), aODR=3 -> 6-DOF 896.8 Hz (was 0x24 = 448.4 Hz; 500 Hz poll hit repeats)
        imuW(0x04, 0x53);    // CTRL3: ±512dps (64 LSB/dps), gODR=3 -> 6-DOF 896.8 Hz (CTRL5=0x11 LPF 2.66% ODR -> ~24 Hz)
        imuW(0x06, 0x11);    // CTRL5: LPF enable
        imuW(0x08, 0x03);    // CTRL7: enable accel + gyro
        delay(50);
        Serial.printf("#IMU,bus=I2C,addr=0x%02X\n", addr);
        return true;
      }
    }
  }
  Wire1.end();

  // Fallback: 3-wire SPI mode
  g_imuUseI2c = false;
  if (imuSpiInit()) {
    uint8_t who = 0;
    for (int k = 0; k < 6; k++) {
      imuW(0x02, 0xC0);
      if (imuR(0x00, &who, 1) && who == 0x05) {
        imuW(0x03, 0x23); imuW(0x04, 0x53); imuW(0x06, 0x77); imuW(0x08, 0x03);
        delay(120);
        Serial.println("#IMU,bus=SPI");
        return true;
      }
      delay(30);
    }
  }
  Serial.println("#ERR,IMU_WHO,NONE");
  return false;
}

// 读一帧原始数据，换算成 g / dps
static bool accCal=false;
static bool imuRead(float a[3], float g[3], int16_t* raw, uint32_t* readUs) {
  uint8_t b[12];
  if (!imuR(0x35, b, 12)) return false;
  uint8_t ored=0, anded=255;
  for (uint8_t v : b) { ored|=v; anded&=v; }
  if (!ored || anded==255) return false;
  if(raw && readUs){
    *readUs=(uint32_t)esp_timer_get_time();
    for(int i=0;i<6;i++)raw[i]=(int16_t)((uint16_t)b[2*i+1]<<8|b[2*i]);
  }
  a[0] = -(float)(int16_t)(b[1]  << 8 | b[0])  / 4096.0f;   // 底面装：x 取反
  a[1] = (float)(int16_t)(b[3]  << 8 | b[2])  / 4096.0f;
  a[2] = -(float)(int16_t)(b[5]  << 8 | b[4])  / 4096.0f;   // 底面装：z 取反
  // Six-face calibration after mounting signs, before filter and body rotation.
  if(accCal){
    a[0]=(a[0]-(0.02916667f))/0.99916667f;
    a[1]=(a[1]-(-0.03000000f))/1.00000000f;
    a[2]=(a[2]-(0.12000000f))/1.00000000f;
  }
  g[0] = -(float)(int16_t)(b[7]  << 8 | b[6])  / 64.0f;
  g[1] = (float)(int16_t)(b[9]  << 8 | b[8])  / 64.0f;
  g[2] = -(float)(int16_t)(b[11] << 8 | b[10]) / 64.0f;
  return true;
}

// ---------------------------------------------------------------- 电机（DShot600 → Bluejay）
// RMT 40 MHz（25 ns/格）：位周期 1.67 µs；1 = 高 1.25 µs，0 = 高 0.625 µs。16 位 = 11 位油门 + 1 位回传请求 + 4 位校验。
// 油门 0 = 停（未解锁时一直发 0，电调才会进入可解锁状态）；1..1000‰ → 48..2047。
static rmt_data_t dsBuf[4][17];
static bool dsOK[4] = {false, false, false, false};
uint16_t dshotFrame(uint16_t v11, bool tlm) {
  uint16_t p = (uint16_t)((v11 << 1) | (tlm ? 1 : 0));
  uint16_t crc = (p ^ (p >> 4) ^ (p >> 8)) & 0x0F;
  return (uint16_t)((p << 4) | crc);
}
static portMUX_TYPE g_dsMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool g_dshotHold = false;
static volatile bool g_jogForce = false;
static volatile uint32_t g_dsT0 = 240u, g_dsT1 = 560u, g_dsTB = 800u; // 240MHz cycles: 1.00us / 2.333us / 3.333us
static volatile uint32_t g_rpm[4] = {0, 0, 0, 0};
static volatile uint32_t g_tlmOk[4] = {0, 0, 0, 0};
static volatile uint32_t g_tlmMiss[4] = {0, 0, 0, 0};
static volatile uint8_t  g_tlmRR = 0;
static constexpr uint32_t MOTOR_POLE_PAIRS = 6u; // YSIDO 1104 8600KV = 9N12P (12 poles = 6 pole pairs)

static __attribute__((always_inline)) inline void IRAM_ATTR dsSpinCyc(uint32_t start, uint32_t cyc) {
  while ((uint32_t)(esp_cpu_get_cycle_count() - start) < cyc) {}
}
static __attribute__((always_inline)) inline uint16_t IRAM_ATTR dshotFrameInv(uint16_t v11, bool tlm) {
  uint16_t p = (uint16_t)((v11 << 1) | (tlm ? 1u : 0u));
  uint16_t crc = (~(p ^ (p >> 4) ^ (p >> 8))) & 0x0Fu; // Bidirectional DShot uses inverted CRC!
  return (uint16_t)((p << 4) | crc);
}
static int8_t IRAM_ATTR gcr5to4(uint8_t s) {
  switch (s & 0x1Fu) {
    case 0x19: return 0x0; case 0x1B: return 0x1; case 0x12: return 0x2; case 0x13: return 0x3;
    case 0x1D: return 0x4; case 0x15: return 0x5; case 0x16: return 0x6; case 0x17: return 0x7;
    case 0x1A: return 0x8; case 0x09: return 0x9; case 0x0A: return 0xA; case 0x0B: return 0xB;
    case 0x1E: return 0xC; case 0x0D: return 0xD; case 0x0E: return 0xE; case 0x0F: return 0xF;
    default: return -1;
  }
}
static bool decodeBidirGcr(const uint32_t *edges, int nEdges, uint32_t &outRpm) {
  if (nEdges < 2) return false;
  uint32_t gcr = 0;
  int bits = 0;
  uint32_t level = 0; // first edge is falling (1 -> 0)
  for (int e = 1; e < nEdges && bits < 21; e++) {
    uint32_t dt = edges[e] - edges[e - 1];
    int cnt = (int)((dt + 320u) / 640u); // 375 kbps = 2.667us = 640 cycles @ 240MHz
    if (cnt < 1) cnt = 1;
    if (cnt > 21 - bits) cnt = 21 - bits;
    for (int b = 0; b < cnt; b++) { gcr = (gcr << 1) | level; bits++; }
    level ^= 1u;
  }
  while (bits < 21) { gcr = (gcr << 1) | level; bits++; }
  uint32_t gcr20 = (gcr ^ (gcr >> 1)) & 0xFFFFFu;
  int8_t n3 = gcr5to4((gcr20 >> 15) & 0x1Fu);
  int8_t n2 = gcr5to4((gcr20 >> 10) & 0x1Fu);
  int8_t n1 = gcr5to4((gcr20 >>  5) & 0x1Fu);
  int8_t n0 = gcr5to4((gcr20 >>  0) & 0x1Fu);
  if (n3 < 0 || n2 < 0 || n1 < 0 || n0 < 0) return false;
  uint16_t val = (uint16_t)((n3 << 12) | (n2 << 8) | (n1 << 4) | n0);
  uint16_t p = val >> 4;
  uint16_t crc = (~(p ^ (p >> 4) ^ (p >> 8))) & 0x0Fu;
  if (crc != (val & 0x0Fu)) return false;
  if (p == 0x0FFFu) { outRpm = 0; return true; } // stopped
  uint32_t period_us = ((uint32_t)(p & 0x01FFu)) << ((p >> 9) & 0x07u);
  if (period_us == 0) return false;
  uint32_t erpm = 60000000u / period_us;
  outRpm = erpm / MOTOR_POLE_PAIRS;
  return true;
}
static void __attribute__((noinline)) IRAM_ATTR dshotSend(int i, uint16_t v11, bool tlm = false, bool readRpm = false) {
  if (i < 0 || i > 3 || !dsOK[i]) return;
  const int pin = PIN_DSHOT[i];
  const uint32_t mask = (1u << pin);
  const uint16_t f = dshotFrameInv(v11, tlm);
  const uint32_t t0c = g_dsT0, t1c = g_dsT1, tbc = g_dsTB;
  uint32_t edges[24];
  int nEdges = 0;
  portENTER_CRITICAL(&g_dsMux);
  GPIO.out_w1ts = mask;
  GPIO.enable_w1ts = mask;
  for (int k = 0; k < 16; k++) {
    const bool one = (f & (0x8000u >> k)) != 0;
    GPIO.out_w1tc = mask; // Inverted DShot: active LOW pulse!
    uint32_t ts = esp_cpu_get_cycle_count();
    dsSpinCyc(ts, one ? t1c : t0c);
    GPIO.out_w1ts = mask; // Return HIGH
    dsSpinCyc(ts, tbc);
  }
  if (readRpm) {
    GPIO.enable_w1tc = mask; // Switch to INPUT (internal pullup keeps line HIGH)
    uint32_t tWait = esp_cpu_get_cycle_count();
    while ((GPIO.in & mask) != 0) {
      if ((uint32_t)(esp_cpu_get_cycle_count() - tWait) > 16800u) break; // 70us wait for ESC response
    }
    if ((GPIO.in & mask) == 0) {
      uint32_t tStart = esp_cpu_get_cycle_count();
      edges[nEdges++] = tStart;
      uint32_t prev = 0;
      while (nEdges < 23) {
        uint32_t now = esp_cpu_get_cycle_count();
        if ((uint32_t)(now - tStart) > 17500u) break; // 73us max frame (21 bits = 56us)
        uint32_t cur = (GPIO.in & mask) ? 1u : 0u;
        if (cur != prev) { edges[nEdges++] = now; prev = cur; }
      }
    }
    GPIO.out_w1ts = mask;
    GPIO.enable_w1ts = mask; // Restore OUTPUT HIGH
  }
  portEXIT_CRITICAL(&g_dsMux);
  if (readRpm) {
    uint32_t rpm = 0;
    if (decodeBidirGcr(edges, nEdges, rpm)) {
      g_rpm[i] = rpm;
      g_tlmOk[i]++; lastEscAt[i]=millis();
    } else {
      g_tlmMiss[i]++;
    }
  }
}
static void __attribute__((noinline)) writeMotors(int o[4]) {
  if (g_dshotHold) return;
  // v12.40-rc34-hwrmt: 100% Hardware RMT 4-channel concurrent DShot300 (25ns hardware precision, 0 interrupts disabled, <15us CPU!).
  // Never pull lines into an invalid quiet state; always emit valid 0-throttle hardware RMT frames when disarmed so Bluejay ESCs stay locked.
  const uint32_t nowMs = millis();
  for (int i = 0; i < 4; i++) {
    int v = o[i];
    const bool bumpOk = (!g_armed && g_mode==M_IDLE && !stopPending && !otaOpen && g_bumpCh==i && v>0 && v<=260);
    if (!bumpOk && (!g_armed || g_mode!=M_FLY || stopPending || !lease)) v = 0;
    if (v < 0) v = 0; if (v > DUTY_MAX) v = DUTY_MAX;
    g_out[i] = v;
    if (!dsOK[i]) continue;
    const uint16_t v11 = (v == 0) ? 0u : (uint16_t)(48u + (uint32_t)v * 1999u / 1000u);
    const uint16_t f = dshotFrame(v11, false); // Standard DShot300 (idle LOW, active HIGH pulse; 40MHz = 25ns/tick)
    for (int k = 0; k < 16; k++) {
      const bool one = (f & (0x8000u >> k)) != 0;
      dsBuf[i][k].level0 = 1;
      dsBuf[i][k].duration0 = one ? 93u : 40u; // 2.325us / 1.000us HIGH
      dsBuf[i][k].level1 = 0;
      dsBuf[i][k].duration1 = one ? 40u : 93u; // 1.000us / 2.325us LOW (total 3.325us = DShot300)
    }
    rmtWriteAsync(PIN_DSHOT[i], dsBuf[i], 16);
    lastEscAt[i] = nowMs;
  }
}

static void motorsOff() { int o[4] = {0, 0, 0, 0}; writeMotors(o); }

static void boardInit() {
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_DSHOT[i], OUTPUT);
    digitalWrite(PIN_DSHOT[i], LOW);
    dsOK[i] = rmtInit(PIN_DSHOT[i], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 40000000);
    if (dsOK[i]) rmtSetEOT(PIN_DSHOT[i], 0); // Standard DShot300 idle LOW
  }
  pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, LOW);
  motorsOff();
}

// ---------------------------------------------------------------- 舵机小板（CH32V003，I2C 0x40）+ 外设探测
static bool pcaOK = false;
static uint16_t svUs[8] = {0};
static bool svPower = false;
static bool i2cW8(uint8_t ad, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(ad); Wire.write(reg); Wire.write(v); return Wire.endTransmission() == 0;
}
static bool i2cR8(uint8_t ad, uint8_t reg, uint8_t* v) {
  Wire.beginTransmission(ad); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)ad, 1) != 1) return false;
  *v = Wire.read(); return true;
}
static void servoPower(bool on) {        // 舵机小板寄存器 0x01：两路 5.1 V 升压开关
  svPower = on;
  if (pcaOK) i2cW8(PCA_ADDR, 0x01, on ? 1 : 0);
}
static void servoWrite(int ch, int us) { // ch 0..7；us=0 关掉这一路（不出脉冲）
  if (ch < 0 || ch > 7) return;
  if (us != 0) us = constrain(us, 500, 2450);
  svUs[ch] = (uint16_t)us;
  if (!pcaOK) return;
  Wire.beginTransmission(PCA_ADDR); Wire.write(0x10 + 2 * ch); Wire.write(us & 0xFF); Wire.write(us >> 8); Wire.endTransmission();
}
static void servoInit() {                // 小板没插就跳过，不影响飞行
  uint8_t m = 0;
  pcaOK = i2cR8(PCA_ADDR, 0x00, &m) && m == 0xC3;
  if (!pcaOK) { Serial.println("#INFO,no servo board"); return; }
  for (int ch = 0; ch < 8; ch++) servoWrite(ch, 0);
  servoPower(false);                     // 上电 5 V 关：舵机不乱动
}
static volatile uint32_t probeSnapshot = 0;
static uint32_t periph = 0;              // 位：1 舵机小板，2 气压计，4 测距，8 光流，16 GPS
static uint8_t flowSpiR(uint8_t reg) {
  digitalWrite(PIN_FLOW_CS, LOW); delayMicroseconds(1);
  SPI.transfer(reg & 0x7F); delayMicroseconds(40);
  uint8_t v = SPI.transfer(0); digitalWrite(PIN_FLOW_CS, HIGH); delayMicroseconds(20);
  return v;
}
static void periphProbe() {
  uint8_t v = 0; periph = pcaOK ? 1 : 0;
  if (i2cR8(BARO_ADDR, 0x0D, &v) && (v >> 4) == 0x1) periph |= 2;        // SPA06：ID 寄存器高 4 位 = 1
  Wire.beginTransmission(TOF_ADDR); Wire.write(0x01); Wire.write(0x0F);   // VL53L1X：16 位寄存器 0x010F = 0xEA
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom((int)TOF_ADDR, 1) == 1 && Wire.read() == 0xEA) periph |= 4;
  SPI.begin(PIN_FLOW_SCK, PIN_FLOW_MISO, PIN_FLOW_MOSI, -1);
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
  pinMode(PIN_FLOW_CS, OUTPUT); digitalWrite(PIN_FLOW_CS, HIGH); delay(2);
  if (flowSpiR(0x00) == 0x49) periph |= 8;                                // PMW3901 产品 ID
  SPI.endTransaction();
  Wire.beginTransmission(GPS_ADDR); Wire.write(0xFD);                      // u-blox DDC：0xFD/0xFE = 待读字节数，应答即在
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom((int)GPS_ADDR, 2) == 2) { Wire.read(); Wire.read(); periph |= 16; }
  probeSnapshot = 0x100u | periph;
  Serial.printf("#PERIPH,servo=%d,baro=%d,tof=%d,flow=%d,gps=%d\n", periph & 1 ? 1 : 0, periph & 2 ? 1 : 0, periph & 4 ? 1 : 0, periph & 8 ? 1 : 0, periph & 16 ? 1 : 0);
}

// Read-only for flight control. Neither sensor is allowed to drive a motor.
static VL53L1X ranger;
static Bitcraze_PMW3901 optical(PIN_FLOW_CS);
static bool hasRanger=false, hasFlow=false, hasBaro=false;
static volatile int16_t flowX=0,flowY=0;
static volatile uint8_t flowQuality=0;
// Safety interlocks only. Never stop motors on flow quality loss.
static volatile uint32_t flowSampleMs=0;
static portMUX_TYPE bbFlowMux=portMUX_INITIALIZER_UNLOCKED;
static struct {uint32_t us,seq,ms; int16_t x,y,q; bool seen;} bbFlow{};
static volatile float flowEvidence=0.0f;
static volatile uint32_t flowLastGood=0;
static volatile bool flowEstablished=false;
static void observeFlow(uint32_t sampleMs, uint8_t quality){
  const uint32_t previous=flowSampleMs;
  const uint32_t elapsed=sampleMs-previous;
  const float q=float(quality);
  // v12.40-rc23-pro: prevent false "optical flow discontinuous" UI flicker from single I2C/Core-0 41ms jitter
  // or close-to-floor defocus (8-25mm). Preflight allows gap<=150ms & Q>=10; in-flight FlowFrame12 still enforces Q>=25 & <=65ms.
  const uint8_t minQ = g_armed ? (uint8_t)FlowFrame12::minQuality : (uint8_t)10u;
  const uint32_t maxGap = g_armed ? FlowFrame12::maxAgeMs : 150u;
  const float credible=quality>=minQ && elapsed>=8u &&
                       elapsed<=maxGap ? q*q/(q*q+49.f) : 0.f;
  const float decay=expf(-0.001f*float(elapsed)/0.35f);
  const float credit=1.0f-expf(-0.001f*fminf(20.0f,float(elapsed))/0.35f);
  flowEvidence=flowEvidence*decay+credit*credible;
  if(elapsed>maxGap)flowEstablished=false;
  if(credible>0.f)flowLastGood=sampleMs;
  if(flowEvidence<.40f || sampleMs-flowLastGood>150u)flowEstablished=false;
  else if(credible>0.f && flowEvidence>=.50f)flowEstablished=true;
  flowSampleMs=sampleMs;
}
static bool flowVerified(){
  const uint32_t last=flowSampleMs;
  const uint32_t now=millis();
  const uint32_t lim = g_armed ? FlowFrame12::maxAgeMs : 150u;
  return hasFlow && last && flowEstablished && now-last<=lim &&
         now-flowLastGood<=150u && flowEvidence>=.40f;
}
static volatile uint32_t flowSeq=0,baroSeq=0,baroAt=0;
static portMUX_TYPE rangeMux=portMUX_INITIALIZER_UNLOCKED;
static Range12 latestRange;
static Range12 readRange(){
  portENTER_CRITICAL(&rangeMux);
  const Range12 frame=latestRange;
  portEXIT_CRITICAL(&rangeMux);
  return frame;
}
static volatile float baroPa=101325.0f, baroZeroPa=101325.0f, baroAltMm=0.0f;
static int32_t bC0=0,bC1=0,bC00=0,bC10=0,bC01=0,bC11=0,bC20=0,bC21=0,bC30=0;
static int32_t signExt(uint32_t v, int bits) {
  const uint32_t m = 1u << (bits - 1);
  return (int32_t)((v ^ m) - m);
}
static bool i2cReadBlock(uint8_t addr, uint8_t reg, uint8_t* dst, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) dst[i] = Wire.read();
  return true;
}
static bool i2cWrite8(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool baroInit() {
  uint8_t c[18];
  if (!i2cReadBlock(BARO_ADDR, 0x10, c, 18)) return false;
  bC0  = signExt(((uint32_t)c[0] << 4) | (c[1] >> 4), 12);
  bC1  = signExt((((uint32_t)c[1] & 0x0Fu) << 8) | c[2], 12);
  bC00 = signExt(((uint32_t)c[3] << 12) | ((uint32_t)c[4] << 4) | (c[5] >> 4), 20);
  bC10 = signExt((((uint32_t)c[5] & 0x0Fu) << 16) | ((uint32_t)c[6] << 8) | c[7], 20);
  bC01 = signExt(((uint32_t)c[8] << 8) | c[9], 16);
  bC11 = signExt(((uint32_t)c[10] << 8) | c[11], 16);
  bC20 = signExt(((uint32_t)c[12] << 8) | c[13], 16);
  bC21 = signExt(((uint32_t)c[14] << 8) | c[15], 16);
  bC30 = signExt(((uint32_t)c[16] << 8) | c[17], 16);
  // 16 Hz, 16x oversampling pressure (kP=253952), external temp 16 Hz 1x (kT=524288)
  if (!i2cWrite8(BARO_ADDR, 0x06, 0x44)) return false;
  if (!i2cWrite8(BARO_ADDR, 0x07, 0xC0)) return false;
  if (!i2cWrite8(BARO_ADDR, 0x09, 0x04)) return false;
  if (!i2cWrite8(BARO_ADDR, 0x08, 0x07)) return false;
  return true;
}
static void baroRead(uint32_t now) {
  uint8_t d[6];
  if (!i2cReadBlock(BARO_ADDR, 0x00, d, 6)) return;
  const int32_t pRaw = signExt(((uint32_t)d[0] << 16) | ((uint32_t)d[1] << 8) | d[2], 24);
  const int32_t tRaw = signExt(((uint32_t)d[3] << 16) | ((uint32_t)d[4] << 8) | d[5], 24);
  const float pSc = (float)pRaw / 253952.0f;
  const float tSc = (float)tRaw / 524288.0f;
  const float pa = (float)bC00 + pSc * ((float)bC10 + pSc * ((float)bC20 + pSc * (float)bC30))
                 + tSc * (float)bC01 + tSc * pSc * ((float)bC11 + pSc * (float)bC21);
  if (!isfinite(pa) || pa < 70000.0f || pa > 120000.0f) return;
  if (baroSeq == 0) baroZeroPa = pa;
  else if (!g_armed) baroZeroPa += (pa - baroZeroPa) * 0.05f;
  baroPa = pa;
  baroAltMm = (baroZeroPa - pa) * 84.3f;
  baroAt = now;
  ++baroSeq;
}
static int rangeValue(uint32_t now) {
  return readRange().value(now);
}
// Only for the two pre-arm checks. A missing initial height must not cause
// takeoff to start on manual throttle before the altitude estimator is seeded.
static bool takeoffRangeReady(uint32_t now){
  if(!g_altHold)return true;
  return hasRanger && readRange().groundReady(now);
}
static void initMeasurements(){
  if(periph&2) hasBaro=baroInit();
  if(periph&4){
    ranger.setTimeout(100);
    hasRanger=ranger.init() && ranger.setDistanceMode(VL53L1X::Short) &&
              ranger.setMeasurementTimingBudget(30000);
    if(hasRanger) ranger.startContinuous(40);
  }
  if(periph&8) hasFlow=optical.begin();
}
static void pollMeasurements(){
  static uint32_t nextRange=0,nextFlow=0,nextBaro=0;
  const uint32_t now=millis();
  if(g_dshotHold || otaOpen) return;
  if(hasBaro && (int32_t)(now-nextBaro)>=0){
    nextBaro=now+40;
    baroRead(now);
  }
  if(hasRanger && (int32_t)(now-nextRange)>=0){
    nextRange=now+10;
    if(ranger.dataReady() && !ranger.last_status){
      const int mm=ranger.read(false);
      const uint8_t status=ranger.last_status ? 255 : (uint8_t)ranger.ranging_data.range_status;
      const uint32_t stamp=millis();
      static GroundWindow12 groundWindow;
      const bool nearStable=groundWindow.push(mm,status,stamp);
      portENTER_CRITICAL(&rangeMux);
      latestRange={mm,status,stamp,latestRange.seq+1u,nearStable};
      portEXIT_CRITICAL(&rangeMux);
    }
  }
  if(hasFlow && (int32_t)(now-nextFlow)>=0){
    nextFlow=now+20;
    int16_t dx=0,dy=0;
    optical.readMotionCount(&dx,&dy);
    const uint32_t motionUs=(uint32_t)esp_timer_get_time();
    SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
    flowQuality=flowSpiR(0x07);
    SPI.endTransaction();
    flowX=dx; flowY=dy; observeFlow(millis(),flowQuality); ++flowSeq;
    portENTER_CRITICAL(&bbFlowMux);
    bbFlow={motionUs,flowSeq,flowSampleMs,dx,dy,(int16_t)flowQuality,true};
    portEXIT_CRITICAL(&bbFlowMux);
  }
}

// ---------------------------------------------------------------- 混控
// 机体轴定义：pitch+ = 抬头，roll+ = 右滚，yaw+ = 机头右转
//   M1 前左： thr +pitch +roll -yaw
//   M2 前右： thr +pitch -roll +yaw
//   M3 后左： thr -pitch +roll +yaw
//   M4 后右： thr -pitch -roll -yaw
// 依据：抬头要让前侧推力大；右滚要让左侧推力大；机头右转要让逆时针桨（M2 M3）加速。
static void mixOutput(int thr, float oR, float oP, float oY, int o[4]) {
  // v12.13 yaw-reserve mixer (replaces the v12.6 roll/pitch-first priority that starved yaw under low battery /
  // a persistent yaw torque): the REQUESTED yaw torque is reserved first. Roll/pitch differential is scaled down
  // if needed to keep room for yaw on both sides, and the collective centre may move a little so yaw always gets
  // its full authority (capped only by the throttle-dependent physical limit yMax = min(125, 0.24*thr)).
  if (thr<=0 || !isfinite(oR) || !isfinite(oP) || !isfinite(oY)) {
    for(int i=0;i<4;i++) o[i]=0;
    return;
  }
  const float cap=P.mthr;
  const float floor=thr>=180 ? 55.f : 0.f;
  const float usable=fmaxf(0.f, cap-floor);
  float yDes=fminf(roundf(fabsf(oY)), floorf(fminf(125.f, 0.24f*(float)thr)));
  yDes=fminf(yDes, 0.5f*usable);
  float r=roundf(oR), p=roundf(oP);
  float c[4]={r+p,-r+p,r-p,-r-p};
  float cmin=1e9f, cmax=-1e9f;
  for(int i=0;i<4;i++){ if(c[i]<cmin)cmin=c[i]; if(c[i]>cmax)cmax=c[i]; }
  if ((cmax-cmin) + 2.0f*yDes > usable) {          // scale roll/pitch so both yaw sides keep yDes room
    const float room=fmaxf(0.f, usable - 2.0f*yDes);
    const float sc=(cmax-cmin)>1e-6f ? room/(cmax-cmin) : 0.f;
    r=roundf(r*sc); p=roundf(p*sc);
    c[0]=r+p; c[1]=-r+p; c[2]=r-p; c[3]=-r-p;
    cmin=1e9f; cmax=-1e9f;
    for(int i=0;i<4;i++){ if(c[i]<cmin)cmin=c[i]; if(c[i]>cmax)cmax=c[i]; }
  }
  const float lo=floor - cmin + yDes;
  const float hi=cap - cmax - yDes;
  const float center=constrain((float)thr, lo, fmaxf(lo, hi));
  const int sign[4]={-1,1,1,-1};
  const float y=copysignf(yDes, oY);
  for(int i=0;i<4;i++){
    const int v=(int)lrintf(center+c[i]+sign[i]*y);
    o[i]=v<0 ? 0 : (v>P.mthr ? P.mthr : v);
  }
}

// ---------------------------------------------------------------- 姿态
static float rollF = 0, pitchF = 0, yawF = 0;
// 两状态卡尔曼：x = [角度, 陀螺零偏]，量测 = 加计角度。单位：度、度/秒
struct Kal {
  float ang = 0, bias = 0, P00 = 0, P01 = 0, P10 = 0, P11 = 0;
  void seed(float a) { ang = a; bias = 0; P00 = P01 = P10 = P11 = 0; }
  float step(float meas, float rate, float dt, float R) {
    const float Qa = 0.001f, Qb = 0.003f;
    ang += dt * (rate - bias);
    P00 += dt * (dt * P11 - P01 - P10 + Qa);
    P01 -= dt * P11; P10 -= dt * P11; P11 += Qb * dt;
    const float S = P00 + R, K0 = P00 / S, K1 = P10 / S;
    float y = meas - ang; if (y > 180) y -= 360; if (y < -180) y += 360;
    ang += K0 * y; bias += K1 * y;
    if (ang > 180) ang -= 360; if (ang < -180) ang += 360;
    if (bias > 20) bias = 20; if (bias < -20) bias = -20;
    const float p00 = P00, p01 = P01;
    P00 -= K0 * p00; P01 -= K0 * p01; P10 -= K1 * p00; P11 -= K1 * p01;
    return ang;
  }
};
static Kal kR, kP;
static bool  attSeeded = false;

static inline float lpfStep(float y, float x, float dt, float fc) {
  const float rc = 1.0f / (2.0f * PI_F * fc);
  return y + (x - y) * (dt / (rc + dt));
}

// ---------------------------------------------------------------- 控制核心
// Diagnostic only. 65535 = no sample since reset, 65534 = saturated age.
static inline uint16_t escAgeMs(uint32_t now, uint32_t last) {
  if (last == 0u) return 65535u;
  const uint32_t dt = now - last;
  return dt >= 65534u ? 65534u : (uint16_t)dt;
}
struct BBRec { uint32_t ms, logTick; int16_t thr, roll, pitch, gr, gp, gy, spR, spP, oR, oP, o1, o2, o3, o4, itR, itP, stR, stP, stY, oY, az, yaw, spY, itY, rangeMm, dx, dy, baroMm, altEst, px, py, terrOff, fq;
  uint16_t vb, cmd, age, seq, rpm[4], rangeSeq, flowSeq, dtUs, flags, escAge[4];
  uint16_t flight;
  int16_t chirpR, chirpP;   // v12.25: chirp actually added to the tilt target this tick (centi-deg); 0 when not injecting
  uint16_t identInfo;       // v12.25: bits0-1 identState, bits2-5 abort/completion reason, bit6 done
  uint32_t imuUs,flowUs;
  int16_t raw[6];
  uint16_t rawStatus;
  int16_t filtA[3],filtG[3],flowIn[2],flowOut[2];
};
#include "bb164.h"
#include <atomic>
static QueueHandle_t bbQ;
static SemaphoreHandle_t bbLock;
static Ring164 ring164;
static std::atomic<uint32_t> attempts164{0}, lost164{0}, pending164{0}, peak164{0}, cost164{0};
static std::atomic<int> bbCount{0};
static bool bbReady=false;
static void pack164(void*){
  BBRec row;
  for(;;){
    if(xQueueReceive(bbQ,&row,portMAX_DELAY)!=pdTRUE)continue;
    xSemaphoreTake(bbLock,portMAX_DELAY);
    ring164.append(row);
    bbCount.store(ring164.count);
    xSemaphoreGive(bbLock);
    pending164.fetch_sub(1);
  }
}
static volatile uint32_t bbReason = 0, bbSeq = 0, bbFlights = 0;
static volatile uint8_t stopSource=0,bbStopSource=0;
static volatile uint32_t bbStopAt=0,bbStopAge=0;
static volatile uint16_t bbCurFlight = 0;
static volatile bool bbFrozen = true;
static int g_iThr = 490;
static int g_vcomp = 1;
static float g_angI = 0.0f;   // 角度积分（°/s 每 °·s），只在空中积，地上清零      // 电压补偿开关
static int dirPending=-1;
static float g_oY = 0;   // 输出油门低于这个（‰）时不积分：还在地上时积分会越攒越歪，一离地就猛地一歪
static volatile int g_lowBatSt = 0, g_autoLandSt = 0;   // v12.7: telemetry flags for console banner (low-battery cap / auto low-voltage landing)
static bool autoLowLand = false;   // v12.7: latched when loaded vb < 3.30 V for 2 s in flight -> open-loop L ramp, then disarm(F_BATT)
static uint32_t autoLowMs = 0;
static float spYSlew = 0.0f;       // v12.7: yaw rate setpoint slew limiter
static Params bbParams;
static int bbIThr;
static float bbYi, bbAngI;
static void bbStart() {
  bbParams = P; bbIThr = g_iThr; bbYi = g_yi; bbAngI = g_angI;
  // v12.1: multi-flight blackbox - never wipe the ring on arm; every row is tagged with a flight number (ring shared)
  bbFlights++; bbCurFlight = (uint16_t)(bbFlights & 0xFFFFu);
  bbReason = 0; bbStopSource=0; bbStopAt=bbStopAge=0; bbFrozen = false;
}

static void resetFlowHistory(){
  release={};
  station={};
  hoverR.seeded=hoverP.seeded=false;
  flowVxF=flowVyF=velWx=velWy=flowAx=flowAy=0;
  flowBiasWx=flowBiasWy=0; flowBiasSince=0;
  sampleConf169=posConf=0;
  g_posActive=false;
}
static void resetNavigation(){
  motion={};
  leadX=leadY=0;
  hoverR={};hoverP={};
  portENTER_CRITICAL(&g_visMux);
  g_vis.reanchorReq=true;
  portEXIT_CRITICAL(&g_visMux);
  resetFlowHistory();
  hKfReset();
  posEstX=posEstY=posRefX=posRefY=0;
  // v12.40-rc30-hover: seed posInt with learned session hover CG trim so takeoff doesn't lurch 13cm in first 3s
  posIntR=savedTrimR; posIntP=savedTrimP;
  flowTrimR=flowTrimP=0;
  terrOffMm=0;
  g_rthActive=false; g_rthArriveMs=0;
}

static void disarm(uint32_t fault) {
  lease=0; armChallenge=esp_random()|1u;
  g_stkRoll=0; g_stkPitch=0; g_stkYaw=0;
  slewThr=angleItR=angleItP=0; tiltMs=yawMs=0; mixLimited=false;
  for(int i=0;i<4;i++) stallAt[i]=0;
  for(int i=0;i<4;i++) g_jogPm[i]=0;
  if (g_armed && !bbFrozen) {
    bbStopAt=millis();bbStopAge=bbStopAt-g_lastStick;
    bbStopSource=stopPending ? stopSource : (ground10.locked ? 7 : (fault ? 8 : 9));
    bbReason=fault;bbSeq++;bbFrozen=true;
  }
  g_armed = false;
  linkStage=0;
  ident168=Id170{};  // v12.29: request (g_identEn) persists across disarm so a re-arm retries; cleared by reboot or ident=0
  resetNavigation();
  g_altActive=softLanding=softLandPrev=altKfReady=touchOk=false;
  altInt=altZInt=altRefV=landThr=touchProb=mahIR=mahIP=0;
  touchNearMs=g_thrOutPrev=0;
  g_mode = M_IDLE;
  g_thr = 0;
  g_spin = 0;
  g_fault |= fault;
  armRamp = 0;
  pidR.reset(0); pidP.reset(0); pidY.reset(0);
  motorsOff();
}

// 保守的台架候选阈值。拒绝异常窗口，全部合格后一次性提交。
static bool calibBias(uint32_t ms, uint32_t settleMs) {
  delay(settleMs);
  float sum[3]={}, lo[6]={}, hi[6]={};
  int n=0;
  const uint32_t start=millis();
  while (millis()-start < ms) {
    float a[3],g[3];
    if (!imuRead(a,g,nullptr,nullptr)) return false;
    float norm2=0;
    for (int i=0;i<3;i++) norm2+=a[i]*a[i];
    if (!(norm2>=0.9025f && norm2<=1.1025f)) return false;
    for (int i=0;i<6;i++) {
      const float x=i<3 ? g[i] : a[i-3];
      if (!isfinite(x)) return false;
      if (!n) lo[i]=hi[i]=x;
      lo[i]=fminf(lo[i],x); hi[i]=fmaxf(hi[i],x);
      if (hi[i]-lo[i] > (i<3 ? 2.0f : 0.05f)) return false;
      if (i<3) {
        if (fabsf(x)>5.0f) return false;
        sum[i]+=x;
      }
    }
    n++;
    delay(3);
  }
  if (n<100 || g_armed || g_mode!=M_IDLE) return false;
  for (int i=0;i<3;i++) gb[i]=sum[i]/n;
  g_zeroMs=millis();
  return true;
}

static volatile uint32_t lastUnsteadyMs=0, lastGoodImuMs=0;
static bool retryBootZero=false;
static uint32_t quietSince=0;
static bool stationaryRates(float r, float p, float y) {
  return fabsf(r)<2.0f && fabsf(p)<2.0f && fabsf(y)<2.0f;
}
static bool gyroReady(uint32_t now) {
  return imuOK && !zeroReq && now-lastGoodImuMs<50 && now-lastUnsteadyMs>=1000 &&
         stationaryRates(g_gr,g_gp,g_gy);
}
// ---------------------------------------------------------------- v12.8 altitude / terrain KF (5 states)
// x = [z_world, vz, aB, bB, t]  (mm, mm/s, mm/s^2, mm, mm = surface height under vehicle)
// Continuous innovation-driven weights only - no hard thresholds:
//   baro : y = z - tau*vz + bB + ff(thr),  ff = 0.536*thr^2/1000 (prop-wash suction), Huber-quadratic robust weight
//   ToF  : y = z - t, Huber-quadratic robust weight; terrain evidence = normalized ToF innovation
//          gated (continuously) by barometer consistency and accelerometer-bias certainty, smoothed,
//          then raises the process noise of t so the residual is routed into terrain instead of z.
//   The terrain state t persists over an obstacle and is re-absorbed when ToF returns to the floor.
struct AltKF { float x[5]; float P[25]; float ev; float db; bool haveDb; };
static AltKF altKf;
static const float KF_FF = 0.536f, KF_TAU = 0.10f;
static void altKfUpdate(const float H[5], float inn, float R){
  float *x=altKf.x, *P=altKf.P;
  float PH[5];
  for(int i=0;i<5;i++){ float s=0; for(int k=0;k<5;k++) s+=P[i*5+k]*H[k]; PH[i]=s; }
  float S=R; for(int k=0;k<5;k++) S+=H[k]*PH[k];
  if(!(S>1e-6f)) return;
  for(int i=0;i<5;i++) x[i]+=PH[i]*inn/S;
  for(int i=0;i<5;i++) for(int j=0;j<5;j++) P[i*5+j]-=PH[i]*PH[j]/S;
  for(int i=0;i<5;i++) for(int j=i+1;j<5;j++){ float m=0.5f*(P[i*5+j]+P[j*5+i]); P[i*5+j]=m; P[j*5+i]=m; }
  // v12.8 float32 guardrails (long 30-min hover, ~0.9M control ticks): covariance diagonal floor + wide physical clamps
  for(int i=0;i<5;i++){ if(P[i*5+i]<1e-3f) P[i*5+i]=1e-3f; }
  x[1]=constrain(x[1],-2500.0f,2500.0f);   // vz mm/s
  x[2]=constrain(x[2],-2500.0f,2500.0f);   // aB mm/s^2
  x[3]=constrain(x[3],-1500.0f,1500.0f);   // bB mm
}
static void altKfReset(float tofMm, float baroMm, int thr){
  const float ff=KF_FF*(float)thr*(float)thr/1000.0f;
  float bb=(baroMm>-9998.0f)?(baroMm-ff-tofMm):0.0f;
  bb=constrain(bb,-800.0f,800.0f);
  altKf.x[0]=tofMm; altKf.x[1]=0; altKf.x[2]=0; altKf.x[3]=bb; altKf.x[4]=0;
  for(int i=0;i<25;i++) altKf.P[i]=0;
  altKf.P[0]=50.0f; altKf.P[6]=200.0f; altKf.P[12]=4000.0f; altKf.P[18]=2500.0f; altKf.P[24]=1.0f;
  altKf.ev=0; altKf.db=0; altKf.haveDb=false;
  altFiltMm=tofMm; vzMmS=0; terrOffMm=0; altAzBias=0;
}
static void altKfPredict(float azw, float dt){
  float *x=altKf.x, *P=altKf.P;
  const float a=azw-x[2];
  x[0]+=x[1]*dt+0.5f*a*dt*dt;
  x[1]+=a*dt;
  if(x[0]<0.0f) x[0]=0.0f;
  x[1]=constrain(x[1],-2500.0f,2500.0f); x[2]=constrain(x[2],-2500.0f,2500.0f); x[3]=constrain(x[3],-1500.0f,1500.0f);
  float F[25], FP[25], Pn[25];
  for(int i=0;i<25;i++){ F[i]=0; }
  for(int i=0;i<5;i++) F[i*5+i]=1;
  F[1]=dt; F[2]=-0.5f*dt*dt; F[7]=-dt;
  for(int i=0;i<5;i++) for(int j=0;j<5;j++){ float s=0; for(int k=0;k<5;k++) s+=F[i*5+k]*P[k*5+j]; FP[i*5+j]=s; }
  for(int i=0;i<5;i++) for(int j=0;j<5;j++){ float s=0; for(int k=0;k<5;k++) s+=FP[i*5+k]*F[j*5+k]; Pn[i*5+j]=s; }
  Pn[0]+=200.0f*200.0f*dt*dt*dt*dt*0.25f;
  Pn[1]+=200.0f*200.0f*dt*dt*dt*0.5f; Pn[5]=Pn[1];
  Pn[6]+=200.0f*200.0f*dt*dt;
  Pn[12]+=100.0f*dt; Pn[18]+=100.0f*dt; Pn[24]+=0.2f*dt;
  for(int i=0;i<25;i++) P[i]=Pn[i];
}
static void altKfBaroUpdate(float baroMm, int thr, uint32_t nowMs){
  (void)nowMs;
  const float y=baroMm-KF_FF*(float)thr*(float)thr/1000.0f;
  const float H[5]={1.0f,-KF_TAU,0.0f,1.0f,0.0f};      // delayed measurement model: y = z - tau*vz + bB
  const float pred=altKf.x[0]-KF_TAU*altKf.x[1]+altKf.x[3];
  const float inn=y-pred;
  float PH[5]; for(int i=0;i<5;i++){ float s=0; for(int k=0;k<5;k++) s+=altKf.P[i*5+k]*H[k]; PH[i]=s; }
  float S=85.0f*85.0f; for(int k=0;k<5;k++) S+=H[k]*PH[k];
  altKf.db=fabsf(inn)/sqrtf(fmaxf(S,1e-6f)); altKf.haveDb=true;
  const float R=85.0f*85.0f*(1.0f+(inn/250.0f)*(inn/250.0f));
  altKfUpdate(H,inn,R);
}
static void altKfTofUpdate(float tofMmH, uint32_t nowMs){
  (void)nowMs;
  const float H[5]={1.0f,0.0f,0.0f,0.0f,-1.0f};
  float inn=tofMmH-(altKf.x[0]-altKf.x[4]);
  // v12.40-rc28-hover: absorb real >75mm obstacle steps, gently decay terrOff when steady so altEst stays true
  if (g_altActive && fabsf(inn) > 75.0f && fabsf(altKf.x[1]) < 280.0f) {
    altKf.x[4] = constrain(altKf.x[4] - inn, -900.0f, 900.0f);
    altKf.P[24] = fmaxf(altKf.P[24], 400.0f);
    inn = tofMmH - (altKf.x[0] - altKf.x[4]);
  } else if (fabsf(inn) < 30.0f) {
    altKf.x[4] *= 0.992f;
  }
  float PH[5]; for(int i=0;i<5;i++){ float s=0; for(int k=0;k<5;k++) s+=altKf.P[i*5+k]*H[k]; PH[i]=s; }
  float S=100.0f; for(int k=0;k<5;k++) S+=H[k]*PH[k];
  const float dtn=fabsf(inn)/sqrtf(fmaxf(S,1e-6f));
  const float cB=altKf.haveDb?(1.0f/(1.0f+(altKf.db/1.5f)*(altKf.db/1.5f))):1.0f;
  const float d2=dtn*dtn, d4=d2*d2, kdt2=2.5f*2.5f, kd4=kdt2*kdt2;
  const float gT=d4/(d4+kd4);
  const float gA=400.0f/(altKf.P[12]+400.0f);
  altKf.ev+=0.35f*(inn*cB*gT*gA-altKf.ev);
  const float e2=altKf.ev*altKf.ev, e4=e2*e2, s4=40.0f*40.0f*40.0f*40.0f;
  const float w=e4/(e4+s4);
  altKf.P[24]+=5.0e4f*w*0.04f;
  const float R=100.0f*(1.0f+(inn/150.0f)*(inn/150.0f));
  altKfUpdate(H,inn,R);
  altKf.x[4]=constrain(altKf.x[4],-900.0f,900.0f);
}

#define DIAG_STAGE(n) do { if (g_diagStage == 0 && esp_timer_get_time() - g_csT0 > 4000) { g_diagStage = (uint8_t)(n); g_longStage = (uint8_t)(n); g_longCnt++; } } while (0)
// ---------------------------------------------------------------- v12.11 horizontal velocity KF (world frame)
// Two independent 2-state filters (X and Y): [v_w, a_bias_w]  (m/s, m/s^2). Same family as the altitude KF.
//   500 Hz prediction: world-frame horizontal acceleration implied by the thrust tilt
//       aBodyX = +g*sin(roll), aBodyY = +g*sin(pitch)  (rotated by yawRel to world), minus the online bias a_bias_w
//   50 Hz flow update: the gyro-compensated optical-flow velocity of the CURRENT sample (NO 4.5 Hz low-pass in the
//       measurement path), with noise R adapted by the continuous position confidence posConf + quadratic Huber.
//   a_bias_w (clamped +-1.5 m/s^2) absorbs model error inside the velocity estimator ONLY - it is NOT fed back to
//   the tilt target (v12.11 did so and turned into unit positive feedback). Steady trim is the negative-feedback
//   posInt integrator of the velocity error (v12.12, gain 5.5).
struct HVelKF { float v[2]; float b[2]; float Pv[2]; float Pvb[2]; float Pbb[2]; bool ready; };
static HVelKF hKf;
static float hVelX = 0.0f, hVelY = 0.0f;   // KF velocity estimate used by the position loop
static void hKfReset(){
  for (int k = 0; k < 2; k++) { hKf.v[k] = 0.0f; hKf.b[k] = 0.0f; hKf.Pv[k] = 0.09f; hKf.Pvb[k] = 0.0f; hKf.Pbb[k] = 0.25f; }
  hKf.ready = false; hVelX = 0.0f; hVelY = 0.0f;
}
static void hKfPredict(float aWx, float aWy, float dt){
  const float a[2] = {aWx, aWy};
  for (int k = 0; k < 2; k++) {
    hKf.v[k] += (a[k] - hKf.b[k]) * dt;
    const float pv = hKf.Pv[k], pvb = hKf.Pvb[k], pb = hKf.Pbb[k];
    // F = [[1,-dt],[0,1]] -> P' = F P F^T + Q
    hKf.Pv[k]  = pv - 2.0f*dt*pvb + dt*dt*pb + 0.35f*0.35f*dt;
    hKf.Pvb[k] = pvb - dt*pb;
    hKf.Pbb[k] = pb + 0.08f*0.08f*dt;
    if (hKf.Pv[k] < 1e-6f) hKf.Pv[k] = 1e-6f;
    if (hKf.Pbb[k] < 1e-6f) hKf.Pbb[k] = 1e-6f;
    hKf.v[k] = constrain(hKf.v[k], -3.0f, 3.0f);
    hKf.b[k] = constrain(hKf.b[k], -1.5f, 1.5f);
  }
  hKf.ready = true;
}
static void hKfUpdateAxis(int k, float meas, float R,float weight){
  const float inn = meas - hKf.v[k];
  const float Rh = R * (1.0f + (inn / 0.30f) * (inn / 0.30f));   // quadratic Huber on the innovation (0.30 m/s)
  const float S = Rh + weight*hKf.Pv[k]; if (!(S > 1e-9f)) return;
  const float K0 = weight*hKf.Pv[k] / S, K1 = weight*hKf.Pvb[k] / S;
  hKf.v[k] += K0 * inn; hKf.b[k] += K1 * inn;
  const float pv = hKf.Pv[k], pvb = hKf.Pvb[k], pb = hKf.Pbb[k];
  hKf.Pv[k]  = pv - K0 * pv; if (hKf.Pv[k]  < 1e-6f) hKf.Pv[k]  = 1e-6f;
  hKf.Pvb[k] = pvb - K0 * pvb;
  hKf.Pbb[k] = pb - K1 * pvb; if (hKf.Pbb[k] < 1e-6f) hKf.Pbb[k] = 1e-6f;
  hKf.v[k] = constrain(hKf.v[k], -3.0f, 3.0f);
  hKf.b[k] = constrain(hKf.b[k], -1.5f, 1.5f);
}

static void controlStep(float dt) {
  g_csT0 = esp_timer_get_time(); g_diagStage = 0;
  float a[3], gr[3];
  int16_t imuRaw[6];
  uint32_t imuReadUs;
  const bool ok = imuRead(a, gr,imuRaw,&imuReadUs);
  DIAG_STAGE(1);
  if (!ok) {
    i2cFail++; missedSamples++;
    const uint32_t now=millis();
    lastUnsteadyMs=now; quietSince=0;
    if (missedSamples>=3 || now-lastGoodImuMs>=8) {
      imuOK=false; attSeeded=false; retryBootZero=imuPresent;
      if (g_armed || g_mode!=M_IDLE || g_jogPm[0] || g_jogPm[1] || g_jogPm[2] || g_jogPm[3])
        disarm(F_IMU);
      else { g_fault|=F_IMU; motorsOff(); }
    }
    return;  // Never integrate stale measurements or feed a stale control frame.
  }
  else {
    missedSamples=0;
    static Imu11 conditioned[3];
    for(int i=0;i<3;i++){
      conditioned[i].step(a[i],gr[i],dt);
      fa[i]=conditioned[i].a;fg[i]=conditioned[i].g;
    }
    g_ax = fa[0]; g_ay = fa[1]; g_az = fa[2];

    // 陀螺去零偏
    const float rc = cosf(g_rot / R2D), rs = sinf(g_rot / R2D);
    const float gx0 = fg[0] - gb[0], gy0 = fg[1] - gb[1];
    const float gx = gx0 * rc - gy0 * rs;
    const float gy = gx0 * rs + gy0 * rc;
    const float fax = fa[0] * rc - fa[1] * rs;
    const float fay = fa[0] * rs + fa[1] * rc;
    const float gz = fg[2] - gb[2];

    // 轴映射到机体（sg 同时作用于角度和速率，二者始终自洽）
    const float br = (float)P.sgR * gx;     // 右滚速率为正
    const float bp = (float)P.sgP * gy;     // 抬头速率为正
    const float by = (float)P.sgY * gz;     // 机头右转为正
    g_gr = br; g_gp = bp; g_gy = by;

    // 加计倾角（减掉水平归零的 trim）
    const float amag = sqrtf(fa[0] * fa[0] + fa[1] * fa[1] + fa[2] * fa[2]);
    float rollA  = (float)P.sgR * atan2f(fay, fa[2]) * R2D - P.trimR;
    float pitchA = (float)P.sgP * atan2f(-fax, sqrtf(fay * fay + fa[2] * fa[2])) * R2D - P.trimP;

    if (!attSeeded && amag > 0.4f) {
      rollF = rollA; pitchF = pitchA; kR.seed(rollA); kP.seed(pitchA); attSeeded = true;
    } else {
      // 卡尔曼融合：地上加计可信（R 小）；空中加计主要感到推力、量不准倾斜（R 大 100 倍）；
      // 加速度模长偏离 1 g 太多（碰撞、急加速）时几乎不信加计
      float R = 0.03f;   // v12.10: only used by the unarmed/ground Kalman branch (armed always uses Mahony + gAcc)
      if (fabsf(amag - 1.0f) > 0.15f) R = 30.0f;
      // Transform body rates to Euler angle rates while the aircraft is near level.
      const float phi=rollF/R2D, theta=constrain(pitchF,-70.f,70.f)/R2D;
      const float sr=sinf(phi), cr=cosf(phi);
      const float dotR=br + (bp*sr + by*cr)*tanf(theta);
      const float dotP=bp*cr - by*sr;
      if (amag<0.4f || amag>1.8f) R=1.e8f;
      if (g_armed) {
        // v12.9 Mahony PI attitude filter: the old hard gate (|a|-1g<0.08 && flow-accel<0.40) is replaced by a
        // CONTINUOUS gravity-confidence weight gAcc (quartic roll-off, 1 when quiet, ->0 during maneuvers):
        //   gAcc = 1 / (1 + dA^4 + (aFlow/0.40)^4),  dA = max(0, | |a|-1g | - 0.02) / 0.06
        // Kp (0.30/s) and the gyro-bias integral Ki (0.08/s) are both scaled by gAcc; the learned integral
        // mahIR/mahIP is ALWAYS applied. Same physics as v12.5, no threshold cliff.
        float eR = rollA - rollF; while (eR > 180.0f) eR -= 360.0f; while (eR < -180.0f) eR += 360.0f;
        float eP = pitchA - pitchF;
        const float aFlowMag = sqrtf(flowAx * flowAx + flowAy * flowAy);
        const float dA = fmaxf(0.0f, fabsf(amag - 1.0f) - 0.02f) / 0.06f;
        const float qA = dA*dA*dA*dA, qF = (aFlowMag/0.40f)*(aFlowMag/0.40f)*(aFlowMag/0.40f)*(aFlowMag/0.40f);
        const float gAcc = 1.0f / (1.0f + qA + qF);
        float corrR = mahIR, corrP = mahIP;
        eR = constrain(eR, -30.0f, 30.0f); eP = constrain(eP, -30.0f, 30.0f);
        corrR += 0.30f * gAcc * eR;
        corrP += 0.30f * gAcc * eP;
        mahIR = constrain(mahIR + 0.08f * gAcc * eR * dt, -1.5f, 1.5f);
        mahIP = constrain(mahIP + 0.08f * gAcc * eP * dt, -1.5f, 1.5f);
        rollF += (dotR + corrR) * dt;
        pitchF += (dotP + corrP) * dt;
        kR.seed(rollF); kP.seed(pitchF);
      } else {
        mahIR = 0.0f; mahIP = 0.0f;
        rollF  = kR.step(rollA,  dotR, dt, R);
        pitchF = kP.step(pitchA, dotP, dt, R);
      }
    }
    DIAG_STAGE(2);
    // 偏航补偿：地上、没解锁、机身静止时，慢慢更新陀螺零偏（三轴），减少偏航角漂移
    if (imuOK && !g_armed && g_mode == M_IDLE && fabsf(gx0) < 2.0f && fabsf(gy0) < 2.0f && fabsf(gz) < 2.0f && fabsf(amag - 1.0f) < 0.05f) {
      for (int i = 0; i < 3; i++) gb[i] += 0.002f * ((fg[i]) - gb[i]);
    }
    yawF += (bp*sinf(rollF/R2D)+by*cosf(rollF/R2D))*
        dt/cosf(constrain(pitchF,-70.f,70.f)/R2D);
    if (yawF >  180.0f) yawF -= 360.0f;
    if (yawF < -180.0f) yawF += 360.0f;

    g_roll = rollF; g_pitch = pitchF; g_yaw = yawF;
  }

  // ---- 零偏标定（控制任务里做，避免 I2C 跨任务竞争）----
  const uint32_t sampleMs=millis();
  if (!ok || !imuOK || zeroReq || sampleMs-lastGoodImuMs>=50 || !stationaryRates(g_gr,g_gp,g_gy))
    lastUnsteadyMs=sampleMs;
  if (retryBootZero && !imuOK) {
    if (!ok || sampleMs-lastGoodImuMs>=50 || g_armed || g_mode!=M_IDLE ||
        g_thr || g_spin || (g_fault&~F_IMU) || g_dshotHold ||
        !(fabsf(gr[0])<=5 && fabsf(gr[1])<=5 && fabsf(gr[2])<=5))
      quietSince=0;
    else if (!quietSince) quietSince=sampleMs;
    else if (sampleMs-quietSince>=1200) {
      quietSince=0;
      zeroReq=true;
    }
  }
  if (ok) lastGoodImuMs=sampleMs;
  if (zeroReq) {
    zeroReq = false;
    if (!g_armed && g_mode != M_SPIN) {
      imuOK=false; calibrating=true; ++calTries;
      if (imuPresent && calibBias(1000, 250)) {
        retryBootZero=false;
        attSeeded=false; g_fault&=~F_IMU;
        for(int i=0;i<3;i++){fg[i]=gb[i]; fa[i]=0;}
        yawF=0;
        lastUnsteadyMs=millis(); lastGoodImuMs=lastUnsteadyMs;
        imuOK = true;
        Serial.printf("#ACK,ZERO,%.2f,%.2f,%.2f\n", gb[0], gb[1], gb[2]);
      }
      else { imuOK=false; retryBootZero=imuPresent; Serial.println("#ERR,ZERO_FAIL,样本不稳定或超出范围"); }
      calibrating=false;
    } else Serial.println("#ERR,ARMED");
  }

  // ---- 水平归零（把当前姿态当作 0°，补机架/传感器安装倾角）----
  if (levelReq) {
    levelReq = false;
    if (g_armed || g_mode == M_SPIN) { Serial.println("#ERR,ARMED"); }
    else {
      P.trimR += rollF;
      P.trimP += pitchF;
      rollF = 0; pitchF = 0; attSeeded = true;
      kR.seed(0); kP.seed(0);
      pidR.reset(0); pidP.reset(0);
      Serial.printf("#ACK,LEVEL,trimR=%.2f,trimP=%.2f\n", (double)P.trimR, (double)P.trimP);
    }
  }

  // ---- 运行模式判定 ----
  const uint32_t nowMs = millis();

  // v12.9: arming request coming from the HTTP task is executed HERE on the control task only, so core 0 never
  // writes the multi-variable flight state while the 500 Hz loop is reading it (cross-core race fix).
  if (armReq) {
    const uint32_t nl = armReqLease;
    // v12.9: armReq is cleared LAST (after armDoneLease is published) so the HTTP task waiting on
    // `while (armReq...)` can never wake up before the reset + ack are complete (KingKing review).
    if (!g_armed && !stopPending && imuOK && !calibrating && !otaOpen && flowVerified() && takeoffRangeReady(nowMs) && (uint32_t)(nowMs - armReqMs) < ARM_REQ_TIMEOUT_MS) {
      escQuiet=false; escWaking=false; idleStart=0;
      g_thr=0; g_stkRoll=0; g_stkPitch=0; g_stkYaw=0;
      g_fault=0; armRamp=0; slewThr=0;
      launch12=Launch12{};
      pilotLink=PilotLink12{};
      linkStage=0;
      angleItR=angleItP=0; tiltMs=yawMs=0; mixLimited=false;
      altFiltMm=0; vzMmS=0; altInt=0; altThrSlew=0; altAzBias=0; altZInt=0; altRefZ=0; altRefV=0; altKfReady=false; touchOk=false; touchProb=0.0f; g_thrOutPrev=0;
      baroZeroPa=baroPa; baroAltMm=0;
      resetNavigation();
      softLandPrev=g_altActive=false; landThr=0; touchNearMs=0; mahIR=mahIP=0;
      stkRollF=stkPitchF=stkYawF=0;
      yawF=yawHoldDeg=0;g_yaw=0;
      pidR.reset(g_gr); pidP.reset(g_gp); pidY.reset(g_gy);
      bbStart();
      g_lastStick=nowMs; g_armMs=nowMs; lastSeq=0; lease=nl;
      ident168=Id170{};
      g_mode=M_FLY; g_armed=true;
      armDoneLease=nl;
    }
    armReq = false;   // published last: reset + lease + armDoneLease all visible before HTTP wakes up
  }

  // The HTTP task may have just timestamped a frame after nowMs was sampled.
  const int32_t signedAge=(int32_t)(nowMs-g_lastStick);
  const int32_t linkAge = g_armed && signedAge>0 ? signedAge : 0;
  if (stopPending || g_armed || g_mode != M_IDLE || otaOpen) { g_bumpCh = -1; g_bumpThr = 0; }
  if (!g_armed && g_mode == M_IDLE && !otaOpen && !stopPending && g_bumpCh >= 0) {
    if ((int32_t)(g_bumpUntil - nowMs) > 0) {
      escQuiet = false; escWaking = false; idleStart = 0;
      int bo[4] = {0, 0, 0, 0};
      if ((int32_t)(nowMs - g_bumpStart) >= 0) {
        int t = g_bumpThr; if (t < 80) t = 80; if (t > 260) t = 260;
        bo[g_bumpCh] = t;
      }
      writeMotors(bo);
      return;
    }
    g_bumpCh = -1; g_bumpThr = 0;
  }
  if (!g_armed || g_mode!=M_FLY || !lease || stopPending) { motorsOff(); return; }

  // 姿态保护
  const float tilt = sqrtf(rollF * rollF + pitchF * pitchF);
  if (!imuOK || !attSeeded || !isfinite(tilt) || !isfinite(g_gr) || !isfinite(g_gp) || !isfinite(g_gy)) {
    disarm(F_IMU); return;
  }
  if (tilt>38.0f) {
    if (!tiltMs) tiltMs=nowMs;
    if (tilt>60 || nowMs-tiltMs>120) { disarm(F_TILT); return; }
  } else tiltMs=0;
  if (fabsf(g_gy)>360.0f) {   // v12.6: 230deg/s*160ms -> 360deg/s*300ms (kicks/impact must not disarm mid-air; gyro range +-512dps)
    if (!yawMs) yawMs=nowMs;
    if (nowMs-yawMs>300) { disarm(F_YAW); return; }
  } else yawMs=0;
  if (vbatMv<=1000 || (int32_t)(nowMs-batteryAt)>1000) { disarm(F_BATT); return; }
  // v10.4: Cleanly reset flight integrators when on ground (requested<100) + 650ms ESC spin-up grace on re-takeoff
  static uint32_t takeoffGraceUntil = 0;
  static int prevReq = 0;
  if (g_thr < 100) {
    ground10=Contact10{};
    if (prevReq >= 100) {
      // v12.10 (极简/鲁棒): landing only resets NAVIGATION references (height/position/terrain), which belong to one
      // flight; it no longer wipes the attitude rate integrators, the angle integrator or the learned gyro bias
      // (mahIR/mahIP) - those are the CG/offset trim that v12.9 made persistent for the whole armed session.
      altInt=altZInt=altAzBias=altRefV=0;
      resetNavigation();
      yawHoldDeg = g_yaw;
      slewThr = 0; armRamp = 0;
      for (int i = 0; i < 4; i++) stallAt[i] = 0;
    }
  } else if (prevReq < 100 && g_thr >= 100) {
    takeoffGraceUntil = nowMs + 650;
    for (int i = 0; i < 4; i++) stallAt[i] = 0;
  }
  prevReq = g_thr;

  // Require corroboration by fresh ESC replies before declaring a stopped rotor (skip during 650ms spin-up grace).
  if ((int32_t)(nowMs - takeoffGraceUntil) >= 0) {
    for(int i=0;i<4;i++){
      if(g_out[i]>=230 && g_rpm[i]==0 && (int32_t)(nowMs-lastEscAt[i])<40) {
        if(!stallAt[i]) {stallAt[i]=nowMs; stallGood[i]=g_tlmOk[i];}
        if(nowMs-stallAt[i]>=180 && g_tlmOk[i]-stallGood[i]>=8){disarm(F_ESC);return;}
      } else stallAt[i]=0;
    }
  } else {
    for (int i = 0; i < 4; i++) stallAt[i] = 0;
  }

  static uint32_t lowMs = 0, critMs = 0, lastArm = 0; static bool lowBat = false; static int lowCap = 0; static float thrAvg = 0;
  if (g_armMs != lastArm) { ground10=Contact10{}; lastArm = g_armMs; lowMs = critMs = 0; lowBat = false; thrAvg = 0; autoLowMs = 0; autoLowLand = false; spYSlew = 0.0f; }   // 每次解锁清零
  if (vbatMv > 1000 && vbatMv < 2650) { if (!critMs) critMs = nowMs; if (nowMs - critMs > 500) { disarm(F_BATT); return; } } else critMs = 0;   // v12.40-rc31-hover: hard under-voltage floor 2.65 V (2.7 V usable)
  if (vbatMv > 1000 && vbatMv < 2800) {   // v12.40-rc31-hover: loaded low-battery cap 2.80 V
    if (!lowMs) lowMs = nowMs;
    if (!lowBat && nowMs - lowMs > 2000) { lowBat = true; lowCap = (int)(thrAvg * 0.94f); g_fault |= F_BATT; Serial.println("#WARN,LOWBAT"); }
  } else lowMs = 0;
  // v12.40-rc31-hover: auto low-voltage landing lowered to 2.75 V for 2 s
  if (g_autoLandEn && g_armed && g_mode == M_FLY && g_thr >= 420 && vbatMv > 1000 && vbatMv < 2750) {
    if (!autoLowMs) autoLowMs = nowMs;
    if (!autoLowLand && (uint32_t)(nowMs - autoLowMs) >= 2000u) { autoLowLand = true; Serial.println("#WARN,AUTOLAND"); }
  } else if (!autoLowLand) autoLowMs = 0;
  // Preserve test3's descent when the low-voltage throttle limiter has latched.
  if (lowBat && g_autoLandEn && g_armed && g_mode==M_FLY && g_altActive && g_thr>=420)
    autoLowLand=true;
  g_lowBatSt = lowBat ? 1 : 0;
  g_autoLandSt = autoLowLand ? 1 : 0;

  DIAG_STAGE(3);
  // ---- v12.8: 5-state continuous KF altitude/terrain observer (IMU + barometer + ToF) ----
  const int cmdRaw = g_thr;
  const Range12 rangeFrame=readRange();
  const uint32_t tofSeq=rangeFrame.seq,tofAt=rangeFrame.at;
  const uint32_t rangeNow=millis();
  const bool centered=fabsf(g_stkRoll)<.01f && fabsf(g_stkPitch)<.01f && fabsf(g_stkYaw)<.01f;
  const bool navOk=g_posHold && g_posActive && rangeFrame.value(rangeNow)>0 &&
                   rangeNow-tofAt<=100u && flowVerified();
  const int requested=pilotLink.command(cmdRaw,linkAge,g_altHold,g_altActive,
    nowMs,lastSeq,centered,navOk,lowBat || autoLowLand);
  const float linkConf=pilotLink.authority(linkAge);
  linkStage=pilotLink.landing ? 1+pilotLink.reason : (pilotLink.holding ? 1 : 0);
  if(!cmdRaw && linkAge>=2500){disarm(F_LINK);return;}
  if(pilotLink.landing)g_fault|=F_LINK;
  slewThr=fminf((float)requested, slewThr+dt*480.f);
  int thr = requested<=0 ? 0 : P.idle + (int)(slewThr * (float)(P.mthr - P.idle) / 1000.0f);
  if(!cmdRaw)launch12=Launch12{};
  if(g_altHold && cmdRaw && !launch12.started){
    // Recheck the ground at the first powered command, even after a long
    // zero-throttle wait. A land command on the ground must not start motors.
    if(requested<420 || !hasRanger || !gyroReady(rangeNow) ||
       !launch12.begin(rangeFrame,rangeNow)){
      disarm(requested<420 ? 0 : F_LAUNCH);return;
    }
    if(launch12.relative)altKfReady=false;
  }
  launch12.observe(rangeFrame,rangeNow,altFiltMm,vzMmS);
  if(launch12.bridging && (requested<420 || lowBat || autoLowLand))
    launch12.aborting=true;
  const int rngNow = launch12.bridging ? -1 : rangeFrame.value(rangeNow);
  const float rCos = cosf(constrain(rollF,-35.f,35.f)/R2D) * cosf(constrain(pitchF,-35.f,35.f)/R2D);
  const float azWorld = (g_az * fmaxf(0.75f, rCos) - 1.0f) * 9810.0f;
  const float yawRel = g_yaw;   // heading relative to takeoff heading
  const float yawRad = yawRel * 0.017453292f;
  const float cyaw = cosf(yawRad), syaw = sinf(yawRad);
  // v12.11: horizontal acceleration implied by the thrust tilt (+roll -> +x, +pitch -> +y in body frame), rotated to world
  const float aBxG = 9.81f * sinf(constrain(rollF, -30.0f, 30.0f) / R2D);
  const float aByG = 9.81f * sinf(constrain(pitchF, -30.0f, 30.0f) / R2D);
  const float aWxW = aBxG * cyaw - aByG * syaw;
  const float aWyW = aBxG * syaw + aByG * cyaw;
  // v12.17: while disarmed the altitude estimator is idle (shows 0); after landing with ToF invalid (tof=-1) the
  // KF used to drift to 270-410 mm on the baro touchdown transient. Armed flight resumes fresh init below.
  if (!g_armed) { altKfReady = false; altFiltMm = 0.0f; vzMmS = 0.0f; terrOffMm = 0.0f; }
  // Ground / (re)initialisation: on the ground (low throttle + short ToF) the observer is reset every tick so
  // z = measured height, bB = static offset, t = 0. The first valid ToF after boot in flight initialises too.
  const bool relativeGround=launch12.bridging && (!altKfReady || g_thrOutPrev<450);
  const bool kfGround = relativeGround || (thr < 120 && rngNow > 0 && rngNow < 90);
  // v12.11 (KingKing review): the horizontal KF also stays reset on the ground, so sitting armed on a slightly tilted
  // floor (posConf = 0, no flow updates) can never integrate fake velocity; prediction starts only once airborne.
  if (kfGround) hKfReset(); else if (g_armed && g_mode == M_FLY) hKfPredict(aWxW, aWyW, dt);
  hVelX = hKf.v[0]; hVelY = hKf.v[1];
  if (relativeGround || (rngNow > 0 && (kfGround || !altKfReady))) {
    altKfReset(relativeGround ? 0.f : (float)rngNow * fmaxf(0.75f, rCos), hasBaro ? baroAltMm : -9999.0f, thr);
    if(relativeGround){
      if(g_thrOutPrev<320)
        launch12.restBias+=(azWorld-launch12.restBias)/float(++launch12.restSamples);
      altKf.x[2]=constrain(launch12.restBias,-300.f,300.f);
    }
    altKfReady = true;
    altLastSeq = tofSeq; baroLastSeq = baroSeq;
  }
  if (altKfReady && !kfGround) {
    altKfPredict(azWorld, dt);
    if (rngNow > 0 && tofSeq != altLastSeq) {
      altKfTofUpdate((float)rngNow * fmaxf(0.75f, rCos), nowMs);
      altLastSeq = tofSeq;
    }
    if (hasBaro && !launch12.bridging && baroSeq != baroLastSeq) {
      altKfBaroUpdate(baroAltMm, g_thrOutPrev, nowMs);   // v12.8: actual throttle (not stick-mapped thr)
      baroLastSeq = baroSeq;
    }
  }
  if (altKfReady) {
    altFiltMm = fmaxf(0.0f, altKf.x[0]);
    vzMmS = altKf.x[1];
    terrOffMm = altKf.x[4];
    altAzBias = altKf.x[2];
  }

  // v10.9: closed-loop soft landing. While hovering (g_altActive), a throttle command in (0,420) no longer
  // exits altitude hold at once; the reference descends at <=220 mm/s toward 0 until touchdown
  // (altFiltMm<=55mm or ToF<=55mm), then altitude hold exits and throttle is capped at 180.
  // Emergency stop (requested<=0) still cuts thr=0 with zero delay (top of loop + guard below).
  // rc9 touchdown guard. A low fused altitude alone is insufficient because the rc8 trace
  // cut thrust at about 23 mm while the ToF still reported 27 mm. Require a valid near-ground
  // ToF or a very low fused altitude, a bounded vertical speed, and a continuous 100 ms interval.
  {
    const float zr = altFiltMm / 40.0f; const float zr4 = zr*zr*zr*zr;
    const float vr = fmaxf(0.0f, vzMmS) / 40.0f; const float vr4 = vr*vr*vr*vr;
    const float touchConf = (1.0f / (1.0f + zr4)) * (1.0f / (1.0f + vr4));
    touchProb += (touchConf - touchProb) * (dt / (0.026f + dt));   // tau 0.026 s -> ~60 ms from full confidence to 0.90
  }
  const bool tofNearGround = (rngNow > 0 && rngNow <= 42);
  const bool kfNearGround = altFiltMm <= 45.0f;
  const bool touchdownSpeed = fabsf(vzMmS) <= 280.0f;
  const bool touchCandidate = (tofNearGround || kfNearGround) && touchdownSpeed;
  if (touchCandidate) touchNearMs += (uint32_t)constrain(lrintf(dt * 1000.0f), 0L, 20L);
  else touchNearMs = 0;
  touchOk = touchProb > 0.75f && touchNearMs >= 100u;
  const bool wantsLanding = autoLowLand || lowBat || (requested>0 && requested<420);
  const bool landed10=ground10.step(g_armed && g_mode==M_FLY && g_altHold,
    wantsLanding,nowMs,tofSeq,rngNow,altFiltMm);
  if(landed10) { disarm(lowBat||autoLowLand ? F_BATT : (pilotLink.landing?F_LINK:0)); return; }
  // v12.40-rc31-hover: instant stop when touching/falling onto the floor (no more spinning on carpet for 6 seconds!)
  static uint32_t fallGroundMs = 0;
  if (!g_armed || !ground10.flew || altFiltMm > 90.0f) fallGroundMs = 0;
  else if ((rngNow > 0 && rngNow <= 45) && fabsf(vzMmS) <= 200.0f) {
    fallGroundMs += (uint32_t)constrain(lrintf(dt * 1000.0f), 0L, 20L);
    if (fallGroundMs >= (wantsLanding ? 120u : 380u)) {
      disarm(lowBat || autoLowLand ? F_BATT : 0);
      return;
    }
  } else fallGroundMs = 0;
  const bool touchedDown = touchOk && (rngNow<=0 || rngNow<=45);
  if ((requested >= 420 && !autoLowLand) || requested <= 0) softLanding = false;
  if (g_altHold && g_altActive && requested > 0 && requested < 420 && !touchedDown) softLanding = true;
  // v12.7 auto low-voltage landing: force the same soft-landing latch while airborne; on touchdown (or if the ramp
  // reaches zero) disarm with F_BATT so it can never climb again until a fresh battery (v12.15: canArm only rejects <=3.0 V).
  if (autoLowLand && !touchedDown && g_altActive && requested > 0) softLanding = true;
  if (autoLowLand && ((touchedDown && !ground10.flew) || (softLandPrev && landThr <= 0.0f))) { disarm(F_BATT); return; }
  // v12.8: altitude hold no longer depends on ToF availability - the KF (IMU + barometer, ToF when present) sustains it indefinitely.
  // v12.19: landing from height uses the closed-loop altitude controller with the S-curve reference rate-limited to
  // -220 mm/s (was a fixed -320/s throttle ramp: from 1.24 m it hit the ground in 1.2 s -> F_TILT). The open-loop throttle
  // ramp is kept only as the fallback when the altitude KF is unavailable and as the touchdown finish (cuts at once).
  const bool softLandCL = softLanding && g_altActive && requested > 0 && altKfReady && altFiltMm > 1.0f && !touchedDown && !(softLandPrev && rngNow>0 && rngNow<=35 && altFiltMm<=35);
  const bool altHoldRun = g_altHold && ((requested >= 420 && !autoLowLand) || softLandCL) && altKfReady && (altFiltMm > 1.0f || launch12.bridging);
  const bool groundPending = ground10.flew && wantsLanding && rngNow>0 &&
      rngNow<=35 && altFiltMm<=35 && !g_altActive;
  const bool softLandRun = softLanding && g_altActive && requested > 0 && !softLandCL;
  if(launch12.aborting){
    // A failed acquisition cannot be restarted by a delayed climb packet.
    // Ramp down from the last actual output, after battery compensation.
    thr=0;
  } else if (softLandRun) {
    // rc9: keep thrust at the current controlled value when touchdown is confirmed, then
    // remove it over a short ramp. This avoids the rc8 instant cut that caused the final bump.
    if (!softLandPrev) landThr = constrain(altThrSlew, 0.0f, 930.0f);
    softLandPrev = true;
    const float landRate = touchedDown ? 1600.0f : 320.0f;
    landThr = fmaxf(0.0f, landThr - landRate * dt);
    thr = (int)lrintf(landThr);
    altThrSlew = landThr;
    if (landThr <= 0.0f) g_altActive = false;
  } else if (altHoldRun) {
    softLandPrev = false;
    if (!g_altActive) {
      altRefZ = altFiltMm;
      altRefV = 0.0f;
      altZInt = 0.0f;
      altInt = 0.0f;
      altThrSlew = 120.0f;
    }
    g_altActive = true;
    // 120..2000 mm. Web takeoff cmd=533 targets ~499 mm.
    const float goalMm = softLandCL ? 0.0f : constrain(120.0f + (requested - 420.0f) * ((2000.0f - 120.0f) / (980.0f - 420.0f)), 120.0f, 2000.0f);   // v12.13: up to 2.0 m
    g_altTargetMm = goalMm;
    // Critically damped 2nd-order S-curve reference trajectory (wn=3.2 rad/s, zero jerk!)
    const float wn = 3.2f;
    const float accRef = constrain(wn * wn * (goalMm - altRefZ) - 2.0f * wn * altRefV, -900.0f, 900.0f);
    if(launch12.bridging){
      // Do not wind up a 50 cm climb while the aircraft is still on the floor.
      altRefV=constrain(vzMmS,0.f,300.f);
      altRefZ=altFiltMm;
    }else{
      altRefV = constrain(altRefV + accRef * dt, softLandCL ? -220.0f : -380.0f, softLandCL ? 220.0f : 380.0f);
      altRefZ = fmaxf(0.0f, altRefZ + altRefV * dt);
    }

    // Outer Z PI -> Target Vz (trained v8-Pro: kp_z=2.63, ki_z=1.11)
    const float zErr = altRefZ - altFiltMm;
    altZInt = constrain(altZInt + zErr * 1.11f * dt, -180.0f, 180.0f);
    const float vzCmd = constrain(altRefV + 2.63f * zErr + altZInt, -500.0f, 500.0f);

    // Inner Vz PI + acceleration feedforward & az damping (trained v8-Pro: kp_v=0.55, ki_v=0.23, kd_a=0.0075, ff_v=0.044)
    const float vErr = vzCmd - vzMmS;
    altInt = constrain(altInt + vErr * 0.23f * dt, -140.0f, 180.0f);
    // v12.9 hover-thrust online adaptation: the fast integral trims, the feed-forward slowly learns from it
    // (transfer 0.22/s, sum altHoverBase+altInt preserved). Added weight / CG / battery sag are absorbed
    // without retuning; no threshold. altHoverBase survives across flights (reset only at boot).
    {
      const float tr = launch12.bridging ? 0.f : 0.22f * altInt * dt;
      const float nb = constrain(altHoverBase + tr, 420.0f, 900.0f);
      altInt -= (nb - altHoverBase);
      altHoverBase = nb;
    }
    const float altThr = constrain(altHoverBase + 0.55f * vErr + altInt + 0.044f * accRef - 0.0075f * constrain(azWorld - altAzBias, -12000.0f, 12000.0f), 460.0f, 930.0f);   // v12.8: azCorr inline (KF bias aB)
    // 0.6s soft spin-up from 0 -> 560 prevents 1S inrush brownout reset; zero lag once >= 560!
    if (launch12.bridging) {
      // Short velocity-controlled climb while waiting for rising range data.
      // Anticipate the motor lag with filtered acceleration, in mm/s^2.
      launch12.accel+=(azWorld-altAzBias-launch12.accel)*dt/(.020f+dt);
      const float lift=constrain(640.f+.45f*(210.f-vzMmS)-.025f*launch12.accel,460.f,760.f);
      altThrSlew=fminf(lift,altThrSlew+950.f*dt);
    } else if (launch12.relative && rangeNow-launch12.start<1600u) {
      altThrSlew=fminf(altThr,altThrSlew+950.f*dt);
    } else if (altThrSlew < 560.0f) {
      altThrSlew = fminf(altThr, altThrSlew + 950.0f * dt);
    } else {
      altThrSlew = altThr;
    }
    thr = (int)constrain(lrintf(altThrSlew), 0L, 930L);
  } else {
    softLandPrev = false;
    const bool landed = softLanding;
    g_altActive = false;
    altInt = 0.0f;
    altZInt = 0.0f;
    altRefZ = altFiltMm;
    altRefV = 0.0f;
    altThrSlew = (float)requested;
    if (landed) {
      if (landThr <= 0.0f) thr = 0;                     // v12.0: ramp finished -> motors off, stay off while requested in (0,420)
      else if (thr > 180) thr = 180;                    // touchdown latch: capped low throttle until requested>=420 or <=0
      if (landThr <= 0.0f && (pilotLink.landing || linkAge>=2500)) { disarm(F_LINK); return; }
    }
  }
  if (requested <= 0) thr = 0;                          // v10.9 iron rule: e-stop/stop always cuts thr=0 immediately
  if (thr < 0) thr = 0; if (thr > P.mthr) thr = P.mthr;
  thrAvg += (thr - thrAvg) * (1.0f / CTRL_HZ); if (lowBat && thr > lowCap) thr = lowCap;      // 低压缓降，推杆推不上去
  if (g_vcomp && vbatMv > 2650 && thr > 0) {   // v12.40-rc31-hover: align with 2.65 V crit floor
    // v12.17: Betaflight-style battery sag compensation: scale thrust by 3.85 V / vbat (0.90..1.25 -> headroom down to 3.08 V)
    float vc = 3.85f / ((float)vbatMv * 0.001f);
    if (vc < 0.90f) vc = 0.90f; if (vc > 1.25f) vc = 1.25f;
    thr = (int)(thr * vc); if (thr > 930) thr = 930;
  }
  if(groundPending && thr>g_thrOutPrev)thr=g_thrOutPrev;
  if(launch12.aborting){
    thr=requested>0 ? g_thrOutPrev-(int)ceilf(850.f*dt) : 0;
    if(thr<=0){disarm(F_LAUNCH);return;}
  }
  g_thrOutPrev = thr;   // v12.8: final throttle for next tick's baro feed-forward (= blackbox thr column)

  DIAG_STAGE(4);
  // ---- 大疆 N 档敏捷 + 空间坐标追踪（v12.40-rc26-pro：10.5Hz 线性跟手 + 0.85 m/s 不削顶 + 一键返航）----
  stkRollF  = lpfStep(stkRollF,  g_stkRoll  * linkConf, dt, 10.5f);
  stkPitchF = lpfStep(stkPitchF, g_stkPitch * linkConf, dt, 10.5f);
  stkYawF   = lpfStep(stkYawF,   g_stkYaw   * linkConf, dt, 10.0f);
  if (g_rthActive && (fabsf(g_stkRoll) > 0.05f || fabsf(g_stkPitch) > 0.05f || fabsf(g_stkYaw) > 0.05f || requested < 420)) {
    g_rthActive = false; g_rthArriveMs = 0;
  }

  // Align the filtered gyro to each displacement sample. One state per flow frame.
  portENTER_CRITICAL(&bbFlowMux);
  const auto sample=bbFlow;
  portEXIT_CRITICAL(&bbFlowMux);
  const uint32_t age169=uint32_t(millis()-sample.ms);
  const float hM=constrain((altFiltMm-terrOffMm)*.001f,.12f,2.2f);
  const bool wasValid=motion.valid;
  auto result=motion.step(sample.seq,sample.us,sample.seen,age169,sample.q,
                          sample.x,sample.y,g_gr,g_gp,dt,hM);
  const bool usable=motion.valid;
  const float vxIn=motion.x.input,vyIn=motion.y.input;
  const float vxOut=motion.x.output,vyOut=motion.y.output;
  if(result==FlowFrame12::Rejected)resetFlowHistory();
  if(result==FlowFrame12::Accepted){
    const float flowDt=motion.seconds;
    flowVxF=lpfStep(flowVxF,vxIn,flowDt,4.5f);
    flowVyF=lpfStep(flowVyF,vyIn,flowDt,4.5f);
    const float wThrP  = smooth01(((float)thr - 0.30f * (float)P.mthr) / (0.20f * (float)P.mthr));   // 0 below 30% thr -> 1 at 50%
    const float wAltP  = altFiltMm / (altFiltMm + 40.0f);                                             // 0 at ground -> 1 high up
    const float fqF    = (float)sample.q * (float)sample.q;
    const float wFlowP = fqF / (fqF + 25.0f * 25.0f);                                                 // 0.5 at quality 25
    const float tiltD  = sqrtf(rollF * rollF + pitchF * pitchF);
    const float tq4    = (tiltD / 12.0f) * (tiltD / 12.0f) * (tiltD / 12.0f) * (tiltD / 12.0f);
    const float wTiltP = 1.0f / (1.0f + tq4);
    sampleConf169 = wThrP * fminf(1.f,fmaxf(0.f,wAltP)) * wFlowP * wTiltP;
    posConf=g_posHold ? trust169(sampleConf169,age169) : 0.f;
    const bool learnTrim=posConf>.65f && hM>.25f && fabsf(stkYawF)<.02f &&
       hypotf(stkRollF,stkPitchF)<.02f && hypotf(vxOut,vyOut)<.20f &&
       tiltD<5.f;
    hoverR.update(rollF,vxOut,flowDt,learnTrim);
    hoverP.update(pitchF,vyOut,flowDt,learnTrim);
    {
      // v12.40-rc24-pro: NEVER absorb slow real drift (<0.08 m/s) into flowBiasWx/Wy!
      flowBiasWx = 0.0f; flowBiasWy = 0.0f;
      const float vxB = flowVxF;
      const float vyB = flowVyF;
      const float vWx = vxB * cyaw - vyB * syaw;
      const float vWy = vxB * syaw + vyB * cyaw;
      if (hKf.ready) {
        const float vxBm = vxOut;
        const float vyBm = vyOut;
        const float vWxm = vxBm * cyaw - vyBm * syaw;
        const float vWym = vxBm * syaw + vyBm * cyaw;
        const float hSc = hM / 0.35f;
        const float Rm = 0.0045f * hSc * hSc + 0.0025f * (1.0f - posConf);
        hKfUpdateAxis(0, vWxm, Rm,blend169(posConf));
        hKfUpdateAxis(1, vWym, Rm,blend169(posConf));
        hVelX = hKf.v[0]; hVelY = hKf.v[1];
      }
      const float rawAx = constrain((vWx - velWx) / flowDt, -8.0f, 8.0f);
      const float rawAy = constrain((vWy - velWy) / flowDt, -8.0f, 8.0f);
      flowAx = wasValid ? lpfStep(flowAx, rawAx, flowDt, 1.5f) : 0;
      flowAy = wasValid ? lpfStep(flowAy, rawAy, flowDt, 1.5f) : 0;
      velWx = vWx; velWy = vWy;
    }
  }
  posConf=g_posHold ? trust169(sampleConf169,age169) : 0.f;
  const float wPosBlend=blend169(posConf);
  // Velocity prediction is useful between exposures. Only the completed
  // exposure carries measured distance. Never integrate a KF velocity bias.
  // Retire the previous tick's projection before adding a new measurement.
  posEstX-=leadX;posEstY-=leadY;
  leadX=leadY=0;
  if(result==FlowFrame12::Accepted){
    const float navDt=motion.distanceStep(g_posHold,hKf.ready,posConf,age169,motion.seconds);
    const float navVx=(vxOut*cyaw-vyOut*syaw)-flowBiasWx;
    const float navVy=(vxOut*syaw+vyOut*cyaw)-flowBiasWy;
    posEstX=constrain(posEstX+navVx*navDt,-30.f,30.f);
    posEstY=constrain(posEstY+navVy*navDt,-30.f,30.f);
  }
  if(motion.valid && g_posHold && hKf.ready && posConf>.65f && age169<=FlowFrame12::maxAgeMs){
    const float speed=hypotf(hVelX,hVelY);
    // Advance only fast, well observed travel by the flow filter time and
    // sample age. Never carry prediction as measured distance into a gap.
    const float delay=(.012f+.001f*age169)*smooth01((speed-.08f)/.18f)/fmaxf(1.f,speed);
    leadX=hVelX*delay;leadY=hVelY*delay;
    posEstX+=leadX;posEstY+=leadY;
  }
  {
    g_posActive = posConf > 0.02f; // telemetry and test safety only
    // v12.0 Earth-frame position/velocity hold: stick velocity (body) -> Earth frame, errors in Earth frame,
    // desired world tilt rotated back to body frame by yaw (heading-independent; yaw no longer rotates position ref)
    const float vRefBx = g_stkHoriz ? (stkRollF  * 0.85f) : 0.0f;
    const float vRefBy = g_stkHoriz ? (stkPitchF * 0.85f) : 0.0f;
    float vRefX = vRefBx * cyaw - vRefBy * syaw;
    float vRefY = vRefBx * syaw + vRefBy * cyaw;
    const float speed2=vRefX*vRefX+vRefY*vRefY;
    const float pilotWeight=speed2/(speed2+.015f*.015f);
    // v12.40-rc24-pro: One-key Return-To-Home (RTH) glides smoothly back to takeoff origin (0,0) at 0.35 m/s
    if (g_rthActive && g_armed && g_altActive && posConf > 0.35f) {
      const float rDist = hypotf(posRefX, posRefY);
      const float step = 0.35f * dt;
      if (rDist > step) {
        posRefX -= (posRefX / rDist) * step;
        posRefY -= (posRefY / rDist) * step;
        vRefX = -(posRefX / rDist) * 0.35f;
        vRefY = -(posRefY / rDist) * 0.35f;
        g_rthArriveMs = 0;
      } else {
        posRefX = 0.0f; posRefY = 0.0f;
        if (hypotf(posEstX, posEstY) < 0.065f) {
          if (!g_rthArriveMs) g_rthArriveMs = nowMs;
          else if ((uint32_t)(nowMs - g_rthArriveMs) >= 800u) {
            softLanding = true;
            g_rthActive = false;
          }
        } else g_rthArriveMs = 0;
      }
    } else {
      const float follow=wPosBlend*pilotWeight*(1.0f-expf(-2.0f*PI_F*12.0f*dt));
      posRefX+=follow*(posEstX-posRefX);
      posRefY+=follow*(posEstY-posRefY);
    }
    // v12.18 analytic horizontal state feedback (replaces the v12.9-v12.17 cascade P + smoothed-velocity PI + hGain patches).
    // Physics: horizontal acceleration a = g*tan(theta) ~ KU*theta (theta = tilt command, deg), double integrator p'' = KU*theta.
    // State feedback u = -(kp*e_p + kv*e_v) with e_p = posRef - pos, e_v = vRef - v, plus a slow integral trim (CG / thrust
    // asymmetry / wind). Closed-loop characteristic: s^3 + KU*kv s^2 + KU*kp s + KU*ki = (s+c)(s^2 + 2*zeta*wn*s + wn^2)
    // -> gains derived analytically from wn, zeta, c (no tuning table, no low-pass in the velocity path).
    // wn=0.7 rad/s (far below the ~2.9 Hz inner mode and the ~4.5 Hz flow filter); v12.19: c = wn -> triple pole at -wn
    // (fastest integral trim that stays critically damped: 1/c = 1.4 s to trim a steady drift, was 5.7 s).
    // v12.40-rc33-final: crisp overdamped hover matched to exact k=0.205 + 35ms Flow11 filter (10-seed sim best!)
    const float KU_H = 9.81f * PI_F / 180.0f;
    const float WN_H = 1.35f, ZETA_H = 1.30f, CH_H = 0.55f;
    const float KV_H = (2.0f * ZETA_H * WN_H + CH_H) / KU_H;   // (deg) per (m/s) velocity error
    const float KP_H = (WN_H * WN_H + 2.0f * ZETA_H * WN_H * CH_H) / KU_H;   // (deg) per m position error
    const float KI_H = (CH_H * WN_H * WN_H) / KU_H;      // (deg) per (m*s) position error integral
    // Bounded front-camera visual anchor absolute-drift correction (only when hovering level with high scene confidence)
    if (g_visNav && g_armed && posConf > 0.65f && pilotWeight < 0.05f &&
        fabsf(stkYawF) < 0.02f && fabsf(rollF) < 4.5f && fabsf(pitchF) < 4.5f) {
      float vConf, vDxPx; bool vLock; uint32_t vMs;
      portENTER_CRITICAL(&g_visMux);
      vConf = g_vis.conf; vDxPx = g_vis.dxPx; vLock = g_vis.locked; vMs = g_vis.lastMs;
      portEXIT_CRITICAL(&g_visMux);
      if (vLock && vConf >= 65.0f && (uint32_t)(nowMs - vMs) < 350u) {
        // Scene shifting +dxPx right implies drone drifted left (-x body); gently pull posEst to eliminate unobservable drift
        const float visErrB = constrain(-vDxPx * 0.0022f, -0.06f, 0.06f);
        const float corrRate = constrain((visErrB - (posEstX - posRefX) * cyaw - (posEstY - posRefY) * syaw) * 0.35f, -0.008f, 0.008f);
        posEstX = constrain(posEstX + corrRate * cyaw * dt, -30.0f, 30.0f);
        posEstY = constrain(posEstY + corrRate * syaw * dt, -30.0f, 30.0f);
      }
    }
    float brakeX,brakeY;
    release.step(vRefX,vRefY,hVelX,hVelY,dt,wPosBlend,posRefX,posRefY,brakeX,brakeY);
    const float exX = posRefX - posEstX, exY = posRefY - posEstY;
    const float evX = vRefX - hVelX,     evY = vRefY - hVelY;
    const float integrate=(1.0f-pilotWeight)*posConf*dt;
    posIntR=constrain(posIntR+g_flowSignR*KI_H*exX*integrate,-8.5f,8.5f);
    posIntP=constrain(posIntP+g_flowSignP*KI_H*exY*integrate,-8.5f,8.5f);
    const float tWx = constrain(g_flowSignR * (KP_H*exX+KV_H*evX+brakeX/KU_H) + posIntR, -11.0f, 11.0f);
    const float tWy = constrain(g_flowSignP * (KP_H*exY+KV_H*evY+brakeY/KU_H) + posIntP, -11.0f, 11.0f);
    const float trR = tWx * cyaw + tWy * syaw;   // v12.1 Earth->body transpose rotation
    const float trP = -tWx * syaw + tWy * cyaw;
    // v12.40-rc30-hover: disable parallel HoverResidual12 addition (eliminates 10s double-integrator sway)
    // and slowly persist learned steady CG trim across flights within the same boot session
    if (g_armed && g_altActive && posConf > 0.65f && pilotWeight < 0.05f && fabsf(stkYawF) < 0.02f) {
      const float a = dt / (2.5f + dt);
      savedTrimR = constrain(savedTrimR + a * (posIntR - savedTrimR), -3.5f, 3.5f);
      savedTrimP = constrain(savedTrimP + a * (posIntP - savedTrimP), -3.5f, 3.5f);
    }
    flowTrimR=trim169(flowTrimR,constrain(trR,-12.f,12.f),posConf,dt);
    flowTrimP=trim169(flowTrimP,constrain(trP,-12.f,12.f),posConf,dt);
  }

  DIAG_STAGE(5);
  // 控制权限随油门渐入：台面上（油门≈0）姿态环不介入，四路同速、不抖；
  // 推到 6% 行程开始给权限，25% 行程给满。
  const int range = P.mthr - P.idle;
  float auth = 1.0f;
  if (range > 20) {
    const float x = (float)(thr - P.idle) / (float)range;
    auth = smooth01((x - 0.06f) / (0.25f - 0.06f));   // v12.9 smoothstep authority ramp (continuous slope, no corner)
  }
  armRamp += dt * 2.0f;
  if (armRamp > 1.0f) armRamp = 1.0f;
  // v12.37 (Noah): voltage gain schedule for the ROTATION channels (same principle as the v12.17 collective vc,
  // extended to the differential path). At hover a duty step yields a thrust differential proportional to V, so as
  // the battery sags the loop's effective gain falls with voltage (measured: hands-off roll sd 1.33 deg at 3.58 V
  // -> 1.88 deg at 3.34 V). Scale rotation commands (and rate-loop ki via kI) by 3.58 V / vbat, clamped
  // 0.85..1.25, anchored at the v12.31 baseline mean 3.578 V (factor 1.00 there). Continuous weight, no switch;
  // vbatMv is the 8-sample mean, guarded for the unpowered/unread case.
  const float vrot = (vbatMv > 1000u) ? constrain(3.58f / ((float)vbatMv * 0.001f), 0.85f, 1.25f) : 1.0f;
  const float k = armRamp * auth * vrot;

  // 参数同步。I 项的累加也乘权限：油门没推起来时不积累积分，避免一起飞就满舵。
  // Let a saturated axis unwind. Only reject increments that deepen saturation.
  // v12.9: the old hard integrator wipe at low throttle (below the g_iThr gate) is removed. Integrals are weighted by the
  // same continuous authority k (0 on the ground, ramping smoothly in the air) and are cleared only on arm/disarm,
  // so a constant CG-offset / added-weight torque stays trimmed at every throttle instead of being forgotten.
  const float kI = k;
  pidR.kp = P.rp; pidR.ki = P.ri * kI; pidR.kd = P.rd;
  pidP.kp = P.pp; pidP.ki = P.pi * kI; pidP.kd = P.pd;
  pidY.kp = fmaxf(P.yp, 1.05f); pidY.ki = g_yi * kI; pidY.kd = 0;   // v12.4: effective yaw rate kp >= 1.05 (NVS P.yp=0.40 cannot weaken it)

  // 角度外环 → 角速度设定（v9.2：光流启用时走大疆级位置-速度串级；无光流时回退柔和 ±6.5° 姿态平移）
  const float stickR = (g_stkHoriz ? stkRollF  * fminf(P.mang, 6.5f) : 0.0f);
  const float stickP = (g_stkHoriz ? stkPitchF * fminf(P.mang, 6.5f) : 0.0f);
  // Review build: live output locked to zero. Same generator tested on host.
  const uint32_t ts168=millis();
  // v12.29: excitation is armed only by a deliberate /api/params?ident=1&axis=1|2 request (cleared on disarm),
  // and only runs while airborne with every guard satisfied. Any guard failure latches until disarm.
  const bool rec169 = bbReady && !bbFrozen && lost164.load()==0;
  const int req169 = (g_identEn && g_identAxis && rec169) ? g_identAxis : 0;
  const int rng169 = rangeFrame.value(ts168);
  Guard168 guard={flowVerified(),bool(g_altActive),bool(g_posActive),
    bool(softLanding||autoLowLand||touchedDown),bool(g_fault||!imuOK),bool(stopPending),
    linkAge>=0 && linkAge<=500,g_thr>=420,
    fabsf(stkRollF)<.03f && fabsf(stkPitchF)<.03f && fabsf(stkYawF)<.03f &&
    fabsf(g_stkRoll)<.03f && fabsf(g_stkPitch)<.03f && fabsf(g_stkYaw)<.03f,
    lowBat,mixLimited,fabsf(g_roll)<10 && fabsf(g_pitch)<10,
    tofAt!=0 && uint32_t(ts168-tofAt)<=100u && rng169>=150 && rng169<=1100,dt>0 && dt<=.010f};
  ident168.tick(ts168,g_armed,req169,guard);
  const float identRoll=ident168.r*.01f,identPitch=ident168.p*.01f;
  const float tRoll  = flowTrimR + (1.f-wPosBlend)*stickR + identRoll;
  const float tPitch = flowTrimP + (1.f-wPosBlend)*stickP + identPitch;
  float spR = P.angP * (tRoll  - rollF);
  float spP = P.angP * (tPitch - pitchF);
  {
    float &aiR=angleItR, &aiP=angleItP;
    if (k > 0.001f && g_angI > 0.001f) {
      aiR += (tRoll - rollF) * dt; aiP += (tPitch - pitchF) * dt;
      const float lim = 30.0f / g_angI;
      if (aiR > lim) aiR = lim; if (aiR < -lim) aiR = -lim;
      if (aiP > lim) aiP = lim; if (aiP < -lim) aiP = -lim;
    } else { aiR = 0; aiP = 0; }
    spR += g_angI * aiR; spP += g_angI * aiP;
  }
  // 偏航直接目标角追踪（v9.2：Q/E 或 ←/→ 直接更新 yawHoldDeg，转多少停多少，0° 回弹！）
  // v12.9 continuous yaw-heading weight: 0 below 30% throttle, 1 above 46% (was a hard latch at thr>=400).
  // While the weight is low, the heading reference follows the actual heading so takeoff has no jump.
  float spY = 0.0f;
  const float wYaw = smooth01(((float)thr / (float)P.mthr - 0.30f) / 0.16f);
  if (wYaw < 0.98f) {
    float dY = g_yaw - yawHoldDeg;
    while (dY >  180.0f) dY -= 360.0f;
    while (dY < -180.0f) dY += 360.0f;
    yawHoldDeg += (1.0f - wYaw) * dY;
    while (yawHoldDeg >  180.0f) yawHoldDeg -= 360.0f;
    while (yawHoldDeg < -180.0f) yawHoldDeg += 360.0f;
  }
  if (fabsf(stkYawF) > 0.02f) {
    yawHoldDeg += wYaw * stkYawF * 65.0f * dt;
    while (yawHoldDeg >  180.0f) yawHoldDeg -= 360.0f;
    while (yawHoldDeg < -180.0f) yawHoldDeg += 360.0f;
  }
  {
    float eYaw = yawHoldDeg - g_yaw;
    while (eYaw >  180.0f) eYaw -= 360.0f;
    while (eYaw < -180.0f) eYaw += 360.0f;
    // v10.4/v12.4: damped yaw heading lock (P 2.0 deg/s per deg), weighted smoothly by wYaw
    spY = wYaw * constrain(2.0f * eYaw + stkYawF * 65.0f, -70.0f, 70.0f);
  }
  // v12.7: slew-limit the yaw rate setpoint (400 deg/s per s) so a large heading error cannot slam the yaw mixer
  // into saturation in one tick; ground state (spY=0) lets the limiter decay to zero before takeoff.
  spYSlew += constrain(spY - spYSlew, -400.0f * dt, 400.0f * dt);
  spY = spYSlew;
  if (spR >  P.trMax) spR =  P.trMax; if (spR < -P.trMax) spR = -P.trMax;
  if (spP >  P.trMax) spP =  P.trMax; if (spP < -P.trMax) spP = -P.trMax;

  // 角速度内环（v9.1：加机头重前馈预补偿 +9.24，离地瞬间零低头、零前漂）
  const float ffScale = constrain((float)(thr - 420) / 220.0f, 0.0f, 1.0f);
  const float oR = pidR.step(spR, g_gr, dt, IMAX, DFC);   // v12.15: gains are the locked wide-margin baseline (rp/ri/rd)
  const float oP = pidP.step(spP, g_gp, dt, IMAX, DFC) + 9.24f * ffScale;
  // v10.9: yaw integral clamp +-35 -> +-65, oY authority +-65 -> +-95 (mixer still caps by motor headroom)
  float oY = (P.yp > 0.001f) ? pidY.step(spY, g_gy, dt, 65.0f, DFC) : 0.0f;
  oY = constrain(oY, -120.0f, 120.0f);        // v12.6: yaw authority 95 -> 120
  g_oY = oY;

  // X 型混控 + 饱和缩放（控制端与自检共用同一个函数，避免"测的不是跑的那套"）
  dbg.spR = spR; dbg.spP = spP; dbg.oR = oR; dbg.oP = oP; dbg.oY = oY;
  dbg.thr = (float)thr; dbg.auth = k;

  int o[4];
  mixOutput(thr, oR * k, oP * k, oY * k, o);
  const float actR=(o[0]-o[1]+o[2]-o[3])*0.25f;
  const float actP=(o[0]+o[1]-o[2]-o[3])*0.25f;
  const float actY=(-o[0]+o[1]+o[2]-o[3])*0.25f;
  mixLimited=fabsf(actR-oR*k)>1 || fabsf(actP-oP*k)>1 || fabsf(actY-oY*k)>1;
  // v12.13 continuous back-calculation anti-windup (KingKing, no thresholds): each integrator is pulled back in
  // proportion to the output the mixer actually failed to deliver this tick (zero difference when unsaturated),
  // plus a very gentle leak so a stale trim slowly forgets. No freeze/reset thresholds anywhere.
  pidR.it = constrain(pidR.it + 2.5f * (actR - oR * k) * dt, -IMAX, IMAX);
  pidP.it = constrain(pidP.it + 2.5f * (actP - oP * k) * dt, -IMAX, IMAX);
  pidY.it = constrain(pidY.it + 2.5f * (actY - oY * k) * dt, -65.0f, 65.0f);
  pidR.it *= expf(-dt * 0.02f); pidP.it *= expf(-dt * 0.02f); pidY.it *= expf(-dt * 0.02f);
  // heading reference eases toward the actual heading continuously with the fractional yaw authority lost
  {
    const float yCmd = oY * k;
    const float loss = fabsf(yCmd) > 1e-3f ? constrain(fabsf(yCmd - actY) / fabsf(yCmd), 0.0f, 1.0f) : 0.0f;
    float dY = g_yaw - yawHoldDeg; while (dY > 180.0f) dY -= 360.0f; while (dY < -180.0f) dY += 360.0f;
    yawHoldDeg += loss * 1.2f * dY * dt;
    while (yawHoldDeg > 180.0f) yawHoldDeg -= 360.0f; while (yawHoldDeg < -180.0f) yawHoldDeg += 360.0f;
  }
  if (!g_armed || g_mode!=M_FLY) { motorsOff(); return; }
  DIAG_STAGE(6);
  writeMotors(o);
  DIAG_STAGE(7);
  if(bbReady && !bbFrozen){
    const uint32_t began=micros();
    BBRec r{};
    r.logTick=attempts164.fetch_add(1)+1;
    r.ms = millis(); r.thr = thr;
    r.roll = (int16_t)(rollF * 10); r.pitch = (int16_t)(pitchF * 10);
    r.gr = (int16_t)(g_gr * 10); r.gp = (int16_t)(g_gp * 10); r.gy = (int16_t)(g_gy * 10);
    r.spR = (int16_t)spR; r.spP = (int16_t)spP; r.oR = (int16_t)(oR * k); r.oP = (int16_t)(oP * k);
    r.o1 = o[0]; r.o2 = o[1]; r.o3 = o[2]; r.o4 = o[3];
    r.itR = (int16_t)pidR.it; r.itP = (int16_t)pidP.it;
    r.stR = (int16_t)(g_stkRoll * 100); r.stP = (int16_t)(g_stkPitch * 100); r.stY = (int16_t)(g_stkYaw * 100);
    r.oY = (int16_t)(oY * k); r.az = (int16_t)(g_az * 1000); r.yaw = (int16_t)(yawF * 10); r.spY = (int16_t)lrintf(spY * 10);
    r.itY=lrintf(pidY.it*10); r.vb=vbatMv; r.cmd=requested;
    r.age=(uint16_t)(millis()-g_lastStick); r.seq=lastSeq;
    r.rangeMm=rngNow; r.rangeSeq=tofSeq;
    r.imuUs=imuReadUs;
    memcpy(r.raw,imuRaw,sizeof imuRaw);
    r.dx=sample.x; r.dy=sample.y; r.flowSeq=sample.seq;
    r.fq=sample.q; r.flowUs=sample.us;
    r.rawStatus=1u|(accCal?2u:0u)|(sample.seen?4u:0u)|(usable?8u:0u);
    for(int i=0;i<3;i++){
      r.filtA[i]=lrintf(fa[i]*1000.f);
      r.filtG[i]=lrintf(fg[i]*10.f);
    }
    r.flowIn[0]=lrintf(vxIn*1000);r.flowIn[1]=lrintf(vyIn*1000);
    r.flowOut[0]=lrintf(vxOut*1000);r.flowOut[1]=lrintf(vyOut*1000);
    for(int i=0;i<4;i++) {
      r.rpm[i]=(uint16_t)g_rpm[i];
      r.escAge[i]=escAgeMs(r.ms,lastEscAt[i]);
    }
    r.baroMm = hasBaro ? (int16_t)constrain(lrintf(baroAltMm), -30000L, 30000L) : -9999;
    r.altEst = (int16_t)constrain(lrintf(altFiltMm), -30000L, 30000L);
    r.px = (int16_t)constrain(lrintf(posEstX * 1000.0f), -30000L, 30000L);
    r.py = (int16_t)constrain(lrintf(posEstY * 1000.0f), -30000L, 30000L);
    r.terrOff = (int16_t)constrain(lrintf(terrOffMm), -30000L, 30000L);
    r.flight = bbCurFlight;
    r.chirpR = (int16_t)lrintf(identRoll * 100.0f); r.chirpP = (int16_t)lrintf(identPitch * 100.0f);
    r.identInfo = ident168.info();
    r.dtUs=lrintf(dt*1.e6f); r.flags=(mixLimited?1:0)|(lowBat?2:0)|
      (launch12.bridging?4:0)|(launch12.aborting?8:0);
    // Preserve the rejected short return for diagnosis without changing the
    // meaning of rangeMm or the packed record size. 0xfff denotes unavailable.
    if(launch12.bridging){
      const int raw=rangeFrame.mm;
      const bool valid=rangeFrame.status==0 && raw>=0 && raw<4095 && rangeNow-tofAt<=100u;
      r.flags|=uint16_t((valid?raw:4095)<<4);
    }else r.flags|=uint16_t(linkStage<<4);
    uint32_t depth=pending164.fetch_add(1)+1;
    if(xQueueSend(bbQ,&r,0)!=pdTRUE){lost164.fetch_add(1);pending164.fetch_sub(1);}
    else if(depth>peak164.load())peak164.store(depth);
    uint32_t elapsed=micros()-began;
    if(elapsed>cost164.load())cost164.store(elapsed);
  }
}

// 控制任务：core 1，500 Hz。WiFi 在 core 0，互不抢时间。
static void ctrlTask(void*) {
  int64_t prev = esp_timer_get_time();
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / CTRL_HZ);
  uint32_t hzAcc = 0;
  int64_t hzT0 = prev;

  for (;;) {
    const int64_t now = esp_timer_get_time();
    float dt = (float)(now - prev) * 1e-6f;
    prev = now;
    if (dt < 0.0008f) dt = 0.0008f;
    if (dt > 0.0200f) dt = 0.0200f;

    if(stopPending) { disarm(0); stopSource=0; stopPending=false; }
    const uint32_t us=lrintf(dt*1.e6f);
    if(imuOK && !calibrating && !zeroReq && millis()-g_zeroMs>100) {
      if(us>maxPeriod) maxPeriod=us;
      if(us>5000) longPeriods++;
      if(us>4000) g_wakeLongCnt++;   // v12.10: gap BETWEEN ticks (wake latency / blocking outside controlStep)
    }
    if (g_armed && dt>=0.0200f) disarm(F_SENSOR_TIME);
    controlStep(dt);

    hzAcc++;
    if (now - hzT0 >= 1000000) {
      g_loopHz = hzAcc;
      hzAcc = 0;
      hzT0 = now;
    }
    // Skip missed deadlines after calibration instead of replaying hundreds of frames.
    if (xTaskGetTickCount()-last > period*2) last=xTaskGetTickCount();
    vTaskDelayUntil(&last, period);
  }
}

// ---------------------------------------------------------------- 页面
static const char PAGE_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="referrer" content="no-referrer">
<title>R7i · 飞行台</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#edf1f5;color:#132b40;font-family:"Microsoft YaHei UI","Microsoft YaHei",system-ui,sans-serif;font-size:14px;--line:#d7e1e8;--blue:#08649c;--green:#08785e;--red:#c43337;--muted:#52687b}
main,.top{max-width:1200px;margin:auto;padding:0 22px}header{background:#10293e;color:white}.top,.flex,.status,.row,.pills,.badge,.commands{display:flex;align-items:center;gap:12px}.top{min-height:68px;justify-content:space-between}.brand{font:bold 25px Arial;letter-spacing:-.8px}.brand span{color:#68dfc3}.brand i{font-size:12px;letter-spacing:1px;font-style:normal;color:#a0bccf;margin-left:8px}.top .name{font-weight:600;border-left:1px solid #43617a;padding-left:16px}.pills{flex-wrap:wrap;gap:8px}.badge{font-size:13px;padding:7px 12px;border:1px solid #36516b;border-radius:30px;gap:7px}.dot{height:8px;width:8px;background:#ffb756;border-radius:50%}.ok .dot{background:#49e2ae}.bad .dot{background:#ff8982}.status{margin:16px 0;background:#fff;border-radius:14px;border:1px solid var(--line);padding:14px 18px;justify-content:space-between}
.status strong{font-size:18px}.sub{font-size:13px;color:var(--muted);line-height:1.65}.status .sub{margin-top:4px}.status .lamp{height:38px;width:5px;background:#e3a63b;border-radius:5px;flex-shrink:0}.status.ok .lamp{background:#009975}.status.bad .lamp{background:var(--red)}.status.practice{background:#fff3ce;border-color:#c89b2b}.status.flying{background:#e4f7f1;border-color:#6dcbb0}
button{font:inherit;font-weight:600;border:1px solid var(--line);background:white;color:#213f58;border-radius:10px;padding:11px 15px;cursor:pointer;touch-action:none;user-select:none;appearance:none;-webkit-tap-highlight-color:transparent}button:disabled{opacity:.48;cursor:default}button:enabled:hover{border-color:#7295af}button:focus-visible{outline:3px solid #51acd7;outline-offset:2px}button.down,button:enabled:active{background:#d5eafa;color:var(--blue);box-shadow:inset 0 0 0 2px var(--blue)}
#stop,#stop:active{font-size:17px;flex-shrink:0;padding:14px 24px;min-width:184px;color:white;background:#c83139;border-color:transparent}#stop:enabled:hover{background:#ad1a28}kbd{font:600 13px Consolas,monospace;border:1px solid #bdd0dc;border-bottom-width:2px;border-radius:5px;padding:3px 6px;display:inline-block;min-width:25px;color:#415f76;background:#f7fafe}#stop kbd{font-size:12px;background:#a8242e;color:white;border-color:#df737e;margin-left:10px}
.grid{display:grid;grid-template-columns:1.16fr 1fr .83fr;gap:14px}.card{background:white;border:1px solid var(--line);border-radius:16px;min-width:0;overflow:hidden;padding:18px;box-shadow:0 4px 10px #10293e04}h2{font-size:16px;margin:0;letter-spacing:.3px}.row{justify-content:space-between}.mono,.num,.motor b{font-family:Consolas,"SFMono-Regular",monospace;font-variant-numeric:tabular-nums}.tiny{font-size:12px;color:#607688}.pill{font-size:12px;background:#ecf3f7;color:#395a71;border-radius:6px;padding:5px 8px}.instruments{display:flex;flex-direction:column;justify-content:space-between}.sky{margin:14px 0 10px;border-radius:12px;background:#122c41;position:relative;overflow:hidden}.sky svg{display:block;width:100%;max-height:235px}.sky .axis{position:absolute;top:12px;color:#bed3e1;font:12px Consolas;left:12px}.sky .axis.r{left:auto;right:12px}.stats{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}.stats>div{border-right:1px solid var(--line);padding-left:6px}.stats>div:last-child{border:0}.num{font-size:23px;font-weight:bold;letter-spacing:-1px;margin-top:5px}.num small{font-size:12px;margin-left:3px;color:#73899b}
.motors{display:grid;grid-template-columns:repeat(2,1fr);gap:8px;margin-top:14px}.motor{padding:9px 11px;background:#f2f6f9;border-radius:9px;position:relative;overflow:hidden;font-size:12px}.motor b{font-size:16px}.motor i{display:block;position:absolute;bottom:0;left:0;height:3px;background:#108e84;width:0}.motor span{color:#486379}.commands{flex-direction:column;gap:10px;align-items:stretch}.commands .row{margin-bottom:3px}.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.pad button{padding:10px 0;font-size:14px;line-height:1.6}.pad button kbd{margin-bottom:4px}.pad .center{display:flex;align-items:center;justify-content:center;background:#f0f5f8;border:1px solid #e7eef2;border-radius:12px;color:#678196;font-size:11px;flex-direction:column}.center svg{width:36px;height:42px;margin-bottom:3px}.hint{padding:10px 12px;background:#f3f7fa;border-radius:9px;font-size:12px;color:#4b667c;line-height:1.65}.commands .hint{margin-top:auto}.pair{display:grid;grid-template-columns:1fr 1fr;gap:8px}.pair button{font-size:13px;padding:10px 4px}.unlock{margin-top:2px;background:#08649c;color:white;border:0;position:relative;overflow:hidden;font-size:16px;min-height:50px}.unlock:disabled{background:#dfe7ed;color:#6a7f91;opacity:1}.unlock:enabled:active{background:#0a5789;color:#fff}.unlock::after{content:"";position:absolute;bottom:0;left:0;background:#68e3bd;height:5px;width:var(--hold,0%)}
.power{display:flex;flex-direction:column;gap:15px}.gauge{display:flex;align-items:stretch;gap:15px;flex:1;min-height:225px}.track{position:relative;flex:0 0 28px;border-radius:8px;background:#e6eef3;overflow:hidden;margin-left:4px}.track i{position:absolute;background:#1483b5;bottom:0;width:100%;left:0}.track span{position:absolute;inset:0;background:repeating-linear-gradient(0deg,transparent 0 calc(10% - 2px),white calc(10% - 2px) 10%)}.track b{position:absolute;left:0;right:0;height:4px;bottom:0;background:#00ba82}.gkeys{flex:1;display:flex;flex-direction:column;gap:9px}.gkeys button{flex:1;background:#f6f9fb;min-height:58px}.gkeys button.down{background:#dbf0ff}.gkeys kbd{margin-right:6px}.gkeys .read{font:bold 44px/1.15 Consolas;text-align:center;letter-spacing:-3px}.read small{font-size:22px}.gkeys .sub{text-align:center;font-size:12px}.gkeys .sub span{color:#008465;font-weight:bold}.power .hint{margin-top:auto}.foot{margin:14px 0;display:grid;grid-template-columns:repeat(5,1fr);gap:8px}.foot b{display:block;font-size:15px;margin-top:5px}.fine{margin-bottom:16px;color:#51697b;line-height:1.65;font-size:12px}.fine a{color:var(--blue)}#fault{font-weight:600;color:#b1172b}#fault:empty{display:none}
@media(max-width:950px){.grid{grid-template-columns:1fr .85fr}.instruments{grid-column:1/-1;display:grid;grid-template-columns:1fr 1fr;gap:12px}.instruments>.row{grid-column:1/-1}.sky{grid-row:2/4;margin:0}.sky svg{height:200px}.stats,.motors{align-self:center;margin:0}.foot{grid-template-columns:repeat(3,1fr)}}
@media(max-width:650px){.top,main{padding:0 10px}.name,.brand i,.badge:nth-child(2){display:none}.top{min-height:54px}.top .badge{padding:6px 8px}.status{padding:10px;position:sticky;top:4px;z-index:4;margin:8px 0;gap:6px;box-shadow:0 2px 8px #10293e15}.status .lamp{display:none}.status strong{font-size:14px}.status .sub{font-size:11px}.status #stop{min-width:78px;padding:14px 8px}.status kbd{display:none}.grid{grid-template-columns:1.35fr 1fr;gap:7px}.card{padding:10px;border-radius:12px}.grid h2{font-size:14px}.pill{font-size:10px;padding:3px 4px}.instruments{gap:8px;grid-template-columns:1fr 1.15fr}.sky{grid-row:2}.sky svg{height:98px}.sky .axis{display:none}.motors{grid-column:1/-1;grid-template-columns:repeat(4,1fr);gap:4px}.motor{padding:6px}.motor .row{flex-direction:column;align-items:start;gap:2px}.motor b{font-size:13px}.motor span{font-size:10px}.num{font-size:15px}.stats{display:flex;flex-direction:column;gap:5px}.stats>div{display:flex;justify-content:space-between;border:0;align-items:center}.stats .num{margin:0}.pad{gap:5px}.pad button,.pair button{font-size:12px}.pad button kbd,.gkeys button kbd{display:none}.pad button{padding:15px 0}.pad .center svg{width:23px;height:26px}.hint{font-size:11px;padding:6px}.gauge{gap:6px;min-height:156px}.track{flex-basis:14px;margin-left:0}.gkeys .read{font-size:30px}.gkeys button{font-size:12px;padding:8px 2px}.power{gap:8px}.power .row,.commands .row{gap:4px}.commands{gap:8px}.unlock{font-size:13px;padding:12px 2px}.foot{grid-template-columns:repeat(2,1fr);margin:8px 0}.foot b{font-size:13px}.tiny{font-size:11px}.pair{gap:4px}.pills{gap:4px}.gkeys .sub{font-size:10px}}

@media(min-width:951px){
  body{font-size:13px}
  main,.top{max-width:1680px;padding:0 14px}
  .top{min-height:48px}
  .brand{font-size:21px}
  .badge{font-size:12px;padding:4px 10px}
  .status{margin:8px 0;padding:8px 14px;border-radius:11px}
  .status strong{font-size:15px}
  .status .lamp{height:28px}
  #stop,#stop:active{font-size:15px;padding:9px 18px;min-width:140px}
  .grid{grid-template-columns:1.25fr 1fr .95fr .82fr;gap:10px;align-items:stretch}
  .card{padding:12px;border-radius:12px}
  h2{font-size:14px}
  .sky{margin:8px 0 6px}
  .sky svg{max-height:165px}
  .num{font-size:19px;margin-top:2px}
  .motors{margin-top:8px;gap:6px}
  .motor{padding:6px 8px}
  .motor b{font-size:14px}
  .pad{gap:6px}
  .pad button{padding:7px 0;font-size:13px;line-height:1.35}
  .pad button kbd{margin-bottom:2px;font-size:11px;padding:2px 5px}
  .center svg{width:28px;height:32px}
  .hint{padding:7px 9px;font-size:11px;line-height:1.45}
  .pair button{padding:7px 4px;font-size:12px}
  .unlock{min-height:40px;font-size:14px;padding:8px 10px}
  .power{gap:8px}
  .gauge{min-height:150px;gap:10px}
  .gkeys button{min-height:40px;padding:6px}
  .gkeys .read{font-size:34px}
  .foot{margin:8px 0;padding:8px 14px}
  .foot b{font-size:13px;margin-top:2px}
  .fine{margin:4px 0 6px;font-size:11px;line-height:1.4}
  #fpvCard{display:flex;flex-direction:column;margin-top:0!important}
  #fpvWrap{flex:1;min-height:220px!important}
  #fpvImg{max-height:360px!important;width:100%;height:100%}
}
/* v11.0 sensor deck */
.deck{margin:10px 0;display:grid;grid-template-columns:repeat(8,minmax(0,1fr));gap:6px;font:11px/1.35 Consolas,monospace}
.deck div{background:#f2f6f9;border-radius:8px;padding:6px 8px;min-width:0;overflow:hidden}
.deck b{display:block;font-size:13px;color:#10293e;margin-top:3px;font-weight:600;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
@media(max-width:950px){.deck{grid-template-columns:repeat(4,minmax(0,1fr))}}
@media(max-width:650px){.deck{grid-template-columns:repeat(2,minmax(0,1fr))}}
/* v11.1 charts */
.charts canvas{box-shadow:inset 0 0 0 1px #e3edf3}
/* v12.0 one-page compact console (single viewport, no scroll) */
html,body{height:100%}
body{overflow:hidden}
.backdrop,body::before{display:none!important}
main{height:calc(100vh - 54px);max-width:1600px;margin:0 auto;padding:4px 10px 6px;display:flex;flex-direction:column;gap:6px;overflow:hidden}
.status{margin:0;padding:6px 10px;min-height:0;border-radius:10px}
.status strong{font-size:14px}.status .sub{font-size:11px}
.grid{flex:1 1 46%;min-height:0;display:grid;grid-template-columns:1.05fr 1.05fr .95fr .95fr;grid-template-rows:minmax(0,1fr);gap:6px}
.grid>*{min-height:0;min-width:0;overflow:hidden}
.card{padding:6px 8px;border-radius:10px}
.card h2{font-size:12px;margin:0}
#fpvCard{display:flex;flex-direction:column}
#fpvWrap{min-height:0!important;height:100%;flex:1;margin-top:2px!important}
#fpvImg{max-height:100%!important;max-width:100%;height:auto}
.instruments{gap:4px}
.sky{margin:0;flex:1;min-height:0}.sky svg{height:100%;max-height:120px}
.stats{margin:0;gap:2px}.stats .num{font-size:14px}
.motors{margin-top:4px;gap:4px}.motor{padding:3px 4px}.motor b{font-size:11px}
.commands{gap:4px}
.commands .row{margin:0}
.commands .pad{gap:3px}
.commands .pad button{padding:3px 0;font-size:10px;line-height:1.15;min-height:0}
.commands .pad button kbd,.commands .pad .center svg{display:none}
.commands .center{font-size:9px}
.commands .hint,.power .hint{display:none}
.power{gap:4px}
.gauge{min-height:0!important;gap:6px;flex:1}
.gkeys{gap:3px}.gkeys button{min-height:0!important;padding:3px;font-size:10px}.gkeys button kbd{display:none}
.gkeys .read{font-size:22px}.gkeys .sub{font-size:9px}
.pair button{padding:3px 4px;font-size:10px}.unlock{min-height:0!important;padding:4px;font-size:11px}
.foot,.fine{display:none!important}
.deck{margin:0;gap:4px;grid-template-columns:repeat(8,minmax(0,1fr));font-size:9px;flex:0 0 auto}
.deck div{padding:2px 4px;border-radius:6px}.deck b{font-size:10px;margin-top:0}
.charts{flex:1 1 40%;min-height:0;display:grid;grid-template-columns:1.35fr 1fr;grid-template-rows:auto 14px 1fr;gap:2px 8px;padding:6px 8px}
.charts .row{margin:0;grid-row:1}
.charts .row:nth-of-type(2){grid-column:2;grid-row:1;margin-left:0}
#trend{grid-column:1;grid-row:2/4;width:100%!important;height:100%!important;min-height:0}
#trail{grid-column:2;grid-row:2/4;width:100%!important;height:100%!important;max-width:none!important;min-height:0}
#charts{overflow:hidden}
#banner{position:fixed;top:54px;left:0;right:0;z-index:99;display:none;background:#c81e1e;color:#fff;font:700 20px/1.4 "Microsoft YaHei UI","Microsoft YaHei",sans-serif;text-align:center;padding:10px 14px;box-shadow:0 4px 16px rgba(0,0,0,.4);letter-spacing:.5px}
#hud{position:absolute;inset:0;pointer-events:none;font:700 12px Consolas,monospace;color:#eaffff;text-shadow:0 1px 2px #000,0 0 6px rgba(0,0,0,.85)}
#hud .hudCross{position:absolute;left:50%;top:50%;width:28px;height:28px;margin:-14px 0 0 -14px;border:1px solid rgba(120,255,190,.9);border-radius:50%}
#hud .hudCross:before,#hud .hudCross:after{content:"";position:absolute;background:rgba(120,255,190,.9)}
#hud .hudCross:before{left:50%;top:-8px;width:1px;height:44px;margin-left:-.5px}
#hud .hudCross:after{top:50%;left:-8px;height:1px;width:44px;margin-top:-.5px}
#hud .hudAlt{position:absolute;left:8px;top:6px;font-size:15px}
#hud .hudBat{position:absolute;right:8px;top:6px;font-size:15px}
#hud .hudWarn{position:absolute;left:50%;bottom:8px;transform:translateX(-50%);background:rgba(200,30,30,.88);padding:2px 8px;border-radius:6px;display:none;font-size:13px;white-space:nowrap}
.arch{flex:0 0 auto;display:flex;align-items:center;gap:6px;padding:4px 8px;border-radius:8px;min-height:0}
.arch .tiny{flex:1;min-width:0;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.arch select{font-size:11px;padding:2px 4px;max-width:260px;border-radius:6px;border:1px solid #b9cad6;background:#fff;color:#1f3a52}
.arch button{font-size:11px;padding:3px 8px}
@media(max-width:950px){.grid{grid-template-columns:1.2fr 1fr;grid-template-rows:1fr 1fr}.deck{grid-template-columns:repeat(4,minmax(0,1fr))}.charts{grid-template-columns:1fr}.charts .row:nth-of-type(2){grid-column:1;grid-row:1}}
</style></head>
<body><div id="idban" style="display:none;position:fixed;top:0;left:0;right:0;z-index:9999;background:#6d28d9;color:#fff;font:700 20px system-ui;text-align:center;padding:8px 4px"></div>
<header><div class="top"><div class="flex"><div class="brand">R7<span>i</span><i>G6</i></div><div class="name">飞行控制台</div></div>
<div class="pills"><div class="badge" id="link"><i class="dot"></i><span id="linkText">连接中</span></div><div class="badge mono" id="hz">— Hz</div><div class="badge mono" id="vb">— V</div></div></div></header>
<div id="banner" role="alert" aria-live="assertive"></div>
<main>
<section class="status" id="status"><div class="flex"><i class="lamp"></i><div aria-live="polite"><strong id="headline">正在读取飞控</strong><div class="sub" id="info">未解锁，等待实时回传</div><div id="fault"></div></div></div><button id="stop">■ 急停 <kbd>空格</kbd></button></section>
<div class="grid">
<section class="card" id="fpvCard">
<div class="row"><h2>实时图传 · FPV</h2><div class="row" style="gap:6px"><span class="tiny" id="fpvSt">图传连接中</span><button id="fpvToggle" style="font-size:12px;padding:4px 9px">关闭</button><button onclick="window.open('/cam')" style="font-size:12px;padding:4px 9px">全屏</button></div></div>
<div id="fpvWrap" style="margin-top:8px;background:#09111d;border-radius:10px;overflow:hidden;min-height:140px;display:flex;align-items:center;justify-content:center;position:relative"><img id="fpvImg" style="max-width:100%;max-height:260px;object-fit:contain;display:block" alt="R7i FPV"><div id="hud" aria-hidden="true"><div class="hudCross"></div><div class="hudAlt" id="hudAlt">—</div><div class="hudBat" id="hudBat">— V</div><div class="hudWarn" id="hudWarn"></div></div></div>
<div class="row" style="margin-top:8px;gap:6px;flex-wrap:wrap"><span class="tiny" id="visHud">视觉定位: 待命</span><button id="visToggle" style="font-size:11px;padding:3px 8px">视觉锚定: 关</button><button id="rthBtn" style="font-size:11px;padding:3px 9px;background:#1d4ed8;color:#fff;border:0">一键返航 (R)</button></div>
</section>
<section class="card instruments">
<div class="row"><h2>实时姿态</h2><span class="pill" id="imu">等待 IMU</span></div>
<div class="sky">
<svg viewBox="0 0 330 224" role="img" aria-label="姿态仪">
<defs><clipPath id="scope"><circle cx="165" cy="112" r="93"/></clipPath></defs>
<circle cx="165" cy="112" r="101" stroke="#49657a" fill="#0c2334"/><g clip-path="url(#scope)"><g id="horizon">
<rect x="-110" y="-230" width="550" height="342" fill="#237ca3"/><rect x="-110" y="112" width="550" height="342" fill="#725d50"/>
<path d="M-100 112H430" stroke="#e2f2fb" stroke-width="2"/><g stroke="#e2f2fb" stroke-width="1.3"><path d="M138 82h54m-41 15h28m-41 45h54m-41 -15h28m-41 -75h54m-41 15h28m-41 105h54m-41 -15h28"/></g>
<g fill="#edf8ff" font-family="Consolas" font-size="10" text-anchor="end"><text x="133" y="85">10</text><text x="133" y="55">20</text><text x="133" y="145">10</text><text x="133" y="175">20</text></g>
</g></g>
<path d="M165 23l-6 10h12Z" fill="#fff"/><path d="M85 112h44l10 9m106-9h-44l-10 9m-40-9h9l5-5 5 5h9" fill="none" stroke="#ffdf6f" stroke-width="4" stroke-linejoin="round" stroke-linecap="round"/>
</svg><span class="axis">ROLL</span><span class="axis r">PITCH</span></div>
<div class="stats"><div><span class="tiny">横滚</span><div class="num" id="roll">—</div></div><div><span class="tiny">俯仰</span><div class="num" id="pitch">—</div></div><div><span class="tiny">偏航速率</span><div class="num" id="yaw">—</div></div></div>
<div><div class="motors" id="motors"></div>
<div class="row" style="margin-top:10px"><span class="tiny" id="sleepInfo">停稳 45 秒后静默待机，长按解锁时自动唤醒电调</span></div></div>
</section>
<section class="card commands">
<div class="row"><h2>方向控制</h2><span class="pill">松开回正</span></div>
<div class="pad">
<button data-key="KeyQ"><kbd>Q</kbd><br>左转</button><button data-key="KeyW"><kbd>W</kbd><br>前进</button><button data-key="KeyE"><kbd>E</kbd><br>右转</button>
<button data-key="KeyA"><kbd>A</kbd><br>向左</button><div class="center"><svg viewBox="0 0 40 44"><path d="M20 2L36 39 20 31 4 39Z" fill="#137a99"/><path d="M20 9v19" stroke="white" stroke-width="2"/></svg>机头</div><button data-key="KeyD"><kbd>D</kbd><br>向右</button>
<span></span><button data-key="KeyS"><kbd>S</kbd><br>后退</button>
</div>
<div class="hint" id="directions">方向以机头为准。横滚、俯仰自动回平，偏航控制转速。松键后仍可能漂移。</div>
<div class="pair"><button id="practice">练习按键</button><button id="zero" disabled>重校零偏</button></div>
<button id="arm" class="unlock" disabled>长按 Enter（或本按钮）1 秒解锁</button>
</section>
<section class="card power">
<div class="row"><h2>高度控制</h2><span class="pill">一键起飞</span></div>
<div class="gauge"><div class="track"><i id="fill"></i><span></span><b id="actual"></b></div><div class="gkeys">
<button data-key="ArrowUp"><kbd>↑</kbd>升高</button>
<div><div class="read"><span id="throttle">0</span><small>cm</small></div><div class="sub">实测高度 <span id="mean">—</span></div></div>
<button data-key="ArrowDown"><kbd>↓</kbd>降低</button>
</div></div>
<div class="pair"><button id="takeoff" style="background:#0a7c5a;color:#fff;border:0" disabled><kbd style="background:#085f45;color:#fff;border-color:#26a67e">Enter</kbd> 一键起飞</button><button id="land" disabled><kbd>L</kbd> 平稳降落</button></div>
<div class="hint">纯键盘操控：<b>长按 Enter 1 秒</b>解锁 → 再按 <b>Enter</b> 一键起飞 50 cm → <b>↑/↓</b> 调高度 → <b>L</b> 平稳降落 → <b>空格</b>急停。</div>
<div class="sub" id="ack">等待操控回执</div>
</section>
</div>
<section class="card foot">
<div><span class="tiny">控制模式</span><b id="mode">自稳 · 手动油门</b></div>
<div><span class="tiny">偏航角速度环</span><b id="yp">—</b></div>
<div><span class="tiny">向下测距 · 仅监测</span><b id="tof">—</b></div>
<div><span class="tiny">光流 · 仅监测</span><b id="flow">—</b></div>
<div><span class="tiny">黑匣子 · 逐帧循环记录</span><b id="bb">等待记录</b></div>
</section>
<section class="card deck" id="deck">
<div><span class="tiny">估高 / ToF</span><b id="dkAlt">—</b></div>
<div><span class="tiny">光流 dx / dy / Q</span><b id="dkFlow">—</b></div>
<div><span class="tiny">姿态 R / P / Y</span><b id="dkAtt">—</b></div>
<div><span class="tiny">电压 / 油门</span><b id="dkPow">—</b></div>
<div><span class="tiny">4 路 rpm</span><b id="dkRpm">—</b></div>
<div><span class="tiny">电调 age(ms)</span><b id="dkEsc">—</b></div>
<div><span class="tiny">链路 rtt/hz/drops/连接</span><b id="dkLink">—</b></div>
<div><span class="tiny">保护 / 故障</span><b id="dkProt">—</b></div>
</section>
<section class="card charts" id="charts">
<div class="row"><h2>实时趋势 · 近 12 秒</h2><span class="tiny" id="chartSt">高度 / 光流 / 姿态 / 油门</span></div>
<canvas id="trend" width="820" height="180" style="width:100%;height:auto;display:block;background:#f6f9fb;border-radius:8px"></canvas>
<div class="row" style="margin-top:10px"><h2>光流水平轨迹</h2><button id="trailClear" style="font-size:12px;padding:4px 9px">清空轨迹</button></div>
<canvas id="trail" width="420" height="300" style="width:100%;max-width:420px;height:auto;display:block;background:#0c2334;border-radius:8px"></canvas>
</section>
<section class="card arch" id="arch">
<span class="tiny" id="archSt">本地存档：准备中…</span>
<select id="archSel" aria-label="选择飞行趟"><option value="all">全部趟（0）</option></select>
<button id="archExp">导出黑匣子 CSV</button>
<button id="archTele">导出长时遥测 CSV</button>
<button id="alTog" title="续航实测时可关闭自动缓降">低电自动降落：开</button>
</section>
<div class="fine">首次带动力测试请用固定试验架，远离桨盘，勿手持。切换窗口、页面失焦或通信超时会触发停机。恢复连接后需重新解锁。<span id="logLink"></span></div>
</main>
<script>
'use strict';
const $=id=>document.getElementById(id),text=(id,v)=>{$(id).textContent=v};
const local=true,token='';
const keys=new Set(),fingers=new Map(),buttons=[...document.querySelectorAll('[data-key]')];
const directions=buttons.map(b=>b.dataset.key);
const motors=['M1 前左 ↻','M2 前右 ↺','M3 后左 ↺','M4 后右 ↻'];
$('motors').innerHTML=motors.map((m,i)=>`<div class="motor"><div class="row"><span>${m}</span><b id="m${i}">—</b></div><i id="bar${i}"></i></div>`).join('');
let state=null,at=-1e9,rtt=0,good=0,gen=0,owner=0,seq=0,armedAt=0,throttle=0,ackAt=0;
let airborne=false,targetCm=50,landing=false;
const cmToCmd=cm=>Math.round(420+(Math.max(12,Math.min(90,cm))*10-120)*560/1880);
let arming=false,practice=false,holding=null,busy=false,polling=false,note='',noteUntil=0,confirmStop=false;
let lastFrame=performance.now(),zeroAt=-1,zeroTime=0,stopBusy=false,readyAt=0;
const has=k=>keys.has(k)||[...fingers.values()].includes(k);
const fresh=()=>performance.now()-at<1500;
const enabled=()=>practice||!!(owner&&seq>0&&fresh()&&!recovering&&!state?.linkStage);
const ready=()=>!practice&&!arming&&!owner&&!confirmStop&&zeroAt<0&&fresh()&&good>=4&&state&&state.guard===6&&!state.arm&&state.mode===0&&state.imu&&state.still&&!state.cal&&state.yp>0&&!state.block&&!state.saving&&!state.d.some(Boolean)&&!state.rpm.some(Boolean)&&state.thr===0;
const zeroReady=()=>!practice&&!arming&&!owner&&!confirmStop&&fresh()&&state?.guard===6&&!state.arm&&!state.mode&&!state.cal&&!state.saving&&!state.d.some(Boolean)&&!state.rpm.some(Boolean)&&zeroAt<0;
function message(msg,ms=4000){note=msg;noteUntil=performance.now()+ms}
function clear(){keys.clear();fingers.clear();throttle=0;airborne=false;landing=false;buttons.forEach(b=>b.classList.remove('down'))}
function faults(f){return ['IMU 异常','操控失联','倾角过大','低电压或电压数据失效','偏航过速','控制超时','电机停转','起飞中止，检查地面静置和测距恢复'].filter((x,i)=>f&(1<<i)).join('、')}
let ws=null,wsOk=false,wsQ=[],wsStateCb=null;
function wsConnect(){
  if(ws&&(ws.readyState===0||ws.readyState===1))return;
  try{ws=new WebSocket('ws://'+location.hostname+':82/ws')}catch(e){wsOk=false;setTimeout(wsConnect,1500);return}
  ws.onopen=()=>{wsOk=true};
  ws.onmessage=ev=>{
    let d;try{d=JSON.parse(ev.data)}catch(e){return}
    if(d&&d.ver!==undefined){const cb=wsStateCb;wsStateCb=null;if(cb){clearTimeout(cb.t);cb.res(d)}return}
    let q=null;
    if(d&&d.seq!==undefined){const i=wsQ.findIndex(x=>x.seq===(d.req??d.seq));if(i<0)return;q=wsQ.splice(i,1)[0]}
    else q=wsQ.shift();
    if(q){clearTimeout(q.t);q.res(d)}
  };
  ws.onclose=()=>{wsOk=false;if(wsStateCb){clearTimeout(wsStateCb.t);const c=wsStateCb;wsStateCb=null;c.rej(Error('WS断开'))}while(wsQ.length){const q=wsQ.shift();clearTimeout(q.t);q.rej(Error('WS断开'))}setTimeout(wsConnect,1500)};
  ws.onerror=()=>{wsOk=false};
}
function wsCallState(limit){
  return new Promise((res,rej)=>{
    if(!wsOk||!ws||ws.readyState!==1)return rej(Error('WS未连接'));
    if(wsStateCb)return rej(Error('WS忙'));
    const q={res,rej,t:0};wsStateCb=q;
    q.t=setTimeout(()=>{if(wsStateCb===q){wsStateCb=null;wsOk=false;try{ws.close()}catch(e){}}rej(Error('WS超时'))},limit||350);
    try{ws.send('T')}catch(e){if(wsStateCb===q)wsStateCb=null;clearTimeout(q.t);rej(e)}
  });
}
function wsCall(payload,limit){
  return new Promise((res,rej)=>{
    if(!wsOk||!ws||ws.readyState!==1)return rej(Error('WS未连接'));
    const q={res,rej,t:0,seq:-1};
    const pp=payload.split(' ');if(pp.length>2&&pp[0]==='S')q.seq=Number(pp[2]);
    q.t=setTimeout(()=>{const i=wsQ.indexOf(q);if(i>=0)wsQ.splice(i,1);wsOk=false;try{ws.close()}catch(e){};rej(Error('WS超时'))},limit||350);
    wsQ.push(q);try{ws.send(payload)}catch(e){const i=wsQ.indexOf(q);if(i>=0)wsQ.splice(i,1);clearTimeout(q.t);rej(e)}
  });
}
wsConnect();
function unpackPilot(s){
  const fields=('guard boot tick challenge ack arm mode thr vb hz f imu still cal quiet waking yp roll pitch yaw gy d rpm escAgeMs '+
    'tof rs rn tofRaw tofAge nearStable fx fy fn fq flowAge flowOk altOn posOn altAct posAct altEst baroMm px py '+
    'low al alEn bb frames why zeroAt drops dt late sat bp idx idr idt linkStage stickMs stations').split(' ');
  if(!s||typeof s.ver!=='string'||typeof s.block!=='string'||!Array.isArray(s.t6)||s.t6.length!==fields.length)
    throw Error('飞行台版本不匹配，请刷新');
  const out={ver:s.ver,block:s.block};
  fields.forEach((key,i)=>{
    const v=s.t6[i];
    if(['d','rpm','escAgeMs'].includes(key)?!(Array.isArray(v)&&v.length===4&&v.every(Number.isFinite)):!Number.isFinite(v))
      throw Error('遥测字段异常 '+key);
    out[key]=v;
  });
  if(out.guard!==6||!out.boot||!Number.isInteger(out.tick))throw Error('飞控状态异常');
  return out;
}
async function api(path,data=null,limit=350,ctl=null){
  if(wsOk&&path==='state')return unpackPilot(await wsCallState(limit||350));
  if(wsOk&&path==='stick'&&data)return wsCall('S '+data.lease+' '+data.seq+' '+data.tick+' '+data.thr+' '+data.r+' '+data.p+' '+data.y,limit||900);
  const controller=ctl||new AbortController(),timer=setTimeout(()=>controller.abort(),limit);
  try{
    const options={cache:'no-store',signal:controller.signal,redirect:'error',headers:{}};
    if(local)options.headers['X-Console']=token;
    if(data!==null){options.method='POST';options.body=new URLSearchParams(data)}
    const res=await fetch('/api/'+(path==='state'?'pilot-state':path),options);
    if(!res.ok)throw Error('HTTP '+res.status);
    const decoded=await res.json();
    return path==='state'?unpackPilot(decoded):decoded;
  }finally{clearTimeout(timer)}
}
function accept(s,start){
  if(s.guard!==6||!Number.isInteger(s.tick)||!s.boot||!Array.isArray(s.d)||s.d.length!==4||!Array.isArray(s.rpm)||s.rpm.length!==4||![s.roll,s.pitch,s.gy,s.hz,s.vb].every(Number.isFinite))throw Error('固件或数据不匹配');
  if(state&&s.boot!==state.boot){good=0;cancelHold();if(owner)throw Error('飞控已重启')}
  if(state&&state.boot===s.boot&&(((s.tick-state.tick)>>>0)>2147483647||s.tick===state.tick))throw Error('回传过期');
  const now=performance.now();rtt=Math.round(now-start);
  if(rtt>1200)message('Wi-Fi 波动 '+rtt+'ms（不断桨继续飞）',600);
  if(rtt<260&&now-at<900)good=Math.min(good+1,20); else if(rtt<600&&now-at<900)good=Math.max(good-1,0); else good=0;  // v12.36: one jittery sample costs 1 (not reset); >600ms or stale still drains
  at=now;state=s;if(practice&&s.arm){clear();practice=false}
  if(confirmStop&&!s.arm&&!s.mode&&!s.thr&&!s.d.some(Boolean)&&!s.rpm.some(Boolean)){confirmStop=false;message('已确认四路输出及转速归零')}
  if(zeroAt>=0&&s.zeroAt!==zeroAt&&s.imu&&s.still){zeroAt=-1;message('零偏已重新校准')}
  if(zeroAt>=0&&now-zeroTime>8000){zeroAt=-1;message('校准尚未通过，请检查振动和 IMU')}
}
function groundChecks(s){
  if(s.tofRaw===undefined)return '';
  let z=!s.rn?'测距未采样':s.tofAge>100?'测距过期 '+s.tofAge+' ms':
    s.rs!==0?'测距状态 '+s.rs:s.tofRaw<=0?'测距无效 '+s.tofRaw+' mm':
    s.tofRaw<15?(s.nearStable?'已确认近地':'等待近地稳定')+'（原始 '+s.tofRaw+' mm）':
    s.tofRaw>=90?'测距超出起飞范围 '+s.tofRaw+' mm':'测距 '+s.tofRaw+' mm';
  let q=!s.fn?'光流未采样':s.flowAge>40?'光流过期 '+s.flowAge+' ms':
    s.flowOk?'光流 Q '+s.fq:s.fq<25?'光流偏低 Q '+s.fq:'光流未连续 Q '+s.fq;
  return z+'  ·  '+q;
}
function render(){
  const s=state,live=fresh()&&s,control=enabled(),now=performance.now();
  {const bn=$("idban");if(bn){let m="";if(live&&s&&s.idx!==undefined){const st=s.idx&3,rs=(s.idx>>2)&15,sec=s.idt|0;if(st==1)m="⏳ 测试准备中 "+sec+"s（保持悬停不动）";else if(st==2)m="▶ 测试激励中 "+sec+" / 34 s（保持不动）";else if(st==3&&rs==10)m="✅ 测试完成！可以降落";else if(st==3)m="⛔ 测试已中止（原因 "+rs+"）→ 落地、上锁、再解锁重来";}if(m){bn.style.display="block";bn.textContent=m}else bn.style.display="none";}}
  $('link').className='badge '+(live?'ok':'bad');text('linkText',live?rtt+' ms':'等待连接');
  text('hz',live?s.hz+' Hz':'— Hz');text('vb',live?(s.vb/1000).toFixed(2)+' V':'— V');
  let h='正在连接无人机',detail='请确认已连接热点 R7i-Drone（免密码）',style='';
  if(practice){h='按键练习 · 不发送操控';detail='仪表仍显示实机数据。退出练习后油门清零。';style='practice'}
  else if(confirmStop){h='等待停转回传';detail='若电机仍在转，远离桨盘并安全断电';style='bad'}
  else if(live&&s.arm&&s.linkStage>=2){h='机载保护降落';detail=['','','等待超时 · 起点定位不可用','定位或测距未恢复','电量不足'][s.linkStage]||'等待触地确认';style='bad'}
  else if(owner&&(recovering||s?.linkStage===1)){h=live&&s.linkStage===1?'飞控保持悬停目标':'通信中断 · 正在尝试重连';detail=live?'正在确认链路，方向已回中':'暂无新回传，无法确认飞机状态';style='bad'}
  else if(!live){style='bad';if(s)h='失去回传 · 飞行状态未知'}
  else if(owner){h=landing?'降落中 · 等待飞控确认':seq?'已解锁':'正在核对零油门';detail=s.sat?'输出受限，减小指令幅度':'点 Enter 起飞(50cm) · WASD 前后左右 · ↑↓ 调高 · Q/E或←→ 偏航 · L 降落 · 空格急停';style='flying'}
  else if(arming){h='正在申请控制权';detail='保持零油门'}
  else if(s.arm){h='其他页面正在操控';detail='本页只读，仍可急停';style='bad'}
  else if(s.saving){h='正在保存黑匣子';detail='保持供电，保存完成后可继续'}
  else if(zeroAt>=0||s.cal){h='正在重校陀螺仪';detail='请水平放稳，等待零偏更新'}
  else if(s.block){h=s.block;detail='已锁定 · '+(groundChecks(s)||'条件满足后自动重新检查')}
  else if(ready()){h=s.quiet?'已静音就绪 · 长按解锁':'自检通过 · 已锁定';detail='确认桨盘周围无人，直接长按解锁 1 秒（静音态自动唤醒）。';style='ok'}
  else {h='正在检查通信';detail='等待连续低延迟回传 '+Math.min(good,4)+' / 4'}
  if(noteUntil>now&&!practice&&!confirmStop&&!owner)detail=note;
  text('headline',h);text('info',detail);$('status').className='status '+style;
  text('fault',live&&s.f?(s.arm?'告警 · ':'上次保护 · ')+faults(s.f):'');
  $('arm').disabled=!ready();$('practice').disabled=!!(owner||arming||confirmStop||s?.arm)&&!practice;
  const sleepBtn=$('sleep');if(sleepBtn)sleepBtn.disabled=true;
  text('sleepInfo',!live?'等待连接':s.quiet?'已静音待机（无滴滴声）':s.waking?'正在唤醒电调':s.arm?'已解锁，静默不可用':'闲置 20 秒自动静音');
  text('practice',practice?'退出练习':'练习按键');$('zero').disabled=!zeroReady();
  buttons.forEach(b=>{b.disabled=!control;b.classList.toggle('down',control&&has(b.dataset.key))});
  $('takeoff').disabled=!control||airborne;
  $('land').disabled=!(owner||practice)||!airborne||landing;
  text('throttle',airborne?(landing?'降落':Math.round(targetCm)):'0');
  $('fill').style.height=(airborne?Math.min(100,targetCm/90*100):0)+'%';
  const curCm=live&&s.altEst>0?(s.altEst/10).toFixed(0)+' cm':(live&&s.tof>0?(s.tof/10).toFixed(0)+' cm':'—');
  text('mean',curCm);$('actual').style.bottom=Math.min(98,live&&s.altEst>0?(s.altEst/900*100):0)+'%';
  text('ack',practice?'模拟输入 · 不送出':owner?'回执 #'+seq+' · '+Math.round(now-ackAt)+' ms 前':live?'电机转速单位为 RPM':'回传中断');
  text('imu',live?(s.imu?(s.still?'IMU 已静置':'IMU 在线'):'IMU 校准中'):'IMU 离线');
  $('horizon').setAttribute('transform',live?`rotate(${-s.roll} 165 112) translate(0 ${3*s.pitch})`:'');
  $('horizon').style.opacity=live?1:.2;
  for(const [id,key,unit] of [['roll','roll','°'],['pitch','pitch','°'],['yaw','gy','°/s']])text(id,live?s[key].toFixed(1)+unit:'—');
  motors.forEach((_,i)=>{text('m'+i,live&&!s.quiet&&!s.waking?s.rpm[i]:'—');$('bar'+i).style.width=live?s.d[i]/10+'%':'0'});
  text('yp',!live?'—':s.yp>0?'已启用 · P '+s.yp.toFixed(2):'未启用');
  text('tof',live?(s.altEst!==undefined?'融合 '+s.altEst+' mm · 测距 '+(s.tof>0?s.tof:'—')+' / 气压 '+(s.baroMm!==undefined?s.baroMm:'—'):(s.tof>0?s.tof+' mm':'无有效距离')):'—');
  text('flow',live&&s.fn>0?'质量 '+s.fq+' · '+s.fx+' / '+s.fy:'等待数据');
  text('bb',live?(s.saving?'保存中':s.frames?(s.saved?'已保存 ':'')+s.frames+' 帧':'等待记录'):'—');
  text('mode',practice?'离线按键练习':(live&&s.altOn&&s.posOn?'光流定点 + 串级定高':live&&s.altOn?'纯水平悬停 · 串级定高':'自稳 · 手动油门'));
  // v11.0 sensor deck (all values from /api/state; rtt measured locally by fetch round-trip)
  text('dkAlt',live?((s.altEst!==undefined?s.altEst:'—')+' / '+(s.tof>0?s.tof:s.rn&&s.tofRaw!==undefined?(s.nearStable?'近地原始 ':'无效 ')+s.tofRaw:'—')+' mm'):'—');
  text('dkFlow',live&&s.fn>0?(s.fx+' / '+s.fy+' / '+s.fq):'—');
  text('dkAtt',live?(s.roll.toFixed(1)+' / '+s.pitch.toFixed(1)+' / '+s.yaw.toFixed(0)+'°'):'—');
  text('dkPow',live?((s.vb/1000).toFixed(2)+'V / '+s.thr):'—');
  text('dkRpm',live&&!s.quiet&&!s.waking?s.rpm.join(' '):'—');
  text('dkEsc',live&&s.escAgeMs?s.escAgeMs.join(' '):'—');
  text('dkLink',live?(Math.round(rtt)+'ms / '+s.hz+'Hz / '+(s.drops||0)+' / '+(s.stations!==undefined?s.stations:'—')):'—');
  text('dkProt',live?((s.block?s.block:'')+(s.f?((s.block?' · ':'')+faults(s.f)):'')||(s.arm?'飞行中':'正常')):'—');
  const hw=$('hudWarn'),hb=$('hudBat');
  text('hudAlt',live&&s.altEst!==undefined?s.altEst+' mm':'—');
  if(hb){hb.textContent=live?(s.vb/1000).toFixed(2)+' V':'— V';hb.style.color=live&&s.vb<3050?'#ff7b7b':'#eaffff';}
  if(hw){const wm=live?(s.al?'⚠ 低电自动缓降':(s.vb<3050?'⚠ 低电请降落':(s.block?'⚠ '+s.block:''))):'';hw.style.display=wm?'block':'none';hw.textContent=wm;}
  const atg=$('alTog');if(atg&&live)atg.textContent='低电自动降落：'+(s.alEn?'开':'关');
  updateBanner(live?s:null,live,now);
  pushChartSamples(live?s:null); drawCharts();
  if(live){teleTick(s,now);archWatch(s);}
}
// v11.1: live trend curves + optical-flow XY trail (native canvas, no external assets, reuses existing state updates)
const chartBuf=[]; const trailBuf=[]; let chartLast=0, trailLast=0, trailArmed=false;
function resetTrail(){trailBuf.length=0;}
function pushChartSamples(s){
  if(!s)return; const now=performance.now();
  if(s.arm&&!trailArmed){resetTrail();trailArmed=true;} if(!s.arm)trailArmed=false;
  if(now-chartLast>100){chartLast=now;chartBuf.push({t:now,alt:s.altEst,tof:s.tof>0?s.tof:null,roll:s.roll,pitch:s.pitch,yaw:s.yaw,thr:s.thr});const cut=now-12000;while(chartBuf.length&&chartBuf[0].t<cut)chartBuf.shift();}
  if(s.arm&&now-trailLast>100&&Number.isFinite(s.px)&&Number.isFinite(s.py)){trailLast=now;const last=trailBuf[trailBuf.length-1];if(!last||Math.hypot(s.px-last.x,s.py-last.y)>0.01)trailBuf.push({x:s.px,y:s.py});if(trailBuf.length>1200)trailBuf.shift();}
}
function drawCharts(){
  const cv=$('trend'); if(!cv||!cv.getContext)return; const g=cv.getContext('2d'),W=cv.width,H=cv.height,now=performance.now(),t0=now-12000;
  g.clearRect(0,0,W,H); g.font='11px Consolas'; g.lineWidth=1.5;
  const strips=[{label:'ALT/TOF mm',min:0,max:500,keys:[['alt','alt','#1483b5'],['tof','tof','#00a878']]},{label:'R/P/Y deg',min:-45,max:45,keys:[['roll','roll','#e07b39'],['pitch','pitch','#8e4ec6'],['yaw','yaw','#d03a4a']]},{label:'THR',min:0,max:1000,keys:[['thr','thr','#0f766e']]}];
  const padL=76,padR=8,top=6, sh=(H-top*2)/strips.length;
  strips.forEach((st,i)=>{const y0=top+i*sh; g.strokeStyle='#dce7ee'; g.strokeRect(padL,y0,W-padL-padR-2,sh-6); g.fillStyle='#51697b'; g.fillText(st.label,4,y0+sh/2+4);
    const zeroY=y0+(sh-6)*(1-(0-st.min)/(st.max-st.min));
    g.beginPath(); g.moveTo(padL,zeroY); g.lineTo(W-padR-2,zeroY); g.strokeStyle='#b9cad6'; g.stroke();
    st.keys.forEach(([k,prop,col])=>{g.strokeStyle=col;g.beginPath();let first=true;for(const p of chartBuf){if(p[prop]===null||p[prop]===undefined)continue;const x=padL+(W-padL-padR-4)*((p.t-t0)/12000);const vy=Math.max(st.min,Math.min(st.max,p[prop]));const y=y0+(sh-6)*(1-(vy-st.min)/(st.max-st.min));if(first){g.moveTo(x,y);first=false}else g.lineTo(x,y);}g.stroke();});
  });
  const tv=$('trail'); if(!tv||!tv.getContext)return; const tg=tv.getContext('2d'),TW=tv.width,TH=tv.height,cx=TW/2,cy=TH/2,sc=(Math.min(TW,TH)/2-14)/1.0;
  tg.clearRect(0,0,TW,TH); tg.strokeStyle='#1f3a52'; tg.lineWidth=1; for(const d of [-1,0,1]){tg.beginPath();tg.moveTo(cx+d*sc,8);tg.lineTo(cx+d*sc,TH-8);tg.stroke();tg.beginPath();tg.moveTo(8,cy+d*sc);tg.lineTo(TW-8,cy+d*sc);tg.stroke();}
  tg.strokeStyle='#3e6a8a'; tg.setLineDash([5,4]); tg.beginPath(); tg.arc(cx,cy,0.5*sc,0,Math.PI*2); tg.stroke(); tg.setLineDash([]);
  tg.fillStyle='#8fb3cc'; tg.font='11px Consolas'; tg.fillText('0.5 m',cx+0.5*sc+4,cy-4); tg.fillText('X->',TW-28,cy-6); tg.fillText('Y^',cx+6,14);
  if(trailBuf.length){tg.strokeStyle='#38bdf8';tg.lineWidth=2;tg.beginPath();trailBuf.forEach((p,i)=>{const x=cx+Math.max(-1.2,Math.min(1.2,p.x))*sc,y=cy-Math.max(-1.2,Math.min(1.2,p.y))*sc;i?tg.lineTo(x,y):tg.moveTo(x,y);});tg.stroke();const p=trailBuf[trailBuf.length-1],x=cx+Math.max(-1.2,Math.min(1.2,p.x))*sc,y=cy-Math.max(-1.2,Math.min(1.2,p.y))*sc;tg.fillStyle='#f43f5e';tg.beginPath();tg.arc(x,y,5,0,Math.PI*2);tg.fill();}
  else {tg.fillStyle='#5d7d96'; tg.fillText('unlock & fly to record XY trail',12,TH-12);}
}
$('trailClear').onclick=()=>{resetTrail();drawCharts();};
async function poll(){
  if(polling||owner||arming||document.hidden)return;
  polling=true;const mine=gen,start=performance.now();
  try{
    const s=await api('state',null,900);
    if(mine===gen&&!owner&&!arming)accept(s,start);
  }catch(e){if(mine===gen){good=Math.max(good-1,0);cancelHold();if(!fresh())message('等待有效遥测 · '+e.message,800)}}
  finally{polling=false;render()}
}
function cancelHold(){
  holding=null;$('arm').style.setProperty('--hold','0%');
}
// Releasing an interface is never a command to cut thrust.
function releaseConsole(reason){
  ++gen;cancelHold();clear();owner=0;seq=0;arming=false;practice=false;busy=false;good=0;tickRetry=0;
  stkR=stkP=stkY=0;urgentSend=false;recovering=false;probeCount=0;
  message(reason);render();
}
function emergencyStop(reason,source){
  if(!practice){
    confirmStop=true;
    if(!stopBusy){
      stopBusy=true;
      fetch('/api/stop?src='+source,{method:'POST',body:'',keepalive:true,headers:local?{'X-Console':token}:{}}).catch(()=>{}).finally(()=>stopBusy=false);
    }
  }
  releaseConsole(reason);
}
async function arm(){
  cancelHold();if(!ready()||performance.now()-at>240||document.hidden||!document.hasFocus())return;
  const mine=++gen;clear();arming=true;render();
  try{
    const start=performance.now();
    const res=await api('arm',{on:1,tick:state.tick,challenge:state.challenge},280);
    if(mine!==gen)return;
    if(!res.ok||!res.lease){arming=false;message(res.why||'解锁被拒绝');return}
    if(document.hidden||!document.hasFocus()||performance.now()-start>260)throw Error('页面失去控制');
    owner=res.lease;armedAt=ackAt=at=performance.now();seq=0;state.tick=res.tick;arming=false;
    pump();
  }catch(e){if(mine===gen)releaseConsole('未确认解锁，等待飞控状态')}
  finally{if(mine===gen)render()}
}
let pumpCtl=null,urgentSend=false,lastFullAt=0,tickRetry=0,stateBusy=false;
let stkR=0,stkP=0,stkY=0;
let recovering=false,probeCount=0,probeAt=0;
function suspendPilot(){
  // v12.40-rc27-pro: NEVER wipe held keyboard keys on a transient RF hiccup!
  recovering=true;probeCount=0;urgentSend=false;
}
// Probe with read-only state requests. Only resume this boot and command stream.
async function probePilot(mine,start){
  if(document.hidden||!document.hasFocus()||stateBusy)return false;
  const fs=await api('state',null,450);
  if(mine!==gen)return false;
  if(!fs||fs.boot!==state.boot||fs.guard!==6||fs.arm!==1||!Number.isInteger(fs.ack)||
      (fs.ack!==seq&&fs.ack!==seq+1)){
    releaseConsole('原控制会话已结束，等待状态确认');return false
  }
  const now=performance.now();
  if(!Number.isInteger(fs.tick)||((fs.tick-state.tick)|0)<=0||
     now-start>450||document.hidden||!document.hasFocus()){
    probeCount=0;return false
  }
  state=fs;seq=fs.ack;at=now;
  if(fs.linkStage>=2){releaseConsole('飞控已接管降落');return false}
  probeCount=1;probeAt=now;
  if(now-ackAt>=5000)return false;
  if(!landing){
    if(!Number.isInteger(fs.thr)||fs.thr<0||fs.thr>1000)return false;
    throttle=fs.thr;airborne=throttle>0;
    if(throttle>0&&throttle<420){landing=true;landAt=now}
    if(throttle>=420)targetCm=Math.max(15,Math.min(90,12+(throttle-420)*188/560));
  }
  return true;
}
function rampStick(cur,tgt,dt){
  const rate=Math.abs(tgt)>Math.abs(cur)?14.0:18.0;
  const step=rate*dt;
  if(Math.abs(tgt-cur)<=step)return tgt;
  return cur+(tgt>cur?step:-step);
}
async function pump(){
  if(!owner||busy)return;
  const start=performance.now(),mine=gen;
  if(start-ackAt>=5000){releaseConsole('重连超时，请核对机载保护状态');return}
  if(!recovering&&(document.hidden||!document.hasFocus()||start-ackAt>=650))suspendPilot();
  if(recovering){
    busy=true;
    try{if(!await probePilot(mine,start))return}
    catch(e){if(mine===gen)probeCount=0;return}
    finally{if(mine===gen)busy=false}
    if(mine!==gen)return;
  }
  const next=seq+1,first=seq===0;
  const neutral=first||landing||recovering||state?.linkStage===1;
  const rVal=neutral?0:Math.round(stkR*100)/100,pVal=neutral?0:Math.round(stkP*100)/100,yVal=neutral?0:Math.round(stkY*100)/100;
  const cmd={lease:owner,seq:next,tick:state.tick,thr:first?0:Math.round(throttle),r:rVal,p:pVal,y:yVal};
  busy=true;
  const ctl=new AbortController();pumpCtl=ctl;
  try{
    const s=await api('stick',cmd,600,ctl);
    if(mine!==gen)return;
    if(!s||!s.ok||!s.arm){
      if(s?.arm===0)releaseConsole('飞控已上锁');
      else suspendPilot();
      return
    }
    tickRetry=0;
    // v12.40-rc27-pro: 650ms tolerance matches firmware PilotLink12; never false-drop keys on 300ms RF jitter
    const now=performance.now();
    if(s.seq!==next||!Number.isInteger(s.tick)||now-start>=650||document.hidden||!document.hasFocus()){
      suspendPilot();return
    }
    seq=next;ackAt=at=now;rtt=Math.round(now-start);good=Math.min(good+1,20);
    if(state){state.linkStage=s.linkStage;state.td=s.td;state.arm=s.arm;state.altEst=s.altEst;state.tof=s.tof;state.f=s.f;state.tick=s.tick;if(s.vb)state.vb=s.vb;}
    if(s.linkStage>=2){releaseConsole('飞控已接管降落');return}
    if(recovering){recovering=false;probeCount=0}
    if(!stateBusy&&now-lastFullAt>2500){lastFullAt=now;stateBusy=true;
      api('state',null,500).then(fs=>{if(mine===gen&&fs&&fs.guard===6&&fs.arm&&state&&((fs.tick-state.tick)|0)>=0){state=fs;at=performance.now();}}).catch(()=>{}).finally(()=>{stateBusy=false;});
    }
  }catch(e){if(mine===gen&&!urgentSend)suspendPilot()}
  finally{if(mine===gen){busy=false;pumpCtl=null;render();if(urgentSend){urgentSend=false;pump()}}}
}
$('arm').addEventListener('pointerdown',e=>{
  if(e.button!==0||!e.isPrimary||!ready()||holding)return;
  e.preventDefault();holding={id:e.pointerId,start:performance.now()};
},{capture:true});
$('arm').addEventListener('pointerup',()=>cancelHold(),{capture:true});
$('arm').addEventListener('pointercancel',()=>cancelHold(),{capture:true});
function inAirNow(){   // v11.0: decide from real firmware state, not the fragile JS airborne flag
  return !!(state&&state.arm&&((Number(state.altEst)||0)>60||(state.tof>0&&state.tof>60)));
}
function softStopOrLand(src){
  if(owner&&(airborne||inAirNow())){
    if(!landing) doLand();
    message(src+'：平稳缓降中…（如遇卡桨按 Esc 紧急停桨）');
    return;
  }
  releaseConsole(src+' · 等待飞控状态');
}
$('stop').textContent='平稳降落（L）';
$('stop').onpointerdown=e=>{e.preventDefault();softStopOrLand('按钮降落')};
$('stop').onclick=e=>{if(e.detail===0)softStopOrLand('按钮降落')};
$('practice').onclick=()=>{if(owner||arming||confirmStop||state?.arm&&!practice)return;cancelHold();clear();practice=!practice;render()};
$('zero').onclick=async()=>{
  if(!zeroReady())return;
  cancelHold();zeroAt=state.zeroAt;zeroTime=performance.now();good=0;message('正在重校，请静置');render();
  try{const r=await api('zero',{});if(!r.ok)throw Error('busy')}catch(e){zeroAt=-1;message('重校请求未被确认')}
};
for(const b of buttons){
  b.onpointerdown=e=>{if(!enabled()||e.button!==0)return;e.preventDefault();b.setPointerCapture(e.pointerId);fingers.set(e.pointerId,b.dataset.key);render()};
  for(const ev of ['pointerup','pointercancel','lostpointercapture'])b.addEventListener(ev,e=>{fingers.delete(e.pointerId);render()});
}
function doTakeoff(){if(!enabled()||airborne)return;airborne=true;landing=false;targetCm=50;throttle=cmToCmd(50);message('已一键起飞，目标 50 cm，用 ↑/↓ 调高度');render()}
let landAt=0;
function doLand(){
  if((!owner&&!practice)||landing)return;
  keys.clear();fingers.clear();stkR=stkP=stkY=0;
  landing=true;airborne=true;throttle=380;landAt=performance.now();
  message('正在请求降落…');render();
  if(owner&&pumpCtl){try{pumpCtl.abort()}catch(e){}urgentSend=true}
}
$('takeoff').onclick=doTakeoff;
$('land').onclick=doLand;
function doRth(){fetch('/api/rth',{method:'POST'}).then(r=>r.json()).then(d=>{message(d.rth?'一键自动返航已启动（推杆或按 L 随时取消）':'自动返航已取消')}).catch(()=>{})}
$('rthBtn').onclick=doRth;
$('visToggle').onclick=()=>{fetch('/api/cam/visnav',{method:'POST'}).then(r=>r.json()).then(d=>{$('visToggle').textContent='视觉锚定: '+(d.visNav?'开':'关');$('visToggle').style.background=d.visNav?'#0a7c5a':'';$('visToggle').style.color=d.visNav?'#fff':'';}).catch(()=>{})};
setInterval(()=>{if(document.hidden||!$('fpvImg')||!$('fpvImg').src)return;fetch('/api/cam/status').then(r=>r.json()).then(d=>{const el=$('visHud');if(el)el.textContent='视觉: '+(d.visLock?'锁定 ':'待机 ')+(d.visConf||0).toFixed(0)+'% dx='+(d.visDx||0).toFixed(1)+'px '+(d.rth?'[返航中]':'');}).catch(()=>{})},3000);
let spaceDown=false, enterArmedLock=false;
addEventListener('keydown',e=>{
  if(e.code==='Escape'){e.preventDefault();e.stopImmediatePropagation();emergencyStop('Esc 紧急停桨','esc');return}
  if(e.code==='Space'||e.key===' '){e.preventDefault();e.stopImmediatePropagation();if(!spaceDown&&!e.repeat){spaceDown=true;emergencyStop('空格急停','space')}return}
  if(e.code==='Enter'||e.key==='Enter'){
    e.preventDefault();
    if(e.repeat)return;
    if(!owner&&!arming&&ready()&&!holding){
      enterArmedLock=true;
      holding={id:'enter',start:performance.now()};
    }else if(enabled()&&!airborne&&!enterArmedLock){
      doTakeoff();
    }
    return;
  }
  if((e.code==='KeyL')&&!e.repeat){if((owner||practice)&&(inAirNow()||airborne)){e.preventDefault();if(!landing)doLand();}return}
  if((e.code==='KeyR')&&!e.repeat){if(owner&&(inAirNow()||airborne)){e.preventDefault();doRth();}return}
  if(!directions.includes(e.code)&&e.code!=='ArrowLeft'&&e.code!=='ArrowRight'||e.metaKey||e.altKey||e.ctrlKey)return;
  e.preventDefault();if(enabled()&&!e.repeat){keys.add(e.code);if(owner){if(busy)urgentSend=true;else pump();}}
},true);
addEventListener('keyup',e=>{
  if(e.code==='Space'||e.key===' '){e.preventDefault();spaceDown=false}
  if(e.code==='Enter'||e.key==='Enter'){
    if(holding&&holding.id==='enter')cancelHold();
    enterArmedLock=false;
  }
  if(keys.delete(e.code)&&owner){if(busy)urgentSend=true;else pump();}
},true);
function leave(){spaceDown=false;if(owner&&(inAirNow()||airborne))suspendPilot();else if(owner||arming||holding||practice)releaseConsole('已退出控制');else clear()}
addEventListener('blur',leave);addEventListener('pagehide',leave);
document.addEventListener('visibilitychange',()=>{if(document.hidden)leave();else poll()});
document.addEventListener('contextmenu',e=>e.preventDefault());
document.addEventListener('selectstart',e=>e.preventDefault());
function frame(now){
  const dt=Math.min(Math.max(0,now-lastFrame),55)/1000;lastFrame=now;
  if(holding){
    if(!ready())cancelHold();
    else{const v=now-holding.start;$('arm').style.setProperty('--hold',Math.min(100,v/10)+'%');text('info','按住中 '+Math.min(100,Math.floor(v/10))+'%');if(v>=1000)arm()}
  }
  if(enabled()){
    if(landing){
      // Only the board can confirm touchdown. Never cut thrust on a JS timer.
      throttle=380;
      if(state?.td===1&&performance.now()-landAt>400)
        releaseConsole('触地回报，等待飞控上锁确认');
    }else if(airborne){
      const delta=Number(has('ArrowUp'))-Number(has('ArrowDown'));
      if(delta!==0){
        targetCm=Math.max(15,Math.min(90,targetCm+dt*25*delta));
        throttle=cmToCmd(targetCm);
      }
    }
    const tgtR=Number(has('KeyD'))-Number(has('KeyA'));
    const tgtP=Number(has('KeyS'))-Number(has('KeyW'));
    const tgtY=Math.max(-1,Math.min(1,Number(has('KeyE'))-Number(has('KeyQ'))+Number(has('ArrowRight'))-Number(has('ArrowLeft'))));
    stkR=rampStick(stkR,tgtR,dt);stkP=rampStick(stkP,tgtP,dt);stkY=rampStick(stkY,tgtY,dt);
  }else{stkR=0;stkP=0;stkY=0;}
  requestAnimationFrame(frame);
}
setInterval(()=>{if(owner)pump()},45);
setInterval(()=>{if(owner&&!throttle&&performance.now()-armedAt>30000)releaseConsole('零油门超时，等待上锁');if(owner&&throttle>0)armedAt=performance.now();render()},90);
// ===== v12.6 控制台本地存档：落地自动归档 250Hz 黑匣子 + 1Hz 长时遥测，存浏览器 IndexedDB（板载 10000 行只做保底） =====
const ARCH_DB='r7i-console-archive',ARCH_PAGE=40;   // v12.7: 150 -> 40 rows (~8 KB/page) so one page never blocks /api/state or /api/arm
let archDB=null,archReady=false,archTimer=0,archRunning=false;
const archPending=new Set(),archDone=new Set(),archKeys=new Set();
let archInfo={flights:[],tele:{samples:0,t0:0,t1:0}};
let teleLast=0,teleBuf=[],teleBusy=false;
const pad2=n=>String(n).padStart(2,'0');
function stamp(d){return d.getFullYear()+'-'+pad2(d.getMonth()+1)+'-'+pad2(d.getDate())+' '+pad2(d.getHours())+':'+pad2(d.getMinutes())+':'+pad2(d.getSeconds());}
function idbOpen(){
  return new Promise((res,rej)=>{
    if(!window.indexedDB){rej(Error('浏览器不支持 IndexedDB'));return;}
    const r=indexedDB.open(ARCH_DB,1);
    r.onupgradeneeded=()=>{const db=r.result;if(!db.objectStoreNames.contains('flights'))db.createObjectStore('flights',{keyPath:'key'});if(!db.objectStoreNames.contains('tele'))db.createObjectStore('tele',{keyPath:'id',autoIncrement:true});};
    r.onsuccess=()=>res(r.result);r.onerror=()=>rej(r.error||Error('IndexedDB 打开失败'));
  });
}
function idbAll(store){return new Promise((res,rej)=>{const q=archDB.transaction(store,'readonly').objectStore(store).getAll();q.onsuccess=()=>res(q.result||[]);q.onerror=()=>rej(q.error);});}
function idbPut(store,val){return new Promise((res,rej)=>{const q=archDB.transaction(store,'readwrite').objectStore(store).put(val);q.onsuccess=()=>res(q.result);q.onerror=()=>rej(q.error);});}
function archLabel(f){const d=new Date(f.t);return pad2(d.getMonth()+1)+'-'+pad2(d.getDate())+' '+pad2(d.getHours())+':'+pad2(d.getMinutes())+' · '+(f.durMs/1000).toFixed(1)+'s · '+f.n+'行'+(f.reason?' · 故障'+f.reason:'');}
function archStatus(msg){
  const el=$('archSt');if(!el)return;
  if(msg){el.textContent=msg;return;}
  const mins=archInfo.tele.t0?Math.max(1,Math.round((archInfo.tele.t1-archInfo.tele.t0)/60000)):0;
  el.textContent='本地存档：'+archInfo.flights.length+' 趟飞行 · 长时遥测 '+archInfo.tele.samples+' 点 / '+mins+' 分钟'+(archPending.size?' · 待归档 '+archPending.size:'');
}
async function archRefresh(){
  if(!archDB)return;
  const fl=await idbAll('flights');fl.sort((a,b)=>a.t-b.t);
  archInfo.flights=fl;archKeys.clear();fl.forEach(f=>archKeys.add(f.key));
  const tel=await idbAll('tele');let n=0,t0=0,t1=0;for(const c of tel){n+=c.n||0;if(!t0||c.t0<t0)t0=c.t0;if(c.t1>t1)t1=c.t1;}
  archInfo.tele={samples:n,t0,t1};
  const sel=$('archSel'),keep=sel.value;
  sel.innerHTML='<option value="all">全部趟（'+fl.length+'）</option>'+fl.map(f=>'<option value="'+f.key+'">'+archLabel(f)+'</option>').join('');
  if([...sel.options].some(o=>o.value===keep))sel.value=keep;
  archStatus();
}
function teleTick(s,now){
  if(now-teleLast<1000)return;teleLast=now;
  const d=new Date();
  teleBuf.push([stamp(d)+'.'+String(d.getMilliseconds()).padStart(3,'0'),d.getTime(),s.boot||0,s.arm?1:0,s.mode===undefined?'':s.mode,s.altEst===undefined?'':s.altEst,s.tof===undefined?'':s.tof,s.roll,s.pitch,s.yaw,s.gy===undefined?'':s.gy,s.thr===undefined?'':s.thr,s.vb===undefined?'':s.vb,s.px===undefined?'':s.px,s.py===undefined?'':s.py,s.fq===undefined?'':s.fq,s.fn===undefined?'':s.fn,s.dt===undefined?'':s.dt,s.late===undefined?'':s.late,s.sat?1:0,Math.round(rtt)].join(','));
  if(teleBuf.length>=120)teleFlush();
}
async function teleFlush(force){
  if(!archDB||teleBusy||!teleBuf.length)return;
  if(!force&&teleBuf.length<120)return;
  teleBusy=true;const rows=teleBuf;teleBuf=[];
  const now=Date.now(),rec={t0:now-rows.length*1000,t1:now,n:rows.length,csv:rows.join('\n')};
  try{await idbPut('tele',rec);archInfo.tele.samples+=rows.length;if(!archInfo.tele.t0)archInfo.tele.t0=rec.t0;archInfo.tele.t1=now;if(!archRunning)archStatus();}
  catch(e){teleBuf=rows.concat(teleBuf);}
  finally{teleBusy=false;}
}
function archWatch(s){
  if(!archReady||!s||s.arm||!s.frames)return;
  const key=(s.boot||0)+':'+(s.bb||0);
  if(archKeys.has(key)||archDone.has(key)||archPending.has(key))return;
  archPending.add(key);archStatus();
  scheduleArch(900);
}
function scheduleArch(ms){
  if(archTimer||archRunning)return;
  archTimer=setTimeout(()=>{archTimer=0;archRun();},ms);
}
async function archRun(){
  if(archRunning||!archDB||!archReady)return;
  if(owner||arming||holding||keys.size||fingers.size||document.hidden||!state||state.arm||state.bp){if(archPending.size)scheduleArch(1200);return;}
  archRunning=true;let failed=false;
  try{
    while(archPending.size&&!owner&&!arming&&!document.hidden&&state&&!state.arm&&!state.bp){
      const key=archPending.values().next().value;
      const r=await archPullFlight(key);
      if(r==='aborted')break;
      archPending.delete(key);archDone.add(key);
      await archRefresh();
    }
  }catch(e){failed=true;archStatus('归档暂未完成：'+e.message+'（自动重试）');}
  finally{archRunning=false;if(archPending.size)scheduleArch(failed?8000:(state&&state.bp?5000:1200));}
}
// Pull one finished flight in 150-row pages; yields 40 ms between pages so /api/state poll and stick ack never stall.
async function archPullFlight(key){
  const parts=key.split(':'),wantSeq=parseInt(parts[1],10)||0;
  let from=0,total=null,head='',cols='',rows=[];
  for(;;){
    // v12.7: yield to the pilot. Any long-press/keys/hidden/armed state cancels the archive turn;
    // if the 140 ms state poll is not healthy (good<4 or stale >1 s) pause and let it recover first.
    if(owner||arming||holding||keys.size||fingers.size||document.hidden||(state&&state.arm)||(state&&state.bp))return 'aborted';
    if(!fresh()||good<4){
      await new Promise(r=>setTimeout(r,500));
      if(owner||arming||holding||keys.size||fingers.size||document.hidden||(state&&state.arm)||(state&&state.bp)||!fresh()||good<4)return 'aborted';
    }
    const res=await fetch('/api/bb?from='+from+'&count='+ARCH_PAGE,{cache:'no-store'});
    if(res.status===409)return 'aborted';
    if(!res.ok)throw Error('HTTP '+res.status);
    const txt=await res.text();
    for(const ln of txt.split('\n')){
      if(!ln)continue;
      if(ln[0]==='#'){
        const pageSeq=/\bseq=(\d+)\b/.exec(ln);
        if(!pageSeq||Number(pageSeq[1])!==wantSeq)return 'aborted';
        if(!head){
          head=ln;const m=/\bn=(\d+)\b/.exec(ln);if(m)total=parseInt(m[1],10);
          const sm=/\bseq=(\d+)\b/.exec(ln);if(sm&&parseInt(sm[1],10)!==wantSeq)return 'aborted';
        }
        continue;
      }
      if(ln.slice(0,7)==='ms,thr,'){if(!cols)cols=ln;continue;}
      rows.push(ln);
    }
    const expected=Math.min(ARCH_PAGE,total-from);
    if(rows.length!==from+expected)throw Error('日志分页不完整');
    from+=ARCH_PAGE;
    if(total===null)throw Error('黑匣子响应缺少表头');
    if(from>=total)break;
    archStatus('正在归档第 '+wantSeq+' 趟：'+Math.min(from,total)+' / '+total+' 行…');
    await new Promise(r=>setTimeout(r,120));   // v12.7: 40 -> 120 ms gap so /api/state poll lands between pages
  }
  if(!rows.length)throw Error('黑匣子为空');
  const cf=/\bcurFlight=(\d+)\b/.exec(head),rs=/\breason=(\d+)\b/.exec(head);
  const wantF=cf?parseInt(cf[1],10):null;
  const flightColumn=cols.split(',').indexOf('flight');
  if(wantF!==null&&flightColumn<0)throw Error('黑匣子缺少 flight 列');
  const kept=wantF===null?rows:rows.filter(ln=>Number(ln.split(',')[flightColumn])===wantF);
  if(!kept.length)return 'aborted';
  const ms0=parseInt(kept[0].split(',')[0],10)||0,ms1=parseInt(kept[kept.length-1].split(',')[0],10)||0;
  const rec={key:key,boot:parseInt(parts[0],10)||0,seq:wantSeq,t:Date.now(),n:kept.length,total:total,reason:rs?parseInt(rs[1],10):0,flight:wantF,col0:ms0,durMs:Math.max(0,ms1-ms0),head:head,cols:cols,csv:kept.join('\n')};
  await idbPut('flights',rec);
  return 'ok';
}
function archDownload(name,text){
  const blob=new Blob([text],{type:'text/csv;charset=utf-8'});
  const url=URL.createObjectURL(blob),a=document.createElement('a');
  a.href=url;a.download=name;document.body.appendChild(a);a.click();
  setTimeout(()=>{URL.revokeObjectURL(url);a.remove();},1500);
}
$('archExp').onclick=()=>{
  const v=$('archSel').value,list=v==='all'?archInfo.flights:archInfo.flights.filter(f=>f.key===v);
  if(!list.length){archStatus('还没有归档的飞行');return;}
  let out=list[0].cols+'\n';
  for(const f of list)out+=f.head.replace(/^#\s*/,'# ')+'\n'+f.csv+'\n';
  const d=new Date();
  archDownload('r7i-flights-'+pad2(d.getMonth()+1)+pad2(d.getDate())+'-'+pad2(d.getHours())+pad2(d.getMinutes())+pad2(d.getSeconds())+'.csv',out);
  archStatus('已导出 '+list.length+' 趟黑匣子');
};
$('archTele').onclick=async()=>{
  if(!archDB){archStatus('本地存档尚未就绪');return;}
  try{
    await teleFlush(true);
    const tel=(await idbAll('tele')).sort((a,b)=>a.t0-b.t0);
    if(!tel.length){archStatus('还没有长时遥测数据');return;}
    let out='time,epoch_ms,boot,arm,mode,altEst,tof,roll,pitch,yaw,gy,thr,vb,px,py,fq,fn,dt_ms,late,sat,rtt_ms\n';
    for(const c of tel)out+=c.csv+'\n';
    const d=new Date();
    archDownload('r7i-telemetry-'+pad2(d.getMonth()+1)+pad2(d.getDate())+'-'+pad2(d.getHours())+pad2(d.getMinutes())+pad2(d.getSeconds())+'.csv',out);
    archStatus('已导出长时遥测 '+archInfo.tele.samples+' 点');
  }catch(e){archStatus('遥测导出失败：'+e.message);}
};
const alTog=$('alTog');
if(alTog)alTog.onclick=async()=>{
  if(!state||!fresh()){message('等待遥测后再切换');return;}
  try{const r=await api('params',{autoLand:state.alEn?0:1,save:1},600);if(state)state.alEn=r.autoLand;message('低电自动降落已'+(r.autoLand?'开启':'关闭'));}catch(e){message('切换失败：'+e.message);}
  render();
};
setInterval(()=>{teleFlush();},15000);
addEventListener('pagehide',()=>{teleFlush(true);});
idbOpen().then(db=>{archDB=db;archReady=true;return archRefresh();}).then(()=>{if(state)archWatch(state);}).catch(e=>{archStatus('本地存档不可用：'+(e&&e.message||e)+'（飞行控制不受影响）');});
// v12.7: top red alert banner - never let low battery / seat lock silently grey out the unlock button.
let lowVbSince=0;
function updateBanner(s,live,now){
  const b=$('banner');if(!b)return;
  let msg='';
  if(live){
    const blk=String(s.block||''),v=(s.vb/1000).toFixed(3);
    if(blk.indexOf('座子')>=0||blk.indexOf('USB')>=0)msg='⚠️ 有电座/USB 供电锁定：请拔掉供电线';
    else if(blk.includes('电压'))msg='⚠️ '+blk+'（最近读数 '+v+' V）';
    else if(!s.arm&&s.vb>1000&&s.vb<3250)msg='⚠️ 电池电压不足 '+v+' V（解锁需 ≥3.25 V）';
    else if(s.vb>1000&&s.vb<3050){if(!lowVbSince)lowVbSince=now;if(now-lowVbSince>=2000)msg=(s.al?'⚠️ 低电自动缓降中 ':'⚠️ 低电请尽快降落 ')+v+' V';}
    else lowVbSince=0;
    if(!msg&&s.al)msg='⚠️ 低电自动缓降中 '+v+' V';
    if(!msg&&(s.f&8))msg='⚠️ 电池保护记录，请检查电压及采样状态';
  } else lowVbSince=0;
  if(msg){b.textContent=msg;b.style.display='block';}else {b.textContent='';b.style.display='none';}
}
setInterval(poll,140);requestAnimationFrame(frame);render();poll();

// Suspend the socket, preserve the pilot preference across visibility changes.
(function(){
  let fpvOn=false, retryTimer=null;
  const img=$('fpvImg'), st=$('fpvSt'), btn=$('fpvToggle');
  if(!img||!btn) return;
  btn.textContent='开启';st.textContent='图传关闭 · 优先操控';
  const streamUrl=()=>'http://'+location.hostname+':81/stream?t='+Date.now();
  function startStream(){
    if(retryTimer){ clearTimeout(retryTimer); retryTimer=null; }
    if(!fpvOn||document.hidden) return;
    st.textContent='MJPEG 实时流';
    img.src=streamUrl();
  }
  img.onload=()=>{ if(fpvOn) st.textContent='图传已开'; };
  img.onerror=()=>{
    if(!fpvOn||document.hidden) return;
    st.textContent='重连图传中...';
    retryTimer=setTimeout(startStream, 1200);
  };
  btn.onclick=()=>{
    fpvOn=!fpvOn;
    btn.textContent=fpvOn?'关闭':'开启';
    if(fpvOn){ startStream(); }
    else { if(retryTimer){ clearTimeout(retryTimer); retryTimer=null; } img.removeAttribute('src'); st.textContent='已关闭'; }
  };
  function syncVideo(){
    clearTimeout(retryTimer);retryTimer=null;
    if(document.hidden||!fpvOn){img.removeAttribute('src');return;}
    if(!img.hasAttribute('src'))startStream();
  }
  addEventListener('pagehide',()=>{clearTimeout(retryTimer);retryTimer=null;img.removeAttribute('src')});
  addEventListener('pageshow',syncVideo);
  document.addEventListener('visibilitychange',syncVideo);
  syncVideo();
})();

</script></body></html>
)HTML";

// ---------------------------------------------------------------- HTTP

// ==================== R7i OV2640 Camera (FPV Stream + Snapshot) ====================
// Exact R7i mainboard pins from hw_r7i/gen/design.py (ESP32-S3-WROOM-1U-N16R8, OPI PSRAM):
#define R7I_CAM_PIN_PWDN  -1
#define R7I_CAM_PIN_RESET -1
#define R7I_CAM_PIN_XCLK  11
#define R7I_CAM_PIN_SIOD  -1   // Shares Wire (I2C0: SDA=40, SCL=41)
#define R7I_CAM_PIN_SIOC  -1
#define R7I_CAM_PIN_D7    10   // Y9
#define R7I_CAM_PIN_D6    12   // Y8
#define R7I_CAM_PIN_D5    13   // Y7
#define R7I_CAM_PIN_D4    21   // Y6
#define R7I_CAM_PIN_D3    48   // Y5
#define R7I_CAM_PIN_D2    39   // Y4
#define R7I_CAM_PIN_D1    38   // Y3
#define R7I_CAM_PIN_D0    47   // Y2
#define R7I_CAM_PIN_VSYNC  3
#define R7I_CAM_PIN_HREF   9
#define R7I_CAM_PIN_PCLK  14

static bool g_camOK = false;
static esp_err_t g_camErr = ESP_OK;
static uint32_t g_camFrames = 0;
static httpd_handle_t g_camHttpd = nullptr;

static bool camInit() {
  if (g_camOK) { esp_camera_deinit(); g_camOK = false; }
  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer   = LEDC_TIMER_0;
  cfg.pin_d0       = R7I_CAM_PIN_D0;
  cfg.pin_d1       = R7I_CAM_PIN_D1;
  cfg.pin_d2       = R7I_CAM_PIN_D2;
  cfg.pin_d3       = R7I_CAM_PIN_D3;
  cfg.pin_d4       = R7I_CAM_PIN_D4;
  cfg.pin_d5       = R7I_CAM_PIN_D5;
  cfg.pin_d6       = R7I_CAM_PIN_D6;
  cfg.pin_d7       = R7I_CAM_PIN_D7;
  cfg.pin_xclk     = R7I_CAM_PIN_XCLK;
  cfg.pin_pclk     = R7I_CAM_PIN_PCLK;
  cfg.pin_vsync    = R7I_CAM_PIN_VSYNC;
  cfg.pin_href     = R7I_CAM_PIN_HREF;
  cfg.pin_sccb_sda = R7I_CAM_PIN_SIOD;
  cfg.pin_sccb_scl = R7I_CAM_PIN_SIOC;
  cfg.sccb_i2c_port = 0;
  cfg.pin_pwdn     = R7I_CAM_PIN_PWDN;
  cfg.pin_reset    = R7I_CAM_PIN_RESET;
  cfg.xclk_freq_hz = 16000000;
  cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size   = psramFound() ? FRAMESIZE_QVGA : FRAMESIZE_QQVGA;
  cfg.jpeg_quality = 28;   // v12.40-rc22-pro: ~1.8-2.5 KB/frame prevents LwIP TX pbuf starvation on weak 2.4GHz links
  cfg.fb_count     = psramFound() ? 2 : 1;
  cfg.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  cfg.grab_mode    = CAMERA_GRAB_LATEST;

  g_camErr = esp_camera_init(&cfg);
  if (g_camErr != ESP_OK) {
    g_camOK = false;
    Serial.printf("#CAM,ok=0,err=0x%x,psram=%d\n", (unsigned)g_camErr, psramFound() ? 1 : 0);
    return false;
  }
  g_camOK = true;
  if (!g_camTxBuf && psramFound()) g_camTxBuf = (uint8_t*)ps_malloc(CAM_TX_CAP);
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 0);
    s->set_hmirror(s, 0);
  }
  Serial.printf("#CAM,ok=1,psram=%d,free_psram=%u\n", psramFound() ? 1 : 0, (unsigned)ESP.getFreePsram());
  return true;
}

static void runVisionOnFrame(const camera_fb_t* fb) {
  if (!fb || !fb->buf || fb->len < 64) return;
  const uint32_t t0 = visNowUs();
  const uint32_t nowMs = millis();
  // Run JPEG Y-DC extraction + sub-pixel ZSAD anchor tracking on Core 0 (zero impact on Core 1)
  Vision16* v = &g_vis;
  bool reReq = false;
  portENTER_CRITICAL(&g_visMux);
  reReq = v->reanchorReq;
  portEXIT_CRITICAL(&g_visMux);
  if (reReq) v->reanchorReq = true;
  v->processJpeg(fb->buf, fb->len, nowMs, t0, visNowUs);
}

static void visionIdleTask(void*) {
  // v12.40-rc22-pro: never burn Core 0 / PSRAM DMA unless explicitly enabled via g_visNav while armed
  for (;;) {
    if (!g_camOK || otaOpen || !g_visNav || !g_armed || (uint32_t)(millis() - g_camLastClientMs) < 1500u) {
      vTaskDelay(pdMS_TO_TICKS(300));
      continue;
    }
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) {
      runVisionOnFrame(fb);
      esp_camera_fb_return(fb);
    }
    vTaskDelay(pdMS_TO_TICKS(200));  // 5 Hz max so Core 0 Wi-Fi / WS control link always has >95% headroom
  }
}

// v12.40-rc22-pro: SO_SNDBUF=4096 + priority 1 + zero Vision16 blocking inside FPV stream (eliminates LwIP pbuf starvation!)
static volatile uint32_t g_lastGAt=0;
static volatile uint16_t g_gGap=140;
static volatile uint32_t g_camStreamGen=0;
static esp_err_t camStreamHandler(httpd_req_t* req) {
  if(otaOpen) return ESP_FAIL;
  if (!g_camOK) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera not initialized");
    return ESP_FAIL;
  }
  const uint32_t myGen = ++g_camStreamGen;
  {
    int fd = httpd_req_to_sockfd(req);
    int one = 1;
    int sndbuf = 4096;
    if (fd >= 0) {
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
      setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
    }
  }
  static const char* _CT = "multipart/x-mixed-replace;boundary=r7iframe";
  static const char* _PART = "\r\n--r7iframe\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";
  httpd_resp_set_type(req, _CT);

  VideoBudget12 video;
  char hdr[96];
  uint32_t slowBackoffMs = 95u;
  uint32_t lastVisMs = 0;
  while (!otaOpen && g_camStreamGen == myGen) {
    const uint32_t fStart = millis();
    g_camLastClientMs = fStart;
    unsigned period=video.period(g_armed,fStart-g_lastStick,linkStage!=0);
    // Prioritize control link: ~10 FPS smooth on ground, auto-backs off immediately on weak signal
    if (!g_armed && !video.slow) period = (unsigned)slowBackoffMs;
    if(!period){vTaskDelay(pdMS_TO_TICKS(50));continue;}
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    // Run Vision16 at most 2 Hz (every 500 ms) ONLY when link is fast, never starving FPV or WS control
    if (g_visNav && !video.slow && (uint32_t)(fStart - lastVisMs) >= 500u) {
      runVisionOnFrame(fb);
      lastVisMs = fStart;
    }
    if(g_camStreamGen != myGen || !video.period(g_armed,millis()-g_lastStick,linkStage!=0)){
      esp_camera_fb_return(fb);continue;
    }
    int hlen = snprintf(hdr, sizeof(hdr), _PART, (unsigned)fb->len);
    esp_err_t res = ESP_OK;
    if (g_camTxBuf && hlen > 0 && (size_t)hlen + fb->len <= CAM_TX_CAP) {
      memcpy(g_camTxBuf, hdr, (size_t)hlen);
      memcpy(g_camTxBuf + hlen, fb->buf, fb->len);
      esp_camera_fb_return(fb);
      res = httpd_resp_send_chunk(req, (const char*)g_camTxBuf, (size_t)hlen + fb->len);
    } else {
      res = httpd_resp_send_chunk(req, hdr, hlen);
      if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
      esp_camera_fb_return(fb);
    }
    const uint32_t spent = (uint32_t)(millis() - fStart);
    if (res != ESP_OK) break;
    video.sent(millis(),spent);
    if (spent >= 40u) slowBackoffMs = slowBackoffMs < 260u ? slowBackoffMs + 50u : 300u;
    else if (spent <= 22u && slowBackoffMs > 95u) slowBackoffMs = slowBackoffMs > 110u ? slowBackoffMs - 15u : 95u;
    const unsigned next = (!g_armed && !video.slow) ? (unsigned)slowBackoffMs : video.period(g_armed,millis()-g_lastStick,linkStage!=0);
    const unsigned interval=next>period?next:period;
    vTaskDelay(pdMS_TO_TICKS(interval>spent+12u ? interval-spent : 12u));
    g_camFrames++;
  }
  return ESP_OK;
}

static void startCamStreamServer() {
  if (g_camHttpd) return;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 81;
  cfg.send_wait_timeout = 1;
  cfg.ctrl_port = 32769;
  cfg.core_id = 0;
  cfg.task_priority = 1;  // Strictly below WS control link (prio 5) & UDP (prio 4) so FPV can never starve controls!
  cfg.stack_size = 4096;
  if (httpd_start(&g_camHttpd, &cfg) == ESP_OK) {
    httpd_uri_t uri = { "/stream", HTTP_GET, camStreamHandler, nullptr };
    httpd_register_uri_handler(g_camHttpd, &uri);
  }
}

static const char CAM_HTML[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>R7i FPV + Visual Anchor</title>
<style>body{margin:0;background:#111;color:#eee;font-family:system-ui;text-align:center}.wrap{position:relative;display:inline-block;margin-top:8px}img{max-width:100%;max-height:76vh;background:#000;border-radius:8px;display:block}canvas{position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none}.bar{padding:8px;display:flex;gap:8px;justify-content:center;flex-wrap:wrap;align-items:center}button{padding:6px 12px;border-radius:6px;border:1px solid #444;background:#222;color:#eee;cursor:pointer}.hud{font-size:13px;color:#7ee787;font-family:monospace;padding:4px 10px;background:#1b222c;border-radius:6px}</style></head>
<body><div class=bar><b id=st>R7i FPV</b><span class=hud id=vh>视觉锚点初始化...</span>
<button onclick="fetch('/api/cam/reanchor',{method:'POST'})">重新锁定视觉锚点</button>
<button onclick="window.open('/api/cam/jpg')">抓拍 JPG</button></div>
<div class=wrap><img id=v><canvas id=c width=320 height=240></canvas></div>
<script>
const host=location.hostname;document.getElementById('v').src='http://'+host+':81/stream';
const ctx=document.getElementById('c').getContext('2d');
setInterval(()=>{if(document.hidden)return;fetch('/api/state').then(r=>r.json()).then(d=>{
  document.getElementById('vh').textContent='LOCK='+(d.visLock?1:0)+' CONF='+(d.visConf||0).toFixed(0)+'% DX='+(d.visDx||0).toFixed(1)+'px DY='+(d.visDy||0).toFixed(1)+'px '+((d.visUs||0)/1000).toFixed(2)+'ms '+(d.visFps||0).toFixed(1)+'Hz';
  ctx.clearRect(0,0,320,240);
  ctx.strokeStyle='rgba(255,255,255,0.45)';ctx.lineWidth=1;
  ctx.beginPath();ctx.moveTo(150,120);ctx.lineTo(170,120);ctx.moveTo(160,110);ctx.lineTo(160,130);ctx.stroke();
  const x=160+(d.visDx||0),y=120+(d.visDy||0);
  ctx.strokeStyle=(d.visConf||0)>=65?'#3fb950':'#f0883e';ctx.lineWidth=2;
  ctx.beginPath();ctx.moveTo(160,120);ctx.lineTo(x,y);ctx.stroke();
  ctx.beginPath();ctx.arc(x,y,8,0,Math.PI*2);ctx.stroke();
}).catch(()=>{});},600);
</script></body></html>)HTML";


static WebServer server(80);
static DNSServer dns;

static WiFiUDP udp;
static void sendJson(const char* s) {
  server.client().setNoDelay(true);
  // iOS Safari 对 GET 缓存很激进，API 一律 no-store
  server.sendHeader("Cache-Control", "no-store");

  server.send(200, "application/json; charset=utf-8", s);
}

// 状态 / 参数的 JSON 由 HTTP 与串口共用，保证"本地页和手机页看到的是同一份数据"
static bool canArm(String& why);
// Compact, versioned pilot telemetry. Keep the full state and UDP formats
// for tools. Never infer arming readiness in the browser from a partial frame.
static bool pilotStateJson(char* j,size_t n){
  String reason;
  if(!g_armed)canArm(reason);
  const Range12 r=readRange();
  const uint32_t t=millis();
  const int len=snprintf(j,n,
    "{\"ver\":\"" FW_VER "\",\"block\":\"%s\",\"t6\":[6,%lu,%lu,%lu,%lu,%d,%d,%d,%lu,%lu,%lu,%d,%d,%d,%d,%d,"
    "%.2f,%.1f,%.1f,%.1f,%.1f,[%d,%d,%d,%d],[%lu,%lu,%lu,%lu],[%u,%u,%u,%u],"
    "%d,%u,%lu,%d,%lu,%d,%d,%d,%lu,%u,%lu,%d,%d,%d,%d,%d,%d,%d,%.3f,%.3f,"
    "%d,%d,%d,%lu,%d,%lu,%lu,%lu,%.1f,%lu,%d,%d,%d,%d,%d,%d,%lu,%d]}",
    reason.c_str(),(unsigned long)bootId,(unsigned long)t,(unsigned long)armChallenge,(unsigned long)lastSeq,
    (int)g_armed,(int)g_mode,g_thr,(unsigned long)vbatMv,(unsigned long)g_loopHz,(unsigned long)g_fault,
    (int)imuOK,(int)gyroReady(t),(int)calibrating,(int)escQuiet,(int)escWaking,
    (double)P.yp,(double)g_roll,(double)g_pitch,(double)g_yaw,(double)g_gy,
    g_out[0],g_out[1],g_out[2],g_out[3],(unsigned long)g_rpm[0],(unsigned long)g_rpm[1],(unsigned long)g_rpm[2],(unsigned long)g_rpm[3],
    (unsigned)escAgeMs(t,lastEscAt[0]),(unsigned)escAgeMs(t,lastEscAt[1]),(unsigned)escAgeMs(t,lastEscAt[2]),(unsigned)escAgeMs(t,lastEscAt[3]),
    r.value(t),(unsigned)r.status,(unsigned long)r.seq,r.mm,(unsigned long)(t-r.at),(int)r.nearStable,
    flowX,flowY,(unsigned long)flowSeq,(unsigned)flowQuality,(unsigned long)(t-flowSampleMs),(int)flowVerified(),
    (int)g_altHold,(int)g_posHold,(int)g_altActive,(int)g_posActive,(int)lrintf(altFiltMm),
    hasBaro?(int)lrintf(baroAltMm):-9999,(double)posEstX,(double)posEstY,
    (int)g_lowBatSt,(int)g_autoLandSt,(int)g_autoLandEn,(unsigned long)bbSeq,(int)bbCount,
    (unsigned long)bbReason,(unsigned long)g_zeroMs,(unsigned long)i2cFail,g_loopHz?1000./g_loopHz:0.,
    (unsigned long)longPeriods,(int)mixLimited,(int)(t-lastBbpAt<4000u),(int)ident168.info(),(int)ident168.reason,
    ident168.state==1||ident168.state==2?(int)((t-ident168.start)/1000u):0,(int)linkStage,
    (unsigned long)(g_armed?t-g_lastStick:0u),(int)WiFi.softAPgetStationNum());
  return len>0 && (size_t)len<n;
}
static void buildStateJson(char* j, size_t n) {
  String reason;
  if (!g_armed) canArm(reason);
  const Range12 rangeFrame=readRange();
  const uint32_t sampled=millis();
  snprintf(j, n,
           "{\"ver\":\"" FW_VER "\",\"vb\":%lu,\"arm\":%d,\"mode\":%d,\"thr\":%d,\"sp\":%d,"
           "\"d\":[%d,%d,%d,%d],"
           "\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.0f,"
           "\"gr\":%.1f,\"gp\":%.1f,\"gy\":%.1f,"
           "\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,"
           "\"hz\":%lu,\"dt\":%.1f,\"f\":%lu,\"imu\":%d,"
           "\"rpm\":[%lu,%lu,%lu,%lu],\"tlm\":[%lu,%lu,%lu,%lu],\"tlmMiss\":[%lu,%lu,%lu,%lu],\"still\":%d,\"block\":\"%s\","
           "\"guard\":6,\"boot\":%lu,\"tick\":%lu,\"challenge\":%lu,\"ack\":%lu,\"yp\":%.2f,\"sat\":%d,"
           "\"tof\":%d,\"rs\":%u,\"rn\":%lu,\"fx\":%d,\"fy\":%d,\"fn\":%lu,\"fq\":%u,"
           "\"bb\":%lu,\"frames\":%d,\"why\":%lu,\"drops\":%lu,\"zeroAt\":%lu,"
           "\"cal\":%d,\"tries\":%lu,\"maxUs\":%lu,\"late\":%lu,\"pg\":%d,\"present\":%d,\"quiet\":%d,\"waking\":%d,\"altOn\":%d,\"posOn\":%d,\"altAct\":%d,\"posAct\":%d,\"baroMm\":%d,\"altEst\":%d,\"rst\":%d,\"px\":%.2f,\"py\":%.2f,\"low\":%d,\"al\":%d,\"alEn\":%d,\"lp\":%u,\"ln\":%lu,\"wl\":%lu,\"idx\":%d,\"idr\":%d,\"idt\":%d,\"bp\":%d}",
           (unsigned long)vbatMv, g_armed ? 1 : 0, (int)g_mode, (int)g_thr, (int)g_spin,
           (int)g_out[0], (int)g_out[1], (int)g_out[2], (int)g_out[3],
           (double)g_roll, (double)g_pitch, (double)g_yaw,
           (double)g_gr, (double)g_gp, (double)g_gy,
           (double)g_ax, (double)g_ay, (double)g_az,
           (unsigned long)g_loopHz, g_loopHz ? (1000.0 / (double)g_loopHz) : 0.0,
           (unsigned long)g_fault, imuOK ? 1 : 0,
           (unsigned long)g_rpm[0], (unsigned long)g_rpm[1], (unsigned long)g_rpm[2], (unsigned long)g_rpm[3],
           (unsigned long)g_tlmOk[0], (unsigned long)g_tlmOk[1], (unsigned long)g_tlmOk[2], (unsigned long)g_tlmOk[3],
           (unsigned long)g_tlmMiss[0], (unsigned long)g_tlmMiss[1], (unsigned long)g_tlmMiss[2], (unsigned long)g_tlmMiss[3], gyroReady(millis())?1:0, reason.c_str(),
           (unsigned long)bootId,(unsigned long)millis(),(unsigned long)armChallenge,(unsigned long)lastSeq,(double)P.yp,mixLimited?1:0,
           rangeFrame.value(sampled),(unsigned)rangeFrame.status,(unsigned long)rangeFrame.seq,flowX,flowY,(unsigned long)flowSeq,flowQuality,
           (unsigned long)bbSeq,(int)bbCount,(unsigned long)bbReason,(unsigned long)i2cFail,(unsigned long)g_zeroMs,
           calibrating?1:0,(unsigned long)calTries,(unsigned long)maxPeriod,(unsigned long)longPeriods,
           digitalRead(PIN_PGOOD),imuPresent?1:0,escQuiet?1:0,escWaking?1:0,
           g_altHold?1:0,g_posHold?1:0,g_altActive?1:0,g_posActive?1:0,
           hasBaro?(int)lrintf(baroAltMm):-9999,(int)lrintf(altFiltMm),(int)esp_reset_reason(),(double)posEstX,(double)posEstY,(int)g_lowBatSt,(int)g_autoLandSt,(int)g_autoLandEn,(unsigned)g_longStage,(unsigned long)g_longCnt,(unsigned long)g_wakeLongCnt,(int)ident168.info(),(int)ident168.reason,(int)((ident168.state==1||ident168.state==2)?((millis()-ident168.start)/1000u):0),((millis()-lastBbpAt)<4000u)?1:0);
  if(n>=1280 && g_armed){
    size_t len=strlen(j);
    if(len && j[len-1]=='}' && n-len>=64)
      snprintf(j+len-1,n-len+1,",\"linkStage\":%d,\"stickMs\":%lu}",
               (int)linkStage,(unsigned long)(millis()-g_lastStick));
  }
  // Diagnostics only on the larger HTTP and WS buffers. Keep the UDP wire format.
  if(n>=1280 && !g_armed){
    const size_t len=strlen(j);
    if(len && j[len-1]=='}' && n-len>=120){
      snprintf(j+len-1,n-len+1,",\"tofRaw\":%d,\"tofAge\":%lu,\"flowAge\":%lu,\"flowOk\":%d,\"nearStable\":%d}",
        rangeFrame.mm,(unsigned long)(sampled-rangeFrame.at),
        (unsigned long)(millis()-flowSampleMs),flowVerified()?1:0,rangeFrame.nearStable?1:0);
    }
  }
}

static void buildParamsJson(char* j, size_t n) {
  snprintf(j, n,
           "{\"angP\":%.2f,\"rp\":%.2f,\"ri\":%.3f,\"rd\":%.3f,"
           "\"pp\":%.2f,\"pi\":%.3f,\"pd\":%.3f,\"yp\":%.2f,\"yi\":%.3f,"
           "\"idle\":%d,\"mthr\":%d,\"mang\":%.0f,\"trMax\":%.0f,"
           "\"trimR\":%.2f,\"trimP\":%.2f,"
           "\"altOn\":%d,\"posOn\":%d,\"stkOn\":%d,\"altMm\":%.0f,"
           "\"flowSR\":%.0f,\"flowSP\":%.0f,"
           "\"sgR\":%d,\"sgP\":%d,\"sgY\":%d,\"rot\":%.1f,\"autoLand\":%d,\"ident\":%d}",
           (double)P.angP,
           (double)P.rp, (double)P.ri, (double)P.rd,
           (double)P.pp, (double)P.pi, (double)P.pd,
           (double)P.yp, (double)g_yi,
           P.idle, P.mthr, (double)P.mang, (double)P.trMax,
           (double)P.trimR, (double)P.trimP,
           g_altHold ? 1 : 0, g_posHold ? 1 : 0, g_stkHoriz ? 1 : 0,
           (double)g_altTargetMm, (double)g_flowSignR, (double)g_flowSignP,
           P.sgR, P.sgP, P.sgY, (double)g_rot, g_autoLandEn, g_identEn);
}

static void handleState() {
  // Extend only HTTP state; UDP and WebSocket packet sizes stay unchanged.
  { const uint32_t gn=millis(); if (g_lastGAt) { const uint32_t gap=gn-g_lastGAt; g_gGap=(uint16_t)constrain((float)gap,0.0f,2000.0f); } g_lastGAt=gn; }
  char j[1650];
  buildStateJson(j, sizeof(j));
  const size_t len = strlen(j);
  if (!len || j[len-1] != '}') { server.send(500,"text/plain","state truncated"); return; }
  uint32_t last[4];
  for(int i=0;i<4;i++) last[i]=lastEscAt[i];
  const uint32_t now=millis();
  const size_t room=sizeof(j)-len+1;
  const IPAddress lip = WiFi.localIP();
  const int used=snprintf(j+len-1,room,",\"escAgeMs\":[%u,%u,%u,%u],\"stations\":%d,\"sta\":%d,\"sip\":\"%u.%u.%u.%u\",\"rssi\":%d,\"kr\":%.1f,\"kp\":%.1f,\"cr\":%.2f,\"cp\":%.2f,\"visOk\":%d,\"visLock\":%d,\"visConf\":%.1f,\"visDx\":%.2f,\"visDy\":%.2f,\"visUs\":%lu,\"visFps\":%.1f,\"visNav\":%d,\"fbx\":%.4f,\"fby\":%.4f,\"cmdRx\":%lu,\"maxGap\":%lu}",
    (unsigned)escAgeMs(now,last[0]),(unsigned)escAgeMs(now,last[1]),
    (unsigned)escAgeMs(now,last[2]),(unsigned)escAgeMs(now,last[3]),
    (int)WiFi.softAPgetStationNum(), (WiFi.status()==WL_CONNECTED)?1:0,
    (unsigned)lip[0],(unsigned)lip[1],(unsigned)lip[2],(unsigned)lip[3], (int)WiFi.RSSI(),
    0.0,(double)0.0,1.0,(double)1.0,
    g_camOK?1:0, g_vis.locked?1:0, (double)g_vis.conf, (double)g_vis.dxPx, (double)g_vis.dyPx,
    (unsigned long)g_vis.lastUs, (double)g_vis.fps, g_visNav?1:0, (double)flowBiasWx, (double)flowBiasWy,
    (unsigned long)g_cmdRxCnt, (unsigned long)g_maxStickGapMs);
  if (used<0 || (size_t)used>=room) { server.send(500,"text/plain","state overflow"); return; }
  sendJson(j);
}

static void handleParams() {
  char j[512];
  buildParamsJson(j, sizeof(j));
  sendJson(j);
}

// 解锁条件（对应成熟飞控的 arm check）
// Sealed pages only. The current partial page is exported at rest with CSV.
static Page164 view164;
static void handlePages164(){
  lastBbpAt=millis();
  if(!bbReady || xSemaphoreTake(bbLock,0)!=pdTRUE){server.send(503,"text/plain","busy");return;}
  uint32_t first=ring164.first(), last=ring164.last;
  uint32_t id=strtoul(server.arg("id").c_str(),nullptr,10);
  if(!id)id=first;
  bool tail=bbFrozen && !g_armed && !pending164.load();
  bool valid=id>=first && (id<last || (id==last && tail));
  if(valid)view164=ring164.page(id);
  xSemaphoreGive(bbLock);
  server.sendHeader("Cache-Control","no-store");
  server.sendHeader("X-Boot",String(bootId));
  server.sendHeader("X-First",String(first));
  server.sendHeader("X-Last",String(last));
  server.sendHeader("X-Frozen",String((int)tail));
  server.sendHeader("X-Lost",String(lost164.load()));
  if(!valid){server.send(id<first?410:204,"text/plain","");return;}
  server.setContentLength(8+view164.used);
  server.send(200,"application/octet-stream","");
  server.client().write((const uint8_t*)&view164,8+view164.used);
}
static void handleBB() {

  server.sendHeader("Cache-Control", "no-store");
  if(!bbReady || pending164.load() || !bbFrozen || g_armed) { server.send(409, "text/plain", "recording"); return; }
  char head[768];
  const uint32_t epoch=bbFlights;
  if(xSemaphoreTake(bbLock,0)!=pdTRUE){server.send(503,"text/plain","busy");return;}
  const int n=ring164.count;
  uint32_t id=ring164.first(), last=ring164.last, removed=ring164.evicted;
  xSemaphoreGive(bbLock);
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  const Params& cfg = bbParams;
  snprintf(head, sizeof(head), "# ver=" FW_VER " seq=%lu reason=%lu frozen=%d n=%d flights=%lu curFlight=%u angP=%.2f rp=%.2f ri=%.3f rd=%.3f iThr=%d yp=%.2f sgY=%d probeD=%.1f pp=%.3f pi=%.3f pd=%.4f yi=%.3f angI=%.3f mthr=%d idle=%d atArm=1 hz=500 attempts=%u lost=%u evicted=%u peak=%u maxSubmitUs=%u pages=%d\n",
           (unsigned long)bbSeq, (unsigned long)bbReason, bbFrozen ? 1 : 0, n, (unsigned long)bbFlights, (unsigned)bbCurFlight, cfg.angP, cfg.rp, cfg.ri, cfg.rd, bbIThr, fmaxf(cfg.yp, 1.05f), cfg.sgY, 0.0, cfg.pp, cfg.pi, cfg.pd, bbYi, bbAngI, cfg.mthr, cfg.idle, (unsigned)attempts164.load(),(unsigned)lost164.load(),(unsigned)removed,(unsigned)peak164.load(),(unsigned)cost164.load(),ring164.cap);   // v12.4: print effective yaw kp
  const size_t headLen=strlen(head);
  if(headLen && head[headLen-1]=='\n')
    snprintf(head+headLen-1,sizeof(head)-headLen+1," endSource=%u endMs=%lu endAge=%lu\n",
      (unsigned)bbStopSource,(unsigned long)bbStopAt,(unsigned long)bbStopAge);
  server.send(200, "text/plain", head);

  // v12.6: optional ?from=<row>&count=<rows> paging. The console archives a finished flight in small pages
  // (150 rows each) with pauses in between, so /api/state and /api/arm stay responsive on Wi-Fi.

  int from = 0, count = n;
  if (server.hasArg("from") || server.hasArg("count")) {
    from = server.hasArg("from") ? atoi(server.arg("from").c_str()) : 0;
    count = server.hasArg("count") ? atoi(server.arg("count").c_str()) : n;
  }
  const int stride = server.hasArg("stride") ? constrain(atoi(server.arg("stride").c_str()), 1, 500) : 1;
  int onlyFlight = 0;
  if (server.hasArg("flight")) {
    String fs = server.arg("flight");
    onlyFlight = (fs == "last") ? (int)bbCurFlight : atoi(fs.c_str());
  }
  if (from < 0) from = 0; if (from > n) from = n;
  if (count < 0) count = 0; if (count > n - from) count = n - from;
  if (from == 0 || stride > 1 || onlyFlight > 0) server.sendContent("ms,thr,roll,pitch,gr,gp,gy,spR,spP,oR,oP,o1,o2,o3,o4,itR,itP,stR,stP,stY,oY,az,yaw,spY,itY,vb,cmd,age,seq,rpm1,rpm2,rpm3,rpm4,rangeMm,rangeSeq,dx,dy,flowSeq,dtUs,flags,escAge1,escAge2,escAge3,escAge4,baroMm,altEst,px,py,terrOff,fq,flight,chirpR,chirpP,identInfo,logTick,imuUs,flowUs,rawAx,rawAy,rawAz,rawGx,rawGy,rawGz,rawStatus,axMg,ayMg,azMg,gxDps10,gyDps10,gzDps10,vxInMmS,vyInMmS,vxOutMmS,vyOutMmS\n");
  String chunk;
  int skip=from,pos=0,left=0,emitted=0;
  Codec164 reader;
  for(int i=0;i<count;){
    while(!left){
      if(id>last || g_armed || !bbFrozen || epoch!=bbFlights || xSemaphoreTake(bbLock,pdMS_TO_TICKS(5))!=pdTRUE){server.client().stop();return;}
      const auto& pg=ring164.page(id);
      bool valid=pg.id==id && epoch==bbFlights;
      if(valid && skip>=pg.rows)skip-=pg.rows;
      else if(valid){view164=pg;left=pg.rows;pos=0;reader=Codec164{};}
      xSemaphoreGive(bbLock);
      if(!valid){server.client().stop();return;}
      ++id;
    }
    BBRec r;
    if(!reader.read(view164,pos,r)){server.client().stop();return;}
    --left;if(skip){--skip;continue;}++i;
    if(onlyFlight > 0 && (int)r.flight != onlyFlight) continue;
    if((emitted++ % stride) != 0) continue;
    char l[640];
    snprintf(l, sizeof(l), "%lu,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%d,%.3f,%.1f,%.1f,%.1f,%u,%u,%u,%u,%u,%u,%u,%u,%d,%u,%d,%d,%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%u,%.2f,%.2f,%u,%lu\n",
             (unsigned long)r.ms, r.thr, r.roll / 10.0, r.pitch / 10.0, r.gr / 10.0, r.gp / 10.0, r.gy / 10.0,
             r.spR, r.spP, r.oR, r.oP, r.o1, r.o2, r.o3, r.o4, r.itR, r.itP, r.stR / 100.0, r.stP / 100.0, r.stY / 100.0,
             r.oY, r.az / 1000.0, r.yaw / 10.0, r.spY / 10.0, r.itY/10.0, r.vb,r.cmd,r.age,r.seq,
             r.rpm[0],r.rpm[1],r.rpm[2],r.rpm[3],r.rangeMm,r.rangeSeq,r.dx,r.dy,r.flowSeq,r.dtUs,r.flags,
             r.escAge[0],r.escAge[1],r.escAge[2],r.escAge[3],r.baroMm,r.altEst,r.px,r.py,r.terrOff,r.fq,r.flight, r.chirpR / 100.0, r.chirpP / 100.0, (unsigned)r.identInfo,(unsigned long)r.logTick);
    size_t end=strlen(l);
    if(!end || l[end-1]!='\n'){ server.client().stop();return; }
    int nraw=snprintf(l+end-1,sizeof l-end+1,",%lu,%lu,%d,%d,%d,%d,%d,%d,%u\n",
        (unsigned long)r.imuUs,(unsigned long)r.flowUs,r.raw[0],r.raw[1],r.raw[2],
        r.raw[3],r.raw[4],r.raw[5],(unsigned)r.rawStatus);
    if(nraw<0 || (size_t)nraw>=sizeof l-end+1){server.client().stop();return;}
    end=strlen(l);
    int nf=snprintf(l+end-1,sizeof l-end+1,",%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
         r.filtA[0],r.filtA[1],r.filtA[2],r.filtG[0],r.filtG[1],r.filtG[2],
         r.flowIn[0],r.flowIn[1],r.flowOut[0],r.flowOut[1]);
    if(nf<0 || (size_t)nf>=sizeof l-end+1){server.client().stop();return;}
    chunk += l;
    if (chunk.length() > 1800) {
      if (!server.client().connected() || g_armed || !bbFrozen) { server.client().stop(); return; }
      server.sendContent(chunk); chunk = "";
    }
  }
  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");
}

static bool canArm(String& why) {
  if (!chimeDone || otaOpen || stopPending || millis()<3500) { why="等待启动完成"; return false; }
  if (!imuPresent) { why="IMU 初始化失败"; return false; }
  if (calibrating || zeroReq) { why="正在采集陀螺零偏"; return false; }
  if (!imuOK) { why="请放稳，等待自动校准"; return false; }
  if (!bbReady) { why="黑匣子分配失败"; return false; }
  if (g_loopHz < 450 || g_loopHz>550) { why="等待控制频率稳定"; return false; }
  if (!attSeeded || !isfinite(g_roll) || !isfinite(g_pitch) ||
      !(g_az>0.90f && g_az<1.10f) || fabsf(g_roll)>6 || fabsf(g_pitch)>6) {
    why="请水平放置，倾角需在 6° 内"; return false;
  }
  if (P.sgR!=1 || P.sgP!=-1 || P.sgY!=-1 || g_rot!=90 ||
      P.idle!=0 || P.mthr<650 || P.mthr>990 ||
      !(P.angP>=2 && P.angP<=8 && P.rp>0 && P.rp<=1.5f && P.pp>0 && P.pp<=1.5f &&
        P.ri>=0 && P.ri<=1.5f && P.pi>=0 && P.pi<=1.5f &&
        P.rd>=0 && P.rd<=.025f && P.pd>=0 && P.pd<=.025f &&
        P.yp>=0 && P.yp<=1.5f && g_yi>=0 && g_yi<=2 && g_angI==0 &&
        P.mang>=5 && P.mang<=45 && P.trMax>=30 && P.trMax<=500 &&
        fabsf(P.trimR)<=5 && fabsf(P.trimP)<=5 && g_iThr>=400 && g_iThr<=650)) {
    why="检查机体方向、怠速或控制参数"; return false;
  }
  if (levelReq || !imuOK || g_fault&F_IMU) { why="等待 IMU 校准"; return false; }
  const uint32_t now=millis();
  const uint32_t sampled=batteryAt, mv=vbatMv;
  const uint32_t stale=millis()-sampled;
  if (!sampled || stale>500) { why="电压采样未更新，暂缓解锁"; return false; }
  if (mv<2900) { why="电池电压不足，静置需 ≥2.90 V"; return false; }
  if (mv>4400) { why="电压读数超过 4.40 V，请检查电池和采样"; return false; }
  // Bidir-DShot RPM telemetry is diagnostic-only and must not block flight arming.
  if (g_armed) { why="已解锁"; return false; }
  if (!accCal) { why="加速度计校准不匹配"; return false; }
  if (dirPending>=0) { why="电调临时方向待确认"; return false; }
  if (!(P.yp > 0.001f)) { why = "偏航环未启用"; return false; }
  if (g_dshotHold || g_mode != M_IDLE) { why = "请先退出测试"; return false; }
  for (int i=0;i<4;i++) if (g_jogPm[i] || g_out[i] || (lastEscAt[i] && (int32_t)(now-lastEscAt[i])<250 && g_rpm[i])) { why="请先停转"; return false; }
  if (!imuOK) { why = "IMU 未就绪"; return false; }
  if (digitalRead(PIN_PGOOD)) { why = "座子/USB 有电，禁止解锁"; return false; }
  if (g_mode == M_SPIN) { why = "起转测试中"; return false; }
  if (g_bumpCh >= 0) { why = "单路点动中"; return false; }
  if (g_thr > 0) { why = "油门不在 0"; return false; }
  if (!gyroReady(millis())) { why="请静置一秒，若仍异常请校准陀螺仪"; return false; }
  // v12.23 optical-flow health gate: the 20:14 flight had flowQuality ~0 throughout (lens obstructed / no floor texture),
  // which silently disabled position hold (posConf=0) and the quad drifted into an obstacle. Refuse to arm without flow.
  if (!flowVerified()) { why = "光流未就绪或数据不连续，请检查镜头与地面纹理"; return false; }
  if (!takeoffRangeReady(now)) { why = "起飞测距未就绪，请检查下视测距和放置位置"; return false; }
  return true;
}

static bool paired() {
  return true;
}
static bool stoppedForUpgrade() {
  if(g_armed || g_mode!=M_IDLE || g_thr || g_spin || g_bumpCh>=0 || g_dshotHold || !chimeDone || stopPending) return false;
  for(int i=0;i<4;i++) if(g_out[i] || g_rpm[i] || g_jogPm[i]) return false;
  return true;
}
// Sleep, wake and arm requests are serialized on the HTTP loop. A polling
// browser, a new connection, or an emergency stop cannot wake the ESCs.
static bool freshStoppedEsc(uint32_t now) {
  if(!stoppedForUpgrade() || lease) return false;
  for(int i=0;i<4;i++) if(!lastEscAt[i] || (int32_t)(now-lastEscAt[i])>150) return false;
  return true;
}
static void sleepEsc(){
  armChallenge=esp_random()|1u;
  escQuiet=true;
  escWaking=false;
  idleStart=0;
}
static void pollEscIdle(){
  const uint32_t now=millis();
  if(escQuiet) return;
  if(escWaking && now-wakeStart>=1800) escWaking=false;
  if(!g_armed && g_mode==M_IDLE && !lease && !otaOpen && chimeDone && !calibrating && !zeroReq){
    if(!idleStart) idleStart=now;
    else if(now-idleStart>=20000) sleepEsc();
  } else {
    idleStart=0;
  }
}
static void handleQuiet(){
  if(!paired() || otaOpen || calibrating || zeroReq || !stoppedForUpgrade() || lease) {
    server.send(409,"text/plain","busy"); return;
  }
  sleepEsc();
  sendJson("{\"ok\":1}");
}
static void handleWake(){
  if(!paired() || !escQuiet || !stoppedForUpgrade() || lease || otaOpen || calibrating || zeroReq){
    server.send(409,"text/plain","busy");return;
  }
  for(int i=0;i<4;i++) lastEscAt[i]=0;
  idleStart=wakeStart=millis();
  armChallenge=esp_random()|1u;
  escWaking=true;
  escQuiet=false;
  sendJson("{\"ok\":1}");
}
// Probe can only echo a timestamp and a status frame. Never calls an arming or output function.
static void handleProbe(){
  if(!paired() || g_armed || g_mode!=M_IDLE) {server.send(403,"text/plain","unavailable");return;}
  handleState();
}
static bool parseUint(const String& v, uint32_t& out) {
  if (!v.length() || v.length()>10) return false;
  uint64_t n=0;
  for(size_t i=0;i<v.length();i++){
    if(v[i]<'0' || v[i]>'9') return false;
    n=n*10+(v[i]-'0'); if(n>UINT32_MAX) return false;
  }
  out=(uint32_t)n; return true;
}
static bool parseDecimal(const String& v,float lo,float hi,float& out) {
  if (!v.length() || v.length()>12) return false;
  bool point=false,digit=false;
  for (size_t i=0;i<v.length();i++) {
    if (i==0 && v[i]=='-') continue;
    if (v[i]=='.' && !point) { point=true; continue; }
    if (v[i]<'0' || v[i]>'9') return false;
    digit=true;
  }
  if(!digit) return false;
  out=v.toFloat();
  return isfinite(out) && out>=lo && out<=hi;
}
static void handleArm() {
  if(server.arg("on")=="0"){stopSource=4;stopPending=true;sendJson("{\"ok\":1}");return;}
  uint32_t challenge=0,stamp=0;
  if(!paired() || server.method()!=HTTP_POST || server.arg("on")!="1" ||
      !parseUint(server.arg("challenge"),challenge) || challenge!=armChallenge ||
      !parseUint(server.arg("tick"),stamp) || millis()-stamp>400) {
    sendJson("{\"ok\":0,\"why\":\"操控页已过期，请刷新\"}");return;
  }
  String why;
  if(g_armed || lease || !canArm(why)){
    char msg[192]; snprintf(msg,sizeof(msg),"{\"ok\":0,\"why\":\"%s\"}",why.c_str());
    sendJson(msg); return;
  }
  const uint32_t nextLease=esp_random()|1u;
  armChallenge=esp_random()|1u;
  // v12.9: do NOT touch flight state from this (core 0) task. Hand the arming request to the control task
  // (core 1) and wait briefly for it to apply the reset and arm; it sets lease/g_armed/lastSeq itself.
  armReqLease = nextLease; armReqMs = millis(); armReq = true;
  const uint32_t t0 = millis();
  while (armReq && (uint32_t)(millis() - t0) < ARM_REQ_TIMEOUT_MS) delay(1);
  if (armReq || armDoneLease != nextLease || !g_armed || lease != nextLease) {
    sendJson("{\"ok\":0,\"why\":\"解锁未执行\"}"); return;
  }
  char j[96];
  snprintf(j,sizeof(j),"{\"ok\":1,\"lease\":%lu,\"tick\":%lu}",(unsigned long)nextLease,(unsigned long)millis());
  sendJson(j);
}
static bool applyStick(uint32_t id,uint32_t seq,uint32_t tick,uint32_t t,float r,float p,float y) {
  const uint32_t now=millis();
  // A rejected command returns the board clock for resync. Never renew a
  // directional command on a duplicate or remove age checks after a gap.
  if(!id || id!=lease || !seq || (seq!=lastSeq+1 && seq!=lastSeq) || now-tick>900u || t>1000 ||
     !(fabsf(r)<=1 && fabsf(p)<=1 && fabsf(y)<=1) ||
     !g_armed || stopPending || g_mode!=M_FLY ||
     (!lastSeq && (t || r || p || y))) return false;
  if(seq==lastSeq)return t==g_thr && r==g_stkRoll && p==g_stkPitch && y==g_stkYaw;
  const uint32_t gap = (g_cmdRxCnt > 0) ? (uint32_t)(now - g_lastStick) : 0u;
  if (gap > g_maxStickGapMs) g_maxStickGapMs = gap;
  ++g_cmdRxCnt;
  g_stkRoll=r; g_stkPitch=p; g_stkYaw=y; g_thr=t;
  g_lastStick=now; lastSeq=seq;
  if(!g_armed || lease!=id) { g_thr=0;return false; }
  return true;
}
static void handleStick() {
  uint32_t id=0,seq=0,t=0,tick=0;
  float r=0,p=0,y=0;
  if(!paired() || server.method()!=HTTP_POST ||
     !parseUint(server.arg("lease"),id) || !parseUint(server.arg("seq"),seq) ||
     !parseUint(server.arg("tick"),tick) || !parseUint(server.arg("thr"),t) ||
     !parseDecimal(server.arg("r"),-1,1,r) || !parseDecimal(server.arg("p"),-1,1,p) ||
     !parseDecimal(server.arg("y"),-1,1,y) || !applyStick(id,seq,tick,t,r,p,y)) {
    char reject[128];
    snprintf(reject,sizeof(reject),"{\"ok\":0,\"seq\":%lu,\"tick\":%lu,\"arm\":%d}",
             (unsigned long)lastSeq,(unsigned long)millis(),g_armed?1:0);
    sendJson(reject);return;
  }
  // v12.17: lightweight stick ack includes vb so /api/stick never blocks waiting on /api/state
  char ack[192];
  snprintf(ack, sizeof(ack), "{\"ok\":1,\"seq\":%lu,\"tick\":%lu,\"arm\":%d,\"altEst\":%d,\"tof\":%d,\"f\":%lu,\"vb\":%u,\"td\":%d,\"linkStage\":%d}",
           (unsigned long)lastSeq, (unsigned long)millis(), g_armed ? 1 : 0, (int)lrintf(altFiltMm),
           (int)rangeValue(millis()), (unsigned long)g_fault, (unsigned)vbatMv, (int)(altKfReady && touchOk && softLanding && !g_altActive),(int)linkStage);
  sendJson(ack);
}
struct __attribute__((packed)) PilotPacket {
  char kind[4], key[32];
  uint32_t nonce, boot, id, seq, tick;
  uint16_t throttle;
  int8_t r,p,y;
};
static_assert(sizeof(PilotPacket)==61,"wire format");
static bool acceptPacket(const PilotPacket& v){
  if(sizeof(PILOT_KEY)!=33 || memcmp(v.key,PILOT_KEY,32) || !v.nonce) return false;
  if(!memcmp(v.kind,"G6Q0",4))
    return !(v.boot || v.id || v.seq || v.tick || v.throttle || v.r || v.p || v.y);
  if(memcmp(v.kind,"G6C1",4) || !v.boot || v.boot!=bootId || !v.id || v.id!=lease ||
     !v.seq || !g_armed || stopPending || g_mode!=M_FLY || millis()-v.tick>350) return false;
  // A duplicate acknowledges the previous packet without extending its lifetime.
  if(v.seq==lastSeq)
    return v.throttle==g_thr && v.r==g_stkRoll && v.p==g_stkPitch && v.y==g_stkYaw;
  return applyStick(v.id,v.seq,v.tick,v.throttle,v.r,v.p,v.y);
}

// ---------------------------------------------------------------- v12.10 WebSocket control channel (port 82)
// One long-lived TCP connection carries stick frames (text "S lease seq tick thr r p y") and full state requests
// ("G") - no per-frame TCP handshake, no Connection: close, and it runs on its OWN esp_http_server instance
// (the port-81 camera stream handler loops forever, so sharing that instance would starve WS).
// The existing HTTP endpoints stay untouched as automatic fallback.
static httpd_handle_t g_wsHttpd = nullptr;
static esp_err_t wsSendText(httpd_req_t* req, const char* s, size_t n){
  httpd_ws_frame_t f; memset(&f, 0, sizeof(f));
  f.final = true; f.type = HTTPD_WS_TYPE_TEXT; f.payload = (uint8_t*)s; f.len = n;
  return httpd_ws_send_frame(req, &f);
}
static void wsBuildFullState(char* j, size_t n){
  buildStateJson(j, n);
  const size_t len = strlen(j);
  if (!len || j[len-1] != '}' || len + 300 >= n) return;
  uint32_t last[4]; for (int i = 0; i < 4; i++) last[i] = lastEscAt[i];
  const uint32_t now = millis();
  char tail[300];
  const IPAddress lip = WiFi.localIP();
  snprintf(tail, sizeof(tail), ",\"escAgeMs\":[%u,%u,%u,%u],\"stations\":%d,\"sta\":%d,\"sip\":\"%u.%u.%u.%u\",\"rssi\":%d,\"kr\":%.1f,\"kp\":%.1f,\"cr\":%.2f,\"cp\":%.2f}",
    (unsigned)escAgeMs(now,last[0]),(unsigned)escAgeMs(now,last[1]),(unsigned)escAgeMs(now,last[2]),(unsigned)escAgeMs(now,last[3]),(int)WiFi.softAPgetStationNum(),
    (WiFi.status()==WL_CONNECTED)?1:0,(unsigned)lip[0],(unsigned)lip[1],(unsigned)lip[2],(unsigned)lip[3],(int)WiFi.RSSI(),
    0.0,(double)0.0,1.0,(double)1.0);
  memcpy(j + len - 1, tail, strlen(tail) + 1);
}
static esp_err_t wsHandler(httpd_req_t* req){
  if (req->method == HTTP_GET) {
    // v12.11 (Wi-Fi bench finding): the WS reply is sent as header + payload by esp_http_server; without
    // TCP_NODELAY Nagle + delayed-ACK added ~45-60 ms to EVERY reply although ICMP was 4 ms. Set it on the socket.
    int fd = httpd_req_to_sockfd(req);
    if (fd >= 0) { int one = 1; setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)); }
    return ESP_OK;   // handshake
  }
  httpd_ws_frame_t fr; memset(&fr, 0, sizeof(fr));
  esp_err_t r = httpd_ws_recv_frame(req, &fr, 0);
  if (r != ESP_OK) return r;
  if (fr.type == HTTPD_WS_TYPE_CLOSE || fr.type == HTTPD_WS_TYPE_PING || fr.type == HTTPD_WS_TYPE_PONG) return ESP_OK;
  if (fr.len == 0 || fr.len > 160) return ESP_OK;
  char buf[161]; fr.payload = (uint8_t*)buf;
  if (httpd_ws_recv_frame(req, &fr, fr.len) != ESP_OK) return ESP_OK;
  buf[fr.len] = 0;
  char j[1400];
  if(fr.len==1 && buf[0]=='T'){
    if(!pilotStateJson(j,sizeof j))return ESP_FAIL;
    return wsSendText(req,j,strlen(j));
  }
  if (buf[0] == 'G') {
    const uint32_t gn=millis();
    if (g_lastGAt) { const uint32_t gap=gn-g_lastGAt; g_gGap=(uint16_t)constrain((float)gap,0.0f,2000.0f); }
    g_lastGAt=gn;
    wsBuildFullState(j, sizeof(j)); return wsSendText(req, j, strlen(j));
  }
  unsigned id=0, seq=0, tick=0; int thr=0; float rr=0, pp=0, yy=0;
  if (buf[0] == 'S' && sscanf(buf, "S %u %u %u %d %f %f %f", &id, &seq, &tick, &thr, &rr, &pp, &yy) == 7) {
    const bool ok = applyStick(id, seq, tick, (uint32_t)(thr < 0 ? 0 : (thr > 1000 ? 1000 : thr)),
                               constrain(rr,-1.f,1.f), constrain(pp,-1.f,1.f), constrain(yy,-1.f,1.f));
    char ack[192];
    snprintf(ack, sizeof(ack), "{\"ok\":%d,\"req\":%u,\"seq\":%lu,\"tick\":%lu,\"arm\":%d,\"altEst\":%d,\"tof\":%d,\"f\":%lu,\"td\":%d,\"linkStage\":%d}",
      ok ? 1 : 0, seq, (unsigned long)lastSeq, (unsigned long)millis(), g_armed ? 1 : 0, (int)lrintf(altFiltMm),
      (int)rangeValue(millis()), (unsigned long)g_fault, (int)(altKfReady && touchOk && softLanding && !g_altActive),(int)linkStage);
    return wsSendText(req, ack, strlen(ack));
  }
  snprintf(j, sizeof(j), "{\"ok\":0}");
  return wsSendText(req, j, strlen(j));
}
static void startWsServer(){
  if (g_wsHttpd) return;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 82; cfg.ctrl_port = 32770;
  cfg.core_id = 0; cfg.task_priority = 5; cfg.stack_size = 6144;
  cfg.max_open_sockets = 5; cfg.lru_purge_enable = true;
  cfg.recv_wait_timeout = 1; cfg.send_wait_timeout = 1;
  if (httpd_start(&g_wsHttpd, &cfg) != ESP_OK) { g_wsHttpd = nullptr; Serial.println("#ERR,WS_START"); return; }
  httpd_uri_t uri; memset(&uri, 0, sizeof(uri));
  uri.uri = "/ws"; uri.method = HTTP_GET; uri.handler = wsHandler;
  uri.is_websocket = true;   // supported_subprotocol stays NULL (memset above): a non-NULL empty string makes the
                             // esp_http_server answer with an empty Sec-WebSocket-Protocol header and browsers reject it
  if (httpd_register_uri_handler(g_wsHttpd, &uri) != ESP_OK) Serial.println("#ERR,WS_REG");
  else Serial.println("#WS,ok,port=82");
}

#ifndef R7I_TEST_HTTP
static void udpTask(void*) {
  uint8_t buf[sizeof(PilotPacket)+1];
  char reply[1028];
  for (;;) {
    const int n=udp.parsePacket();
    if(n>0) {
      const int got=udp.read(buf,sizeof(buf));
      while(udp.available()) udp.read();
      if(n==1 && got==1 && buf[0]=='X'){stopSource=5;stopPending=true;}
      else if(n==(int)sizeof(PilotPacket) && got==n) {
        PilotPacket packet;
        memcpy(&packet,buf,sizeof(packet));
        if(acceptPacket(packet)) {
          memcpy(reply,&packet.nonce,4);
          buildStateJson(reply+4,sizeof(reply)-4);
          udp.beginPacket(udp.remoteIP(), udp.remotePort());
          udp.write((const uint8_t*)reply,4+strlen(reply+4));
          udp.endPacket();
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}
#endif

static void handleParamsSet() {
  if (!paired() || g_armed || g_mode != M_IDLE || lease || otaOpen) {
    server.send(409, "text/plain", "busy"); return;
  }
  // Reject obsolete controls before applying any other fields in the request.
  if(server.hasArg("altMm") || server.hasArg("altP") ||
     server.hasArg("altD") || server.hasArg("flowP")){
    server.send(400,"text/plain","altMm is telemetry only; altP, altD and flowP are obsolete");
    return;
  }
  float v = 0;
  if (server.hasArg("angP")  && parseDecimal(server.arg("angP"),  2.0f,  8.0f,   v)) P.angP  = v;
  if (server.hasArg("rp")    && parseDecimal(server.arg("rp"),    0.05f, 1.5f,   v)) P.rp    = v;
  if (server.hasArg("ri")    && parseDecimal(server.arg("ri"),    0.0f,  1.5f,   v)) P.ri    = v;
  if (server.hasArg("rd")    && parseDecimal(server.arg("rd"),    0.0f,  0.025f, v)) P.rd    = v;
  if (server.hasArg("pp")    && parseDecimal(server.arg("pp"),    0.05f, 1.5f,   v)) P.pp    = v;
  if (server.hasArg("pi")    && parseDecimal(server.arg("pi"),    0.0f,  1.5f,   v)) P.pi    = v;
  if (server.hasArg("pd")    && parseDecimal(server.arg("pd"),    0.0f,  0.025f, v)) P.pd    = v;
  if (server.hasArg("yp")    && parseDecimal(server.arg("yp"),    0.05f, 1.5f,   v)) P.yp    = v;
  if (server.hasArg("yi")    && parseDecimal(server.arg("yi"),    0.0f,  2.0f,   v)) g_yi    = v;
  if (server.hasArg("mthr")  && parseDecimal(server.arg("mthr"),  650.0f,990.0f, v)) P.mthr  = (int)lrintf(v);
  if (server.hasArg("mang")  && parseDecimal(server.arg("mang"),  5.0f,  45.0f,  v)) P.mang  = v;
  if (server.hasArg("trMax") && parseDecimal(server.arg("trMax"), 30.0f, 500.0f, v)) P.trMax = v;
  if (server.hasArg("trimR") && parseDecimal(server.arg("trimR"), -5.0f, 5.0f,   v)) P.trimR = v;
  if (server.hasArg("trimP") && parseDecimal(server.arg("trimP"), -5.0f, 5.0f,   v)) P.trimP = v;
  if (server.hasArg("altOn") && parseDecimal(server.arg("altOn"), 0.0f,  1.0f,   v)) g_altHold = (v >= 0.5f);
  if (server.hasArg("posOn") && parseDecimal(server.arg("posOn"), 0.0f,  1.0f,   v)) g_posHold = (v >= 0.5f);
  if (server.hasArg("stkOn") && parseDecimal(server.arg("stkOn"), 0.0f,  1.0f,   v)) g_stkHoriz = (v >= 0.5f);
  if (server.hasArg("flowSR")&& parseDecimal(server.arg("flowSR"),-1.0f, 1.0f,   v)) g_flowSignR = (v < 0 ? -1.0f : 1.0f);
  if (server.hasArg("flowSP")&& parseDecimal(server.arg("flowSP"),-1.0f, 1.0f,   v)) g_flowSignP = (v < 0 ? -1.0f : 1.0f);
  if (server.hasArg("autoLand")) g_autoLandEn = (server.arg("autoLand") == "0") ? 0 : 1;
  // v12.29: excitation request (disarmed only; handler already rejects armed/busy). Never saved to NVS.
  if (server.hasArg("axis")) { uint32_t a=0; g_identAxis = (parseUint(server.arg("axis"),a) && (a==1u||a==2u)) ? (int)a : 0; }
  if (server.hasArg("ident")) g_identEn = (server.arg("ident") == "0") ? 0 : 1;
  if (server.arg("save") == "1") paramsSave();
  handleParams();
}
static void handleStop(){
  g_bumpCh=-1; g_bumpThr=0;
  stopSource=server.arg("src")=="esc"?1:server.arg("src")=="space"?2:3;
  stopPending=true;
  sendJson("{\"ok\":1,\"pending\":1}");
}
static void handleZero(){
  savedTrimR = 0.0f; savedTrimP = 0.0f;
  if(!paired() || !stoppedForUpgrade() || !imuPresent || calibrating || zeroReq) {
    server.send(409,"text/plain","busy");return;
  }
  zeroReq=true;
  sendJson("{\"ok\":1}");
}

static const char MOTOR_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>R7i 单路点动查转向</title>
<style>
body{margin:0;background:#0b1320;color:#e6f0fa;font:14px -apple-system,"PingFang SC",sans-serif;padding:16px;max-width:520px}
h1{font-size:17px;margin:0 0 8px;color:#38bdf8}
.warn{background:#2d1a1a;border:1px solid #ef4444;border-radius:10px;padding:10px 12px;margin:0 0 12px;color:#fecaca;font-size:13px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin:12px 0}
button{padding:14px 10px;border-radius:12px;border:1px solid #334155;background:#1e293b;color:#f8fafc;font-size:15px;font-weight:600;cursor:pointer}
button:active{background:#0284c7}
.stop{width:100%;background:#dc2626;border-color:#ef4444;margin-top:6px}
.box{background:#111c2e;border:1px solid #1e293b;border-radius:10px;padding:10px 12px;font-family:Consolas,monospace;font-size:13px;line-height:1.6}
</style></head><body>
<h1>R7i 单路低速点动（点动会让电机实际转动 · 不写电调设置）</h1>
<div class="warn">仅限<b>已拆四桨</b>台架使用！打开/刷新页面不触发转动；点击按钮后先发 0.25 s 唤醒零帧，再单路 18% 低油门转 0.40 s 自动停，其余三路硬锁为 0，绝不改写电调设置。俯视（镜头朝前）：M1 前左 CW / M2 前右 CCW / M3 后左 CCW / M4 后右 CW。</div>
<div class="grid">
  <button onclick="bump(1)">点动 M1 (前左 FL)</button>
  <button onclick="bump(2)">点动 M2 (前右 FR)</button>
  <button onclick="bump(3)">点动 M3 (后左 RL)</button>
  <button onclick="bump(4)">点动 M4 (后右 RR)</button>
</div>
<button class="stop" onclick="fetch('/api/stop',{method:'POST'})">立即急停</button>
<div class="box" id="st" style="margin-top:12px">读取状态中...</div>
<script>
async function bump(m){
  const r=await fetch('/api/bump?m='+m+'&thr=180&ms=400',{method:'POST'});
  const t=await r.text();
  document.getElementById('st').textContent='M'+m+' 点动返回: '+t;
  setTimeout(poll,420);
  setTimeout(poll,750);
}
async function poll(){
  try{
    const d=await (await fetch('/api/state')).json();
    document.getElementById('st').textContent=
      'vbat='+(d.vbat||0).toFixed(3)+'V  arm='+d.arm+'  hz='+d.hz+'  late='+d.late+'\n'+
      'rpm='+JSON.stringify(d.rpm)+'  tlm='+JSON.stringify(d.tlm)+'\n'+
      'escAgeMs='+JSON.stringify(d.escAgeMs);
  }catch(e){}
}
poll();
</script></body></html>)HTML";

static void handleBump() {
  if (!paired() || g_armed || g_mode != M_IDLE || lease || otaOpen || stopPending || !chimeDone) {
    server.send(409, "text/plain", "busy"); return;
  }
  uint32_t m = 0, thr = 180, ms = 400;
  if (!parseUint(server.arg("m"), m) || m < 1 || m > 4) {
    server.send(400, "text/plain", "bad motor 1..4"); return;
  }
  if (server.hasArg("thr")) parseUint(server.arg("thr"), thr);
  if (server.hasArg("ms"))  parseUint(server.arg("ms"), ms);
  if (thr < 80) thr = 80; if (thr > 260) thr = 260;
  if (ms < 100) ms = 100; if (ms > 500) ms = 500;
  const uint32_t now = millis();
  const uint32_t lead = escQuiet ? 250u : 50u;
  escQuiet = false; escWaking = false; idleStart = 0;
  g_bumpThr = (int)thr;
  g_bumpStart = now + lead;
  g_bumpUntil = now + lead + ms;
  g_bumpCh = (int)(m - 1);
  char j[112];
  snprintf(j, sizeof(j), "{\"ok\":1,\"m\":%u,\"thr\":%u,\"lead\":%u,\"ms\":%u}", (unsigned)m, (unsigned)thr, (unsigned)lead, (unsigned)ms);
  sendJson(j);
}

static const char OTA_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>固件升级</title>
<style>
body{margin:0;background:#0a111a;color:#dce8f6;font:14px -apple-system,"PingFang SC",sans-serif;padding:16px}
h1{font-size:16px;margin:6px 0 14px;color:#2fd3c0}
.card{background:#111c2c;border:1px solid #1e2c40;border-radius:12px;padding:14px;margin-bottom:10px}
input[type=file]{width:100%;font-size:12px;color:#9fb2c9}
button{width:100%;margin-top:12px;padding:13px;font-size:14px;font-weight:600;border-radius:10px;
 border:1px solid #2fd3c0;background:#123641;color:#d6fffa}
button:disabled{opacity:.45}
.hl{font-size:11.5px;color:#7d90a9;line-height:1.8}
.hl b{color:#cfe0f4}.hl i{color:#f2b544;font-style:normal}
#bar{height:6px;background:#16233a;border-radius:3px;overflow:hidden;margin-top:10px;display:none}
#bar i{display:block;height:100%;width:0;background:#2fd3c0;transition:width .2s}
#msg{font-size:12px;margin-top:10px;color:#9fb2c9;white-space:pre-wrap}
</style></head><body>
<h1>固件升级 · DroneBench</h1>
<div class="card">
  <input type="file" id="f" accept=".bin">
  <button id="go" disabled>上传并重启</button>
  <div id="bar"><i></i></div>
  <div id="msg">选一个 .bin（arduino-cli 编译产物 flight_v1.ino.bin）</div>
</div>
<div class="card hl">
  <b>注意事项</b><br>
  ① 上传中不要断电、不要关页面，约 10–20 秒<br>
  ② 只接受本机编译的 <i>flight_v1.ino.bin</i>，别传错型号的固件<br>
  ③ 刷完板子自动重启，热点会断一下，重连即可<br>
  ④ <i>全新空板第一次还是得用 USB 刷</i>，之后所有更新都能走这里
</div>
<script>
const f=document.getElementById('f'),go=document.getElementById('go'),
      bar=document.getElementById('bar'),inn=bar.firstElementChild,
      msg=document.getElementById('msg');
f.onchange=()=>{go.disabled=!f.files.length;};
go.onclick=()=>{
  const file=f.files[0]; if(!file) return;
  if(!confirm('确认刷入 '+file.name+' ？')) return;
  go.disabled=true; bar.style.display='block'; msg.textContent='上传中…';
  const x=new XMLHttpRequest();
  x.open('POST','/api/update');
  x.setRequestHeader('X-Pilot',sessionStorage.getItem('r7i-key')||'');
  x.upload.onprogress=e=>{
    if(e.lengthComputable){const p=Math.round(e.loaded*100/e.total);
      inn.style.width=p+'%'; msg.textContent='已上传 '+p+'%';}
  };
  x.onload=()=>{msg.textContent = x.status===200 ? '刷写完成，板子正在重启…' : '失败：'+x.responseText;};
  x.onerror=()=>{msg.textContent='连接中断（刷写中重启是正常的，等 10 秒重连热点）';};
  const fd=new FormData(); fd.append('firmware',file,'fw.bin');
  x.send(fd);
};
</script></body></html>)HTML";

static void handleOtaPage() {
  server.send_P(200, "text/html; charset=utf-8", OTA_HTML);
}

static void handleOtaDone() {
  const bool ok = otaFinished && !Update.hasError() && stoppedForUpgrade();
  otaFinished=false; otaOpen=false;
  server.sendHeader("Connection", "close");
  // 失败必须回非 200，页面才能显示"失败"而不是"刷写完成"
  server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : "FLASH_FAIL");
  if (ok) {
    Serial.println("#OTA,reboot");
    delay(400);
    ESP.restart();
  }
}

static void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status==UPLOAD_FILE_START) {
    otaFinished=false;
    if (!paired() || !stoppedForUpgrade()) return;
    otaOpen=Update.begin(UPDATE_SIZE_UNKNOWN);
  } else if (otaOpen && up.status==UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf,up.currentSize)!=up.currentSize) {Update.abort(); otaOpen=false;}
  } else if (otaOpen && up.status==UPLOAD_FILE_END) {
    if(stoppedForUpgrade()) otaFinished=Update.end(true);
    else Update.abort();
    otaOpen=false;
  } else if (otaOpen && up.status==UPLOAD_FILE_ABORTED) {Update.abort(); otaOpen=false;}
}

static void handleNotFound() {
  if (server.uri().startsWith("/api/")) {server.send(404,"text/plain","unavailable");return;}
  server.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.send(302, "text/plain", "");
}

// ---------------------------------------------------------------- 串口
static void sendVer() {
  uint8_t mac[6];
  esp_efuse_mac_get_default(mac);
  Serial.printf("#VER,%s,%02X:%02X:%02X:%02X:%02X:%02X,imu=0x%02X,div=1.0,dutymax=%d,hz=%d\n",
                FW_VER, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                (unsigned)IMU, DUTY_MAX, (int)CTRL_HZ);
  Serial.printf("#WIFI,ssid=%s,ip=%s,http://%s/\n",
                AP_SSID, WiFi.softAPIP().toString().c_str(), WiFi.softAPIP().toString().c_str());
}

static void handleLine(char* s) {
  if (!s[0]) return;
  if(!strcmp(s,"X") || !strcmp(s,"A,0")) { stopSource=6;stopPending=true; return; }
  if(!strcmp(s,"V")) sendVer();
  else Serial.println("#ERR,FLIGHT_PROFILE");
}

static void batterySampler(void*) {
  for (;;) {
    uint32_t sum=0;
    for(int j=0;j<5;++j) {
      vTaskDelay(pdMS_TO_TICKS(20));
      sum+=analogReadMilliVolts(PIN_VBAT);
    }
    vbatMv=(uint32_t)(sum/5.0f*VBAT_DIV);
    batteryAt=millis();
  }
}

#include "pilot_page6.h"
// Send short writes on the control AP. A stalled download must not occupy
// the HTTP task while a pilot is already flying.
static void servePilot(){
  if(g_armed || armReq || otaOpen){server.send(409,"text/plain","busy");return;}
  auto client=server.client();
  client.setNoDelay(true);
  server.sendHeader("Cache-Control","no-store");
  server.sendHeader("Vary","Accept-Encoding");
  const bool packed=server.header("Accept-Encoding").indexOf("gzip")>=0 &&
                    pilotPage6Matches(PAGE_HTML,sizeof(PAGE_HTML)-1);
  if(packed)server.sendHeader("Content-Encoding","gzip");
  const uint8_t* data=packed?pilotGz6:reinterpret_cast<const uint8_t*>(PAGE_HTML);
  const size_t bytes=packed?sizeof(pilotGz6):sizeof(PAGE_HTML)-1;
  server.setContentLength(bytes);
  server.send(200,"text/html; charset=utf-8","");
  int zeroRetries=0;
  for(size_t offset=0;offset<bytes;){
    if(!client.connected() || g_armed || armReq || otaOpen){client.stop();return;}
    const size_t n=bytes-offset>1024 ? 1024 : bytes-offset;
    const size_t sent=client.write(data+offset,n);
    if(!sent){
      if(++zeroRetries>40){client.stop();return;}
      delay(10);
      continue;
    }
    zeroRetries=0;
    offset+=sent;
    if(offset<bytes)delay(2);
  }
  client.flush();
}

void setup() {
  boardInit();
  // Allocate after camera and network startup.
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);   // USB 插着但没人读时绝不等待，否则主循环卡死、WiFi 断
  delay(180);

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setClock(400000);
  Wire.setTimeOut(6);
  imuOK = imuPresent = imuInit();
  servoInit();
  periphProbe();
#if ENABLE_CAM_VISION
  camInit();
#endif
  initMeasurements();

  pinMode(PIN_PGOOD, INPUT);
  pinMode(PIN_VBAT, INPUT);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  paramsLoad();
  // v12.16: REMOVED the v12.6 compiled-in override (P.angP=5.5, rp/pp=0.45, ri/pi=0.28, rd/pd=0.018) that silently
  // replaced the v12.15 locked baseline gains after paramsLoad (v12.15 flew the old unstable 0.45 gains: bb header
  // rp=0.45 -> same 1.4 s roll limit cycle as v12.13) and the legacy v3/v4/v5 -> v6 migration block.
  // paramsLoad/paramsDefault (with NVS pver=2) is now the single source of truth for the PID parameters.
  bootId=esp_random()|1u; armChallenge=esp_random()|1u;
  uint8_t calMac[6]={};
  const uint8_t expectedMac[]={0x10,0xbd,0xa3,0x10,0x69,0x88};
  accCal=esp_efuse_mac_get_default(calMac)==ESP_OK && memcmp(calMac,expectedMac,6)==0;
  // 开机陀螺零偏：能稳定读到数据且偏置合理才算 IMU 就绪。
  // （只信 WHO_AM_I 不够；偏置采歪了姿态环会一直满舵，比不飞更危险）
  {
    bool ok = imuOK && calibBias(1000, 500);
    if (imuOK && !ok) ok = calibBias(1000, 500);
    retryBootZero=imuOK && !ok;
    imuOK = ok;
    Serial.printf("#IMU,ok=%d,bias=%.2f,%.2f,%.2f\n",
                  imuOK ? 1 : 0, (double)gb[0], (double)gb[1], (double)gb[2]);
    if (!imuOK) Serial.println("#ERR,IMU_ZERO,静止放置后点一次「零偏校准」");
  }

  // 电池采样
  {
    uint32_t acc = 0;
    for (int i = 0; i < 8; i++) { acc += analogReadMilliVolts(PIN_VBAT); delay(2); }
    vbatMv = (uint32_t)(acc / 8.0f * VBAT_DIV);
  }

  // ---- 热点 ----
  WiFi.persistent(false);
  // v12.10: pick the least crowded 2.4 GHz channel (1/6/11) with a quick scan while still in STA mode.
  // Order matters (KingKing review): scanDelete -> mode(AP) -> setSleep(false) -> softAPConfig -> softAP -> power.
  int apCh = 6;
  {
    WiFi.mode(WIFI_STA); WiFi.disconnect();
    const int nn = WiFi.scanNetworks(false, false);
    if (nn > 0) {
      int busy[3] = {0, 0, 0};
      for (int i = 0; i < nn; i++) {
        const int ch = WiFi.channel(i);
        const int rssi = WiFi.RSSI(i);
        // v12.40-rc26-pro: fix channel-1 blind spot (ch>=1..3 -> busy[0]) so AP never lands on crowded Ch1!
        const int k = (ch >= 1 && ch <= 3) ? 0 : ((ch >= 4 && ch <= 8) ? 1 : ((ch >= 9 && ch <= 13) ? 2 : -1));
        if (k >= 0) busy[k] += (rssi > -80 ? 2 : 1);   // stronger neighbours weigh double
      }
      if (busy[0] + busy[1] + busy[2] > 0) {   // all empty -> keep channel 6
        int best = 1; if (busy[0] <= busy[best] && busy[0] <= busy[2]) best = 0; else if (busy[2] < busy[best]) best = 2;
        apCh = (best == 0) ? 1 : (best == 1 ? 6 : 11);
      }
      Serial.printf("#AP,scan=%d,busy=%d/%d/%d,ch=%d\n", nn, busy[0], busy[1], busy[2], apCh);
    }
    WiFi.scanDelete();
  }
  const bool wantSta = (IOT_SSID[0] != 0);
  WiFi.mode(wantSta ? WIFI_AP_STA : WIFI_AP);
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE); // v12.40-rc34-hwrmt: ALWAYS disable Wi-Fi Modem-Sleep in AP & AP_STA to eliminate 100ms wireless latency spikes!
  IPAddress ip(192, 168, 4, 1), gw(192, 168, 4, 1), mask(255, 255, 255, 0);
  WiFi.softAPConfig(ip, gw, mask);
  WiFi.softAP("R7i-Drone", nullptr, (uint8_t)apCh, 0, 4);
  // v12.40-rc26-pro: HT20 narrowband (+3dB SNR) + 802.11b/g/n long-range + 17 dBm (68) sweet-spot TX power
  // (removed duplicate WiFi.setTxPower(19.5dBm) below that was overwriting 17 dBm!)
  esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20);
  esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
  esp_wifi_set_max_tx_power(68);
  if (wantSta) {
    // v12.14 (KingKing): auto-reconnect on AP loss + no STA power-save (multi-room roaming watchdog drops otherwise)
    WiFi.setAutoReconnect(true);
    WiFi.begin(IOT_SSID, IOT_PASS);
    esp_wifi_set_ps(WIFI_PS_NONE);
    Serial.printf("#NET,sta_try=%s\n", IOT_SSID);   // background, non-blocking; AP stays
  }
  delay(150);
  dns.setErrorReplyCode(DNSReplyCode::NoError);
  dns.start(53, "*", WiFi.softAPIP());

  server.on("/", servePilot);
  // favicon 不许落进 302，否则浏览器每次都拉一遍整页
  server.on("/favicon.ico", []() { server.send(204, "text/plain", ""); });
  server.on("/api/state", handleState);
  server.on("/api/pilot-state", HTTP_GET, [](){
    char j[768];
    if(pilotStateJson(j,sizeof j))sendJson(j);
    else server.send(500,"text/plain","pilot state unavailable");
  });
  server.on("/api/bb", HTTP_GET, handleBB);
  server.on("/api/bbl", HTTP_GET, handleBB); // full-rate CSV alias
  server.on("/api/bbp",HTTP_GET,handlePages164);
  server.on("/api/params", HTTP_GET, handleParams);
  server.on("/api/params", HTTP_POST, handleParamsSet);
  server.on("/api/arm", HTTP_POST, handleArm);
  server.on("/api/stick", HTTP_POST, handleStick);
  server.on("/api/probe", HTTP_POST, handleProbe);
  server.on("/motor", []() { server.sendHeader("Cache-Control","no-store"); server.send_P(200, "text/html; charset=utf-8", MOTOR_HTML); });
  server.on("/api/bump", HTTP_POST, handleBump);
  server.on("/api/stop", handleStop);
  server.on("/api/zero", HTTP_POST, handleZero);
  server.on("/api/wake", HTTP_POST, handleWake);
  server.on("/api/quiet", HTTP_POST, handleQuiet);
  server.on("/update", handleOtaPage);
  server.on("/api/update", HTTP_POST, handleOtaDone, handleOtaUpload);
  server.onNotFound(handleNotFound);
  server.on("/cam", []() { server.send_P(200, "text/html; charset=utf-8", CAM_HTML); });
  server.on("/api/cam/status", []() {
  
    char buf[256];
    snprintf(buf, sizeof(buf), "{\"ok\":%d,\"err\":\"0x%x\",\"psram\":%d,\"frames\":%u,\"visLock\":%d,\"visConf\":%.1f,\"visDx\":%.2f,\"visDy\":%.2f,\"visUs\":%lu,\"visFps\":%.1f,\"visNav\":%d,\"rth\":%d}",
             g_camOK ? 1 : 0, (unsigned)g_camErr, psramFound() ? 1 : 0, (unsigned)g_camFrames,
             g_vis.locked ? 1 : 0, (double)g_vis.conf, (double)g_vis.dxPx, (double)g_vis.dyPx,
             (unsigned long)g_vis.lastUs, (double)g_vis.fps, g_visNav ? 1 : 0, g_rthActive ? 1 : 0);
    server.send(200, "application/json", buf);
  });
  server.on("/api/cam/visnav", HTTP_POST, []() {
    g_visNav = !g_visNav;
    char buf[64]; snprintf(buf, sizeof(buf), "{\"ok\":1,\"visNav\":%d}", g_visNav ? 1 : 0);
    sendJson(buf);
  });
  server.on("/api/rth", HTTP_POST, []() {
    if (g_armed && g_altActive) { g_rthActive = !g_rthActive; g_rthArriveMs = 0; }
    else g_rthActive = false;
    char buf[64]; snprintf(buf, sizeof(buf), "{\"ok\":1,\"rth\":%d}", g_rthActive ? 1 : 0);
    sendJson(buf);
  });
  server.on("/api/cam/reanchor", HTTP_POST, []() {
    portENTER_CRITICAL(&g_visMux);
    g_vis.reanchorReq = true;
    portEXIT_CRITICAL(&g_visMux);
    sendJson("{\"ok\":1,\"reanchor\":1}");
  });
  server.on("/api/cam/jpg", []() {
    // v9.7: allow low-rate FPV snapshot while armed (Core 0)
  
    if (!g_camOK) { server.send(503, "text/plain", "cam not ready"); return; }
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { server.send(503, "text/plain", "capture failed"); return; }
    server.send_P(200, "image/jpeg", (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    g_camFrames++;
  });
  server.on("/api/sensors",HTTP_GET,[](){
    const uint32_t cache = probeSnapshot;
    char body[192];
    snprintf(body,sizeof(body),
      "{\"probed\":%s,\"baroId\":%s,\"tofId\":%s,\"flowId\":%s,\"measurements\":null}",
      cache&256?"true":"false",
      !cache?"null":cache&2?"true":"false",
      !cache?"null":cache&4?"true":"false",
      !cache?"null":cache&8?"true":"false");
    server.sendHeader("Cache-Control","no-store");
    server.send(200,"application/json",body);
  });
  server.on("/api/feedback",HTTP_GET,[](){
    if(g_armed || g_mode!=M_IDLE){server.send(409,"text/plain","busy");return;}
    int o[4];
    float r=-P.rp*(P.angP*g_roll+g_gr);
    float p=-P.pp*(P.angP*g_pitch+g_gp);
    float y=-P.yp*g_gy;
    mixOutput(450,r,p,y,o);
    char out[256];
    snprintf(out,sizeof(out),"{\"revision\":\"r7i-fb1\",\"build\":\"fb2\",\"uiGuard\":6,\"accCal\":%d,\"previewOnly\":true,\"mix\":[%d,%d,%d,%d],\"axis\":[%.2f,%.2f,%.2f]}",accCal?1:0,o[0],o[1],o[2],o[3],r,p,y);
    sendJson(out);
  });
  static const char* headers[]={"X-Pilot","Accept-Encoding"};
  server.collectHeaders(headers,2);
  // v11.0: WebServer in esp32 core 3.3.2 has no setNoDelay(); small responses are flushed by send() itself
  server.begin();
#if ENABLE_CAM_VISION
  startCamStreamServer();
#endif
  startWsServer();
  bbLock=xSemaphoreCreateMutex();
  bbQ=xQueueCreate(64,sizeof(BBRec));
  const size_t avail164=ESP.getFreePsram(), reserve164=900u*1024u;
  size_t pages164=avail164>reserve164?(avail164-reserve164)/sizeof(Page164):0;
  for(;pages164>=128;pages164=pages164*7/8){
    ring164.pages=(Page164*)ps_malloc(pages164*sizeof(Page164));
    if(ring164.pages){ring164.cap=pages164;break;}
  }
  bbReady=bbQ && bbLock && ring164.pages &&
    xTaskCreatePinnedToCore(pack164,"bbpack",4096,nullptr,2,nullptr,0)==pdPASS;
  chimeDone=true; // No DShot chime commands from the flight image.
  udp.begin(4210);
  xTaskCreatePinnedToCore(udpTask, "udp", 8192, nullptr, 3, nullptr, 0);

  // ---- 控制任务 ----
  g_lastStick = millis();
  xTaskCreatePinnedToCore(batterySampler, "vbat", 3072, nullptr, 2, nullptr, 0);
  xTaskCreatePinnedToCore(ctrlTask, "ctrl", 4096, nullptr, 10, nullptr, 1);
  // v12.8: I2C/SPI sensor polling runs in its own task on core 0 (was in loop() on core 1 together with HTTP/DNS)
  xTaskCreatePinnedToCore(measTask, "meas", 4096, nullptr, 4, nullptr, 0);
#if ENABLE_CAM_VISION
  if (g_camOK) xTaskCreatePinnedToCore(visionIdleTask, "vis", 4096, nullptr, 1, nullptr, 0);
#endif

  Serial.println();
  Serial.println("#BOOT,R7i," FW_VER ",AP_MODE,X4,PID");
  sendVer();
  if (!imuOK) Serial.println("#ERR,IMU_INIT");
}

// ---------------------------------------------------------------- loop
static void measTask(void*){
  for(;;){ pollMeasurements(); vTaskDelay(1); }
}
void loop() {
  if (!g_armed) dns.processNextRequest();
  server.handleClient();
  pollEscIdle();


  while (Serial.available()) {
    static char rxBuf[255];
    static uint8_t rxLen = 0;
    const char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') { rxBuf[rxLen] = 0; if (rxLen) handleLine(rxBuf); rxLen = 0; }
    else if (rxLen < sizeof(rxBuf) - 1) rxBuf[rxLen++] = ch;
  }

  // 电池 & 遥测（20 ms）
  static uint32_t lastD = 0;
  const uint32_t now = millis();
  if (now - lastD >= 20) {
    lastD = now;
    // ADC runs independently of HTTP and serial I/O.

    if (!g_armed && Serial.availableForWrite() > 160) Serial.printf("D,%lu,%lu,%d,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%lu\n",
                  (unsigned long)now, (unsigned long)vbatMv, digitalRead(PIN_PGOOD),
                  (double)g_ax, (double)g_ay, (double)g_az,
                  (double)g_gr, (double)g_gp, (double)g_gy,
                  (int)g_out[0], (int)g_out[1], (int)g_out[2], (int)g_out[3],
                  g_armed ? 1 : 0, (unsigned long)g_fault);
  }

  { const uint8_t ids=ident168.state; digitalWrite(PIN_LED, g_armed ? (ids==2?((now/100)&1):(ids==1?((now/250)&1):HIGH)) : ((now/500)&1)); }
  // 状态快照（200 ms）：仅在未解锁且 USB 串口确实有写缓冲时组装 JSON，避免空跑抢占 Core 1
  static uint32_t lastS = 0;
  if (now - lastS >= 200) {
    lastS = now;
    if (!g_armed && Serial.availableForWrite() > 600) {
      char js[1024];
      buildStateJson(js, sizeof(js));
      Serial.printf("#S,%s\n", js);
    }
  }
  delay(g_armed ? 3 : 1);
}
