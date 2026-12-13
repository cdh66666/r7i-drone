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
#include <esp_timer.h>
#include <esp_ota_ops.h>
#include <driver/spi_master.h>
#include <esp32-hal-rmt.h>

#define FW_VER "r7i-FB2-G6"

// ---------------------------------------------------------------- 硬件（R7 室内版主控板）
static const char* AP_SSID = "R7i-G6-6988";
static const uint8_t AP_CH = 6;

// 模组脚位 → GPIO（hw_r7i/gen/design.py，11-22 重排）：DSHOT1..4 = 模组 4/5/6/7 脚 = IO4..IO7
static const int PIN_DSHOT[4] = {7, 6, 5, 4};  // 12P直连线交叉修正：M1=IO7, M2=IO6, M3=IO5, M4=IO4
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

static float g_rot = 90.0f;
static float g_yi = 0.65f;    // 偏航积分（RAM，页面每次连上写入）   // IMU 安装角（度），存 NVS "rot"

static void paramsDefault() {
  P.angP = 6.0f;
  P.rp = 0.5f; P.ri = 0.5f; P.rd = 0.01f;     // r7i：仿真推荐
  P.pp = 0.5f; P.pi = 0.5f; P.pd = 0.01f;
  P.yp = 0.80f;
  P.idle = 0; P.mthr = 900; P.mang = 25.0f;   // r7i 悬停约 700‰，700 上限飞不起来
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
  prefs.end();
}

static void paramsLoad() {
  paramsDefault();
  prefs.begin("r7i", true);
  if (prefs.isKey("angP")) {
    P.angP = prefs.getFloat("angP", P.angP);
    P.rp = prefs.getFloat("rp", P.rp); P.ri = prefs.getFloat("ri", P.ri); P.rd = prefs.getFloat("rd", P.rd);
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
  if (P.mthr < 100) P.mthr = 100; if (P.mthr > 1000) P.mthr = 1000;
  if (P.mang < 5.0f) P.mang = 5.0f; if (P.mang > 45.0f) P.mang = 45.0f;
  if (P.trMax < 30.0f) P.trMax = 30.0f; if (P.trMax > 500.0f) P.trMax = 500.0f;
  if (P.sgR != -1) P.sgR = 1;
  if (P.sgP != -1) P.sgP = 1;
  if (P.sgY != -1) P.sgY = 1;
}

// ---------------------------------------------------------------- 飞行状态
enum Mode { M_IDLE = 0, M_FLY = 1, M_SPIN = 2 };

static volatile int      g_mode = M_IDLE;
static volatile bool     g_armed = false;
static volatile int      g_thr = 0;        // 油门指令 0..1000
static volatile int      g_spin = 0;       // 起转测试 ppm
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
static uint32_t stallAt[4]={}, stallGood[4]={};
static volatile uint32_t lastEscAt[4]={};
static volatile bool escQuiet=false;
static uint32_t idleStart=0, wakeStart=0;
static volatile bool escWaking=false;
static uint32_t bootId=0;
static volatile bool otaOpen=false, otaFinished=false;
static float slewThr=0, angleItR=0, angleItP=0;
static uint32_t tiltMs=0, yawMs=0;
static volatile uint32_t missedSamples=0;
static volatile bool mixLimited=false;
#define F_YAW 16
#define F_SENSOR_TIME 32
#define F_ESC 64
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
static const float IMAX = 150.0f;    // 积分限幅 ppm
static const float DFC  = 30.0f;     // D 项低通 Hz（越低越不放大高频振动）
static float armRamp = 0;            // 解锁软启动 0→1

// 桌面调试回读（'P' 命令）：看清环内每个量，别靠猜
struct DbgT { float spR, spP, oR, oP, oY, thr, auth; };
static DbgT dbg = {0, 0, 0, 0, 0, 0, 1};

// ---------------------------------------------------------------- IMU
static float gb[3] = {0, 0, 0};      // 陀螺零偏 dps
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
        imuW(0x03, 0x24);    // CTRL2: ±8g (4096 LSB/g), 500Hz ODR
        imuW(0x04, 0x54);    // CTRL3: ±512dps (64 LSB/dps), 500Hz ODR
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
        imuW(0x03, 0x24); imuW(0x04, 0x54); imuW(0x06, 0x77); imuW(0x08, 0x03);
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
static bool imuRead(float a[3], float g[3]) {
  uint8_t b[12];
  if (!imuR(0x35, b, 12)) return false;
  uint8_t ored=0, anded=255;
  for (uint8_t v : b) { ored|=v; anded&=v; }
  if (!ored || anded==255) return false;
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

static inline void IRAM_ATTR dsSpinCyc(uint32_t start, uint32_t cyc) {
  while ((uint32_t)(esp_cpu_get_cycle_count() - start) < cyc) {}
}
static inline uint16_t IRAM_ATTR dshotFrameInv(uint16_t v11, bool tlm) {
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
static void IRAM_ATTR dshotSend(int i, uint16_t v11, bool tlm = false, bool readRpm = false) {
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
static void writeMotors(int o[4]) {
  if (g_dshotHold) return;
  if (escQuiet && !g_armed && g_mode==M_IDLE && !lease) {
    // Hold the four signal lines at a static low level. No DShot frames,
    // no commands and no writes to the ESCs. Only the control task drives GPIO.
    for (int i=0;i<4;i++) {
      g_out[i]=0;
#ifndef R7I_TEST_HTTP
      GPIO.out_w1tc = (1u<<PIN_DSHOT[i]);
      GPIO.enable_w1ts = (1u<<PIN_DSHOT[i]);
#endif
    }
    return;
  }
  for (int i = 0; i < 4; i++) {
    int v = o[i];
    if (!g_armed || g_mode!=M_FLY || stopPending || !lease) v=0;
    if (v < 0) v = 0; if (v > DUTY_MAX) v = DUTY_MAX;
    g_out[i] = v;
    dshotSend(i, v == 0 ? 0 : (uint16_t)(48 + (uint32_t)v * 1999u / 1000u), false, (i == (int)g_tlmRR));
  }
  g_tlmRR = (uint8_t)((g_tlmRR + 1u) & 3u);
}

static void motorsOff() { int o[4] = {0, 0, 0, 0}; writeMotors(o); }

static void boardInit() {
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_DSHOT[i], INPUT_PULLUP);
    digitalWrite(PIN_DSHOT[i], HIGH);
    pinMode(PIN_DSHOT[i], OUTPUT);
    digitalWrite(PIN_DSHOT[i], HIGH);
    gpio_pullup_en((gpio_num_t)PIN_DSHOT[i]);
    dsOK[i] = true; // Bidirectional DShot300 (idle HIGH)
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
static bool hasRanger=false, hasFlow=false;
static volatile int16_t tofMm=-1,flowX=0,flowY=0;
static volatile uint8_t tofStatus=255,flowQuality=0;
static volatile uint32_t tofAt=0,tofSeq=0,flowSeq=0;
static int rangeValue(uint32_t now) {
  return (tofStatus==0 && now-tofAt<150 && tofMm>=40 && tofMm<=1300) ? tofMm : -1;
}
static void initMeasurements(){
  if(periph&4){
    ranger.setTimeout(100);
    hasRanger=ranger.init() && ranger.setDistanceMode(VL53L1X::Short) &&
              ranger.setMeasurementTimingBudget(30000);
    if(hasRanger) ranger.startContinuous(40);
  }
  if(periph&8) hasFlow=optical.begin();
}
static void pollMeasurements(){
  static uint32_t nextRange=0,nextFlow=0;
  const uint32_t now=millis();
  if(g_dshotHold || otaOpen) return;
  if(hasRanger && (int32_t)(now-nextRange)>=0){
    nextRange=now+10;
    if(ranger.dataReady() && !ranger.last_status){
      const int mm=ranger.read(false);
      tofStatus=ranger.last_status ? 255 : (uint8_t)ranger.ranging_data.range_status;
      tofMm=mm; tofAt=now; ++tofSeq;
    }
  }
  if(hasFlow && (int32_t)(now-nextFlow)>=0){
    nextFlow=now+20;
    int16_t dx=0,dy=0;
    optical.readMotionCount(&dx,&dy);
    SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE3));
    flowQuality=flowSpiR(0x07);
    SPI.endTransaction();
    flowX=dx; flowY=dy; ++flowSeq;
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
  // Preserve roll/pitch priority. Do not increase commanded average thrust.
  if (thr<=0 || !isfinite(oR) || !isfinite(oP) || !isfinite(oY)) {
    for(int i=0;i<4;i++) o[i]=0;
    return;
  }
  const float cap=P.mthr;
  const float floor=thr>=180 ? 55.f : 0.f;
  const float room=fmaxf(0.f,fminf(thr-floor,(cap-floor)*0.5f));
  const float span=fabsf(oR)+fabsf(oP);
  const float scale=span>room ? room/span : 1.f;
  const float r=copysignf(fminf(floorf(room),roundf(fabsf(oR*scale))),oR);
  const float roomP=fmaxf(0.f,floorf(room)-fabsf(r));
  const float p=copysignf(fminf(roomP,roundf(fabsf(oP*scale))),oP);
  float c[4]={r+p,-r+p,r-p,-r-p};
  float center=fminf((float)thr,cap-fabsf(r)-fabsf(p));
  const int sign[4]={-1,1,1,-1};
  float yawRoom=fminf(125.f,0.24f*thr);
  // Preserve some differential yaw even at full collective without clipping the low side.
  const float reserve=fminf(55.f,roundf(fabsf(oY)));
  const float low=floor+fabsf(r)+fabsf(p);
  center=fminf(center,fmaxf(low,cap-fabsf(r)-fabsf(p)-reserve));
  for(int i=0;i<4;i++){
    float v=center+c[i];
    yawRoom=fminf(yawRoom,sign[i]*oY>0 ? cap-v : v-floor);
  }
  float y=copysignf(fminf(roundf(fabsf(oY)),floorf(fmaxf(0.f,yawRoom))),oY);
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
struct BBRec { uint32_t ms; int16_t thr, roll, pitch, gr, gp, gy, spR, spP, oR, oP, o1, o2, o3, o4, itR, itP, stR, stP, oY, az, yaw, spY, itY, rangeMm, dx, dy;
  uint16_t vb, cmd, age, seq, rpm[4], rangeSeq, flowSeq, dtUs, flags;
};
static const int BBN = 10000;
static BBRec* bb = nullptr;
static volatile int bbHead = 0, bbCount = 0;
static volatile uint32_t bbReason = 0, bbSeq = 0;
static volatile bool bbFrozen = true;
static int g_iThr = 490;
static int g_vcomp = 1;
static float g_angI = 0.0f;   // 角度积分（°/s 每 °·s），只在空中积，地上清零      // 电压补偿开关
static int dirPending=-1;
static float g_oY = 0;   // 输出油门低于这个（‰）时不积分：还在地上时积分会越攒越歪，一离地就猛地一歪
static Params bbParams;
static int bbIThr;
static float bbYi, bbAngI;
static void bbStart() {
  bbParams = P; bbIThr = g_iThr; bbYi = g_yi; bbAngI = g_angI;
  bbHead = 0; bbCount = 0; bbReason = 0; bbFrozen = false;  yawF = 0; }

static void disarm(uint32_t fault) {
  lease=0; armChallenge=esp_random()|1u;
  g_stkRoll=0; g_stkPitch=0; g_stkYaw=0;
  slewThr=angleItR=angleItP=0; tiltMs=yawMs=0; mixLimited=false;
  for(int i=0;i<4;i++) stallAt[i]=0;
  for(int i=0;i<4;i++) g_jogPm[i]=0;
  if (g_armed && !bbFrozen) { bbFrozen = true; bbReason = fault; bbSeq++; }
  g_armed = false;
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
    if (!imuRead(a,g)) return false;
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
static void controlStep(float dt) {
  float a[3], gr[3];
  const bool ok = imuRead(a, gr);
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
    // 低通（振动抑制，60 Hz 足够，再低会吃掉相位裕度）
    for (int i = 0; i < 3; i++) { fa[i] = lpfStep(fa[i], a[i], dt, 60.0f); fg[i] = lpfStep(fg[i], gr[i], dt, 60.0f); }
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
      const int outAvg = (g_out[0] + g_out[1] + g_out[2] + g_out[3]) / 4;
      float R = (g_armed && outAvg > g_iThr) ? 3.0f : 0.03f;
      if (fabsf(amag - 1.0f) > 0.15f) R = 30.0f;
      // Transform body rates to Euler angle rates while the aircraft is near level.
      const float phi=rollF/R2D, theta=constrain(pitchF,-70.f,70.f)/R2D;
      const float sr=sinf(phi), cr=cosf(phi);
      const float dotR=br + (bp*sr + by*cr)*tanf(theta);
      const float dotP=bp*cr - by*sr;
      if (amag<0.4f || amag>1.8f) R=1.e8f;
      if (g_armed && outAvg>g_iThr) {
        // Accelerometers measure specific force, including sustained horizontal acceleration.
        // Never learn a fictitious gyro bias from an in-flight attitude command.
        rollF+=dotR*dt; pitchF+=dotP*dt;
        if(fabsf(amag-1.f)<0.06f && fabsf(g_gr)+fabsf(g_gp)<12.f &&
           fabsf(g_stkRoll)+fabsf(g_stkPitch)<0.03f){
          rollF+=constrain(rollA-rollF,-1.5f,1.5f)*dt*.05f;
          pitchF+=constrain(pitchA-pitchF,-1.5f,1.5f)*dt*.05f;
        }
        kR.seed(rollF); kP.seed(pitchF);
      } else {
        rollF  = kR.step(rollA,  dotR, dt, R);
        pitchF = kP.step(pitchA, dotP, dt, R);
      }
    }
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

  if (g_armed && (int32_t)(nowMs-g_lastStick)>500) disarm(F_LINK);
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
  if (fabsf(g_gy)>230.0f) {
    if (!yawMs) yawMs=nowMs;
    if (nowMs-yawMs>160) { disarm(F_YAW); return; }
  } else yawMs=0;
  if (vbatMv<=1000 || (int32_t)(nowMs-batteryAt)>1000) { disarm(F_BATT); return; }
  // Require corroboration by fresh ESC replies before declaring a stopped rotor.
  for(int i=0;i<4;i++){
    if(g_out[i]>=230 && g_rpm[i]==0 && (int32_t)(nowMs-lastEscAt[i])<40) {
      if(!stallAt[i]) {stallAt[i]=nowMs; stallGood[i]=g_tlmOk[i];}
      if(nowMs-stallAt[i]>=180 && g_tlmOk[i]-stallGood[i]>=8){disarm(F_ESC);return;}
    } else stallAt[i]=0;
  }

  static uint32_t lowMs = 0, critMs = 0, lastArm = 0; static bool lowBat = false; static int lowCap = 0; static float thrAvg = 0;
  if (g_armMs != lastArm) { lastArm = g_armMs; lowMs = critMs = 0; lowBat = false; thrAvg = 0; }   // 每次解锁清零
  if (vbatMv > 1000 && vbatMv < 3000) { if (!critMs) critMs = nowMs; if (nowMs - critMs > 500) { disarm(F_BATT); return; } } else critMs = 0;
  if (vbatMv > 1000 && vbatMv < 3250) {
    if (!lowMs) lowMs = nowMs;
    if (!lowBat && nowMs - lowMs > 2000) { lowBat = true; lowCap = (int)(thrAvg * 0.94f); g_fault |= F_BATT; Serial.println("#WARN,LOWBAT"); }
  } else lowMs = 0;

  // ---- 油门与权限（先算，积分项要按权限缩放）----
  // 油门：0 指令 = 怠速，满指令 = 最大油门
  // Positive throttle slew only. Releasing to zero or stopping never ramps down.
  const int requested=g_thr;
  slewThr=fminf((float)requested, slewThr+dt*420.f);
  int thr = requested<=0 ? 0 : P.idle + (int)(slewThr * (float)(P.mthr - P.idle) / 1000.0f);
  if (thr < 0) thr = 0; if (thr > P.mthr) thr = P.mthr;
  thrAvg += (thr - thrAvg) * (1.0f / CTRL_HZ); if (lowBat && thr > lowCap) thr = lowCap;      // 低压缓降，推杆推不上去
  if (g_vcomp && vbatMv > 3000 && thr > 0) {
    float vc = 3950.0f / (float)vbatMv;
    if (vc < 0.92f) vc = 0.92f; if (vc > 1.10f) vc = 1.10f;
    thr = (int)(thr * vc); if (thr > P.mthr) thr = P.mthr;
  }

  // 控制权限随油门渐入：台面上（油门≈0）姿态环不介入，四路同速、不抖；
  // 推到 6% 行程开始给权限，25% 行程给满。
  const int range = P.mthr - P.idle;
  float auth = 1.0f;
  if (range > 20) {
    const float x = (float)(thr - P.idle) / (float)range;
    const float X0 = 0.06f, X1 = 0.25f;
    auth = (x - X0) / (X1 - X0);
    if (auth < 0) auth = 0; if (auth > 1) auth = 1;
  }
  armRamp += dt * 2.0f;
  if (armRamp > 1.0f) armRamp = 1.0f;
  const float k = armRamp * auth;

  // 参数同步。I 项的累加也乘权限：油门没推起来时不积累积分，避免一起飞就满舵。
  // Let a saturated axis unwind. Only reject increments that deepen saturation.
  const float kI = (thr >= g_iThr) ? k : 0.0f;
  if (thr < g_iThr) { pidR.it = 0; pidP.it = 0; }
  pidR.kp = P.rp; pidR.ki = P.ri * kI; pidR.kd = P.rd;
  pidP.kp = P.pp; pidP.ki = P.pi * kI; pidP.kd = P.pd;
  pidY.kp = P.yp; pidY.ki = g_yi * kI; pidY.kd = 0;
  if (thr < g_iThr) pidY.it = 0;

  // 角度外环 → 角速度设定
  const float tRoll  = g_stkRoll  * fminf(P.mang, 8.f);
  const float tPitch = g_stkPitch * fminf(P.mang, 8.f);
  float spR = P.angP * (tRoll  - rollF);
  float spP = P.angP * (tPitch - pitchF);
  {
    float &aiR=angleItR, &aiP=angleItP;
    if (thr >= g_iThr && g_angI > 0.001f) {
      aiR += (tRoll - rollF) * dt; aiP += (tPitch - pitchF) * dt;
      const float lim = 30.0f / g_angI;
      if (aiR > lim) aiR = lim; if (aiR < -lim) aiR = -lim;
      if (aiP > lim) aiP = lim; if (aiP < -lim) aiP = -lim;
    } else { aiR = 0; aiP = 0; }
    spR += g_angI * aiR; spP += g_angI * aiP;
  }
  float spY = g_stkYaw * 45.0f;
  if (spR >  P.trMax) spR =  P.trMax; if (spR < -P.trMax) spR = -P.trMax;
  if (spP >  P.trMax) spP =  P.trMax; if (spP < -P.trMax) spP = -P.trMax;

  // 角速度内环
  const float prevIR=pidR.it, prevIP=pidP.it, prevIY=pidY.it;
  const float oR = pidR.step(spR, g_gr, dt, IMAX, DFC);
  const float oP = pidP.step(spP, g_gp, dt, IMAX, DFC);
  float oY = (P.yp > 0.001f) ? pidY.step(spY, g_gy, dt, IMAX, DFC) : 0.0f;
  // No automatic yaw excitation or gyro sign changes.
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
  if ((oR*k-actR)*(spR-g_gr)>0 && fabsf(oR*k-actR)>1) pidR.it=prevIR;
  if ((oP*k-actP)*(spP-g_gp)>0 && fabsf(oP*k-actP)>1) pidP.it=prevIP;
  if ((oY*k-actY)*(spY-g_gy)>0 && fabsf(oY*k-actY)>1) pidY.it=prevIY;
  if (!g_armed || g_mode!=M_FLY) { motorsOff(); return; }
  writeMotors(o);
  if (bb && !bbFrozen) {
    BBRec& r = bb[bbHead];
    r.ms = millis(); r.thr = thr;
    r.roll = (int16_t)(rollF * 10); r.pitch = (int16_t)(pitchF * 10);
    r.gr = (int16_t)(g_gr * 10); r.gp = (int16_t)(g_gp * 10); r.gy = (int16_t)(g_gy * 10);
    r.spR = (int16_t)spR; r.spP = (int16_t)spP; r.oR = (int16_t)(oR * k); r.oP = (int16_t)(oP * k);
    r.o1 = o[0]; r.o2 = o[1]; r.o3 = o[2]; r.o4 = o[3];
    r.itR = (int16_t)pidR.it; r.itP = (int16_t)pidP.it;
    r.stR = (int16_t)(g_stkRoll * 100); r.stP = (int16_t)(g_stkPitch * 100);
    r.oY = (int16_t)(oY * k); r.az = (int16_t)(g_az * 1000); r.yaw = (int16_t)(yawF * 10); r.spY = (int16_t)lrintf(spY * 10);
    r.itY=lrintf(pidY.it*10); r.vb=vbatMv; r.cmd=requested;
    r.age=(uint16_t)(millis()-g_lastStick); r.seq=lastSeq;
    r.rangeMm=rangeValue(nowMs); r.rangeSeq=tofSeq;
    r.dx=flowX; r.dy=flowY; r.flowSeq=flowSeq;
    for(int i=0;i<4;i++) r.rpm[i]=(uint16_t)g_rpm[i];
    r.dtUs=lrintf(dt*1.e6f); r.flags=(mixLimited?1:0)|(lowBat?2:0);
    bbHead = (bbHead + 1) % BBN;
    if (bbCount < BBN) bbCount++;
  }
}

// 控制任务：core 1，250 Hz。WiFi 在 core 0，互不抢时间。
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

    if(stopPending) { disarm(0); stopPending=false; }
    const uint32_t us=lrintf(dt*1.e6f);
    if(imuOK && !calibrating && !zeroReq && millis()-g_zeroMs>100) {
      if(us>maxPeriod) maxPeriod=us;
      if(us>5000) longPeriods++;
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
</style></head>
<body>
<header><div class="top"><div class="flex"><div class="brand">R7<span>i</span><i>G6</i></div><div class="name">飞行控制台</div></div>
<div class="pills"><div class="badge" id="link"><i class="dot"></i><span id="linkText">连接中</span></div><div class="badge mono" id="hz">— Hz</div><div class="badge mono" id="vb">— V</div></div></div></header>
<main>
<section class="status" id="status"><div class="flex"><i class="lamp"></i><div aria-live="polite"><strong id="headline">正在读取飞控</strong><div class="sub" id="info">未解锁，等待实时回传</div><div id="fault"></div></div></div><button id="stop">■ 急停 <kbd>空格</kbd></button></section>
<div class="grid">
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
<div class="row" style="margin-top:10px"><span class="tiny" id="sleepInfo">停稳 45 秒后静默待机</span><button id="sleep" style="font-size:13px;padding:7px 10px" disabled>立即静默</button></div></div>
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
<button id="arm" class="unlock" disabled>长按 1 秒解锁</button>
</section>
<section class="card power">
<div class="row"><h2>手动油门</h2><span class="pill">无定高</span></div>
<div class="gauge"><div class="track"><i id="fill"></i><span></span><b id="actual"></b></div><div class="gkeys">
<button data-key="ArrowUp"><kbd>↑</kbd>增加油门</button>
<div><div class="read"><span id="throttle">0.0</span><small>%</small></div><div class="sub">四路均值 <span id="mean">—</span></div></div>
<button data-key="ArrowDown"><kbd>↓</kbd>减小油门</button>
</div></div>
<div class="hint">按住调节，松开保持当前油门。离地前后都需手动控高。空格会立刻断推力，有坠落风险。</div>
<div class="sub" id="ack">等待操控回执</div>
</section>
</div>
<section class="card foot">
<div><span class="tiny">控制模式</span><b id="mode">自稳 · 手动油门</b></div>
<div><span class="tiny">偏航角速度环</span><b id="yp">—</b></div>
<div><span class="tiny">向下测距 · 仅监测</span><b id="tof">—</b></div>
<div><span class="tiny">光流 · 仅监测</span><b id="flow">—</b></div>
<div><span class="tiny">黑匣子 · 最近 20 秒</span><b id="bb">等待记录</b></div>
</section>
<div class="fine">首次带动力测试请用固定试验架，远离桨盘，勿手持。切换窗口、页面失焦或通信超时会触发停机。恢复连接后需重新解锁。<span id="logLink"></span></div>
</main>
<script>
'use strict';
const $=id=>document.getElementById(id),text=(id,v)=>{$(id).textContent=v};
const local=location.hostname==='127.0.0.1'&&location.port==='8791',token='__LOCAL_NONCE__';
const keys=new Set(),fingers=new Map(),buttons=[...document.querySelectorAll('[data-key]')];
const directions=buttons.map(b=>b.dataset.key);
const motors=['M1 前左 ↻','M2 前右 ↺','M3 后左 ↺','M4 后右 ↻'];
$('motors').innerHTML=motors.map((m,i)=>`<div class="motor"><div class="row"><span>${m}</span><b id="m${i}">—</b></div><i id="bar${i}"></i></div>`).join('');
if(local)$('logLink').innerHTML=' <a href="/" target="_blank" rel="noopener">查看遥测记录</a>';
let state=null,at=-1e9,rtt=0,good=0,gen=0,owner=0,seq=0,armedAt=0,throttle=0,ackAt=0;
let arming=false,practice=false,holding=null,busy=false,polling=false,note='',noteUntil=0,confirmStop=false;
let lastFrame=performance.now(),zeroAt=-1,zeroTime=0,stopBusy=false,readyAt=0;
const has=k=>keys.has(k)||[...fingers.values()].includes(k);
const fresh=()=>performance.now()-at<380;
const enabled=()=>practice||!!(owner&&seq>0&&fresh());
const ready=()=>local&&!practice&&!arming&&!owner&&!confirmStop&&zeroAt<0&&fresh()&&good>=6&&state&&state.guard===6&&!state.arm&&state.mode===0&&state.imu&&state.still&&!state.cal&&state.yp>0&&!state.block&&!state.saving&&state.paired===1&&!state.d.some(Boolean)&&!state.rpm.some(Boolean)&&state.thr===0;
const zeroReady=()=>local&&!practice&&!arming&&!owner&&!confirmStop&&fresh()&&state?.guard===6&&state.paired===1&&!state.arm&&!state.mode&&!state.cal&&!state.saving&&!state.d.some(Boolean)&&!state.rpm.some(Boolean)&&zeroAt<0;
function message(msg,ms=4000){note=msg;noteUntil=performance.now()+ms}
function clear(){keys.clear();fingers.clear();throttle=0;buttons.forEach(b=>b.classList.remove('down'))}
function faults(f){return ['IMU 异常','操控失联','倾角过大','低电压或电压数据失效','偏航过速','控制超时','电机停转'].filter((x,i)=>f&(1<<i)).join('、')}
async function api(path,data=null,limit=350){
  const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),limit);
  try{
    const options={cache:'no-store',signal:controller.signal,redirect:'error',headers:{}};
    if(local)options.headers['X-Console']=token;
    if(data!==null){options.method='POST';options.body=new URLSearchParams(data)}
    const res=await fetch('/api/'+path,options);
    if(!res.ok)throw Error('HTTP '+res.status);
    return await res.json();
  }finally{clearTimeout(timer)}
}
function accept(s,start){
  if(s.guard!==6||!Number.isInteger(s.tick)||!s.boot||!Array.isArray(s.d)||s.d.length!==4||!Array.isArray(s.rpm)||s.rpm.length!==4||![s.roll,s.pitch,s.gy,s.hz,s.vb].every(Number.isFinite))throw Error('固件或数据不匹配');
  if(state&&s.boot!==state.boot){good=0;cancelHold();if(owner)throw Error('飞控已重启')}
  if(state&&state.boot===s.boot&&(((s.tick-state.tick)>>>0)>2147483647||s.tick===state.tick))throw Error('回传过期');
  const now=performance.now();rtt=Math.round(now-start);
  if(rtt>270)throw Error('通信延迟过高');
  good=(rtt<145&&now-at<380)?Math.min(good+1,20):0;
  at=now;state=s;if(practice&&s.arm){clear();practice=false}
  if(confirmStop&&!s.arm&&!s.mode&&!s.thr&&!s.d.some(Boolean)&&!s.rpm.some(Boolean)){confirmStop=false;message('已确认四路输出及转速归零')}
  if(zeroAt>=0&&s.zeroAt!==zeroAt&&s.imu&&s.still){zeroAt=-1;message('零偏已重新校准')}
  if(zeroAt>=0&&now-zeroTime>8000){zeroAt=-1;message('校准尚未通过，请检查振动和 IMU')}
}
function render(){
  const s=state,live=fresh()&&s,control=enabled(),now=performance.now();
  $('link').className='badge '+(live?'ok':'bad');text('linkText',live?rtt+' ms':'等待连接');
  text('hz',live?s.hz+' Hz':'— Hz');text('vb',live?(s.vb/1000).toFixed(2)+' V':'— V');
  let h='正在连接无人机',detail='检查 WLAN 2 是否已连接 R7i-G6-6988',style='';
  if(practice){h='按键练习 · 不发送操控';detail='仪表仍显示实机数据。退出练习后油门清零。';style='practice'}
  else if(confirmStop){h='等待停转回传';detail='若电机仍在转，远离桨盘并安全断电';style='bad'}
  else if(!live){style='bad';if(s)h='失去回传 · 控制已撤销'}
  else if(owner){h=seq?'已解锁 · 手动控高':'正在核对零油门';detail=s.sat?'输出受限，减小指令幅度':'松开方向键回平，松开上下键保留油门';style='flying'}
  else if(arming){h='正在申请控制权';detail='保持零油门'}
  else if(s.arm){h='其他页面正在操控';detail='本页只读，仍可急停';style='bad'}
  else if(!local||s.paired!==1){h='只读监看';detail='请通过本机飞行控制台操作'}
  else if(s.saving){h='正在保存黑匣子';detail='保持供电，保存完成后可继续'}
  else if(zeroAt>=0||s.cal){h='正在重校陀螺仪';detail='请水平放稳，等待零偏更新'}
  else if(s.quiet){h='电调静默待机 · 已锁定';detail='点「唤醒电调」恢复零油门回传。唤醒不会解锁。'}
  else if(s.waking){h='正在唤醒电调';detail='等待四路重新回报零转速，可能有短促提示音'}
  else if(s.block){h=s.block;detail='已锁定 · 条件满足后自动重新检查'}
  else if(ready()){h='自检通过 · 已锁定';detail='确认桨盘周围无人，再长按解锁。解锁时油门为零。';style='ok'}
  else {h='正在检查通信';detail='等待连续低延迟回传 '+Math.min(good,6)+' / 6'}
  if(noteUntil>now&&!practice&&!confirmStop&&!owner)detail=note;
  text('headline',h);text('info',detail);$('status').className='status '+style;
  text('fault',live&&s.f?(s.arm?'告警 · ':'上次保护 · ')+faults(s.f):'');
  $('arm').disabled=!ready();$('practice').disabled=!!(owner||arming||confirmStop||s?.arm)&&!practice;
  $('sleep').disabled=!zeroReady()||s?.waking||sleepBusy||s?.quiet===undefined;
  text('sleep',live&&s.quiet?'唤醒电调':'立即静默');
  text('sleepInfo',!live?'等待连接':s.quiet?'已暂停四路转速回传':s.waking?'正在恢复零油门回传':s.arm?'已解锁，静默不可用':'停稳 45 秒后静默待机');
  text('practice',practice?'退出练习':'练习按键');$('zero').disabled=!zeroReady();
  buttons.forEach(b=>{b.disabled=!control;b.classList.toggle('down',control&&has(b.dataset.key))});
  text('throttle',(throttle/10).toFixed(1));$('fill').style.height=throttle/10+'%';
  const average=live?s.d.reduce((a,b)=>a+b,0)/40:0;
  text('mean',live?average.toFixed(1)+'%':'—');$('actual').style.bottom=Math.min(98,average)+'%';
  text('ack',practice?'模拟输入 · 不送出':owner?'回执 #'+seq+' · '+Math.round(now-ackAt)+' ms 前':live?'电机转速单位为 RPM':'回传中断');
  text('imu',live?(s.imu?(s.still?'IMU 已静置':'IMU 在线'):'IMU 校准中'):'IMU 离线');
  $('horizon').setAttribute('transform',live?`rotate(${-s.roll} 165 112) translate(0 ${3*s.pitch})`:'');
  $('horizon').style.opacity=live?1:.2;
  for(const [id,key,unit] of [['roll','roll','°'],['pitch','pitch','°'],['yaw','gy','°/s']])text(id,live?s[key].toFixed(1)+unit:'—');
  motors.forEach((_,i)=>{text('m'+i,live&&!s.quiet&&!s.waking?s.rpm[i]:'—');$('bar'+i).style.width=live?s.d[i]/10+'%':'0'});
  text('yp',!live?'—':s.yp>0?'已启用 · P '+s.yp.toFixed(2):'未启用');
  text('tof',live&&s.tof>0?s.tof+' mm':'无有效距离');
  text('flow',live&&s.fn>0?'质量 '+s.fq+' · '+s.fx+' / '+s.fy:'等待数据');
  text('bb',live?(s.saving?'保存中':s.frames?(s.saved?'已保存 ':'')+s.frames+' 帧':'等待记录'):'—');
  text('mode',practice?'离线按键练习':'自稳 · 手动油门');
}
async function poll(){
  if(polling||owner||arming||document.hidden)return;
  polling=true;const mine=gen,start=performance.now();
  try{
    const s=await api('state',null,330);
    if(mine===gen&&!owner&&!arming)accept(s,start);
  }catch(e){if(mine===gen){good=0;cancelHold();if(!fresh())message('等待有效遥测 · '+e.message,800)}}
  finally{polling=false;render()}
}
function cancelHold(){
  holding=null;$('arm').style.setProperty('--hold','0%');
}
function stop(reason,force=false){
  const send=!!((force&&!practice)||owner||arming);
  ++gen;cancelHold();clear();owner=0;seq=0;arming=false;practice=false;busy=false;good=0;
  if(send){
    confirmStop=true;
    if(!stopBusy){
      stopBusy=true;
      fetch('/api/stop',{method:'POST',body:'',keepalive:true,headers:local?{'X-Console':token}:{}}).catch(()=>{}).finally(()=>stopBusy=false);
    }
  }
  message(reason);render();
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
  }catch(e){if(mine===gen)stop('未收到解锁确认',true)}
  finally{if(mine===gen)render()}
}
async function pump(){
  if(!owner||busy)return;
  const start=performance.now(),mine=gen,next=seq+1,first=seq===0;
  if(!fresh()||start-ackAt>320||document.hidden||!document.hasFocus()){stop('控制超时');return}
  const axis=(a,b)=>first?0:Number(has(a))-Number(has(b));
  const cmd={lease:owner,seq:next,tick:state.tick,thr:first?0:Math.round(throttle),r:axis('KeyD','KeyA'),p:axis('KeyS','KeyW'),y:axis('KeyE','KeyQ')};
  busy=true;
  try{
    const s=await api('stick',cmd,280);
    if(mine!==gen)return;
    if(s.boot!==state.boot||s.ack!==next||s.thr!==cmd.thr||!s.arm||s.mode!==1)throw Error('回执不匹配');
    accept(s,start);seq=next;ackAt=at;
  }catch(e){if(mine===gen)stop('操控中断 · '+e.message)}
  finally{if(mine===gen){busy=false;render()}}
}
$('arm').onpointerdown=e=>{
  if(e.button!==0||!e.isPrimary||!ready()||holding)return;
  e.preventDefault();$('arm').setPointerCapture(e.pointerId);holding={id:e.pointerId,start:performance.now()};
};
for(const ev of ['pointerup','pointercancel','lostpointercapture'])$('arm').addEventListener(ev,cancelHold);
$('arm').onpointermove=e=>{if(holding){const r=$('arm').getBoundingClientRect();if(e.clientX<r.left||e.clientX>r.right||e.clientY<r.top||e.clientY>r.bottom)cancelHold()}};
$('stop').onpointerdown=e=>{e.preventDefault();stop('手动急停',true)};
$('stop').onclick=e=>{if(e.detail===0)stop('手动急停',true)};
$('practice').onclick=()=>{if(owner||arming||confirmStop||state?.arm&&!practice)return;cancelHold();clear();practice=!practice;render()};
let sleepBusy=false;
$('sleep').onclick=async()=>{
  if(!zeroReady()||state.waking||sleepBusy)return;
  const op=state.quiet?'wake':'quiet';
  cancelHold();sleepBusy=true;good=0;noteUntil=0;render();
  try{if(!(await api(op,{},500)).ok)throw Error('busy')}
  catch(e){message('指令未确认，请以飞控回传为准')}
  finally{sleepBusy=false;poll()}
};
$('zero').onclick=async()=>{
  if(!zeroReady())return;
  cancelHold();zeroAt=state.zeroAt;zeroTime=performance.now();good=0;message('正在重校，请静置');render();
  try{const r=await api('zero',{});if(!r.ok)throw Error('busy')}catch(e){zeroAt=-1;message('重校请求未被确认')}
};
for(const b of buttons){
  b.onpointerdown=e=>{if(!enabled()||e.button!==0)return;e.preventDefault();b.setPointerCapture(e.pointerId);fingers.set(e.pointerId,b.dataset.key);render()};
  for(const ev of ['pointerup','pointercancel','lostpointercapture'])b.addEventListener(ev,e=>{fingers.delete(e.pointerId);render()});
}
let spaceDown=false;
addEventListener('keydown',e=>{
  if(e.code==='Space'||e.key===' '){e.preventDefault();e.stopImmediatePropagation();if(!spaceDown&&!e.repeat){spaceDown=true;stop('空格急停',true)}return}
  if(!directions.includes(e.code)||e.metaKey||e.altKey||e.ctrlKey)return;
  e.preventDefault();if(enabled()&&!e.repeat)keys.add(e.code);
},true);
addEventListener('keyup',e=>{if(e.code==='Space'||e.key===' '){e.preventDefault();spaceDown=false}keys.delete(e.code)},true);
function leave(){spaceDown=false;if(owner||arming||holding||practice)stop('已退出控制');else clear()}
addEventListener('blur',leave);addEventListener('pagehide',leave);
document.addEventListener('visibilitychange',()=>{if(document.hidden)leave();else poll()});
document.addEventListener('contextmenu',e=>{if(e.target.closest('button'))e.preventDefault()});
function frame(now){
  const dt=Math.min(Math.max(0,now-lastFrame),55)/1000;lastFrame=now;
  if(holding){
    if(!ready())cancelHold();
    else{const v=now-holding.start;$('arm').style.setProperty('--hold',Math.min(100,v/10)+'%');if(v>=1000)arm()}
  }
  if(enabled()){
    const delta=Number(has('ArrowUp'))-Number(has('ArrowDown'));
    const rate=delta>0?(throttle>=525?65:240):(throttle>525?110:315);
    throttle=Math.max(0,Math.min(1000,throttle+dt*rate*delta));
  }
  requestAnimationFrame(frame);
}
setInterval(()=>{if(owner){if(performance.now()-ackAt>320)stop('回执超时');else pump()}},50);
setInterval(()=>{if(owner&&!throttle&&performance.now()-armedAt>30000)stop('零油门超时');if(owner&&throttle>0)armedAt=performance.now();render()},90);
setInterval(poll,140);render();poll();requestAnimationFrame(frame);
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
  cfg.jpeg_quality = 15;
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
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 0);
    s->set_hmirror(s, 0);
  }
  Serial.printf("#CAM,ok=1,psram=%d,free_psram=%u\n", psramFound() ? 1 : 0, (unsigned)ESP.getFreePsram());
  return true;
}

static esp_err_t camStreamHandler(httpd_req_t* req) {
  if(g_armed) return ESP_FAIL;
  if (!g_camOK) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera not initialized");
    return ESP_FAIL;
  }
  static const char* _CT = "multipart/x-mixed-replace;boundary=r7iframe";
  static const char* _PART = "\r\n--r7iframe\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";
  httpd_resp_set_type(req, _CT);

  char hdr[96];
  while (!g_armed) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    int hlen = snprintf(hdr, sizeof(hdr), _PART, (unsigned)fb->len);
    esp_err_t res = httpd_resp_send_chunk(req, hdr, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;
    g_camFrames++;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return ESP_OK;
}

static void startCamStreamServer() {
  if (g_camHttpd) return;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 81;
  cfg.ctrl_port = 32769;
  cfg.core_id = 0;
  cfg.task_priority = 2;
  cfg.stack_size = 4096;
  if (httpd_start(&g_camHttpd, &cfg) == ESP_OK) {
    httpd_uri_t uri = { "/stream", HTTP_GET, camStreamHandler, nullptr };
    httpd_register_uri_handler(g_camHttpd, &uri);
  }
}

static const char CAM_HTML[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>R7i FPV</title>
<style>body{margin:0;background:#111;color:#eee;font-family:system-ui;text-align:center}img{max-width:100%;max-height:78vh;background:#000;border-radius:8px;margin-top:8px}.bar{padding:8px;display:flex;gap:8px;justify-content:center;flex-wrap:wrap}button{padding:6px 12px;border-radius:6px;border:1px solid #444;background:#222;color:#eee;cursor:pointer}</style></head>
<body><div class=bar><b id=st>R7i FPV</b>
<button onclick="cfg('qvga',14)">QVGA 320x240</button>
<button onclick="cfg('cif',14)">CIF 400x296</button>
<button onclick="cfg('vga',16)">VGA 640x480</button>
<button onclick="window.open('/api/cam/jpg')">抓拍 JPG</button>
<button onclick="fetch('/api/cam/reinit').then(()=>location.reload())">重连摄像头</button></div>
<img id=v>
<script>
const host=location.hostname;document.getElementById('v').src='http://'+host+':81/stream';
function cfg(sz,q){fetch('/api/cam/config?size='+sz+'&q='+q).then(r=>r.json()).then(d=>document.getElementById('st').textContent='R7i FPV '+JSON.stringify(d));}
fetch('/api/cam/status').then(r=>r.json()).then(d=>document.getElementById('st').textContent='R7i FPV ok='+d.ok+' psram='+d.psram+(d.ok?'':' err='+d.err));
</script></body></html>)HTML";


static WebServer server(80);
static DNSServer dns;

static WiFiUDP udp;
static void sendJson(const char* s) {
  // iOS Safari 对 GET 缓存很激进，API 一律 no-store
  server.sendHeader("Cache-Control", "no-store");

  server.send(200, "application/json; charset=utf-8", s);
}

// 状态 / 参数的 JSON 由 HTTP 与串口共用，保证"本地页和手机页看到的是同一份数据"
static bool canArm(String& why);
static void buildStateJson(char* j, size_t n) {
  String reason;
  if (!g_armed) canArm(reason);
  snprintf(j, n,
           "{\"vb\":%lu,\"arm\":%d,\"mode\":%d,\"thr\":%d,\"sp\":%d,"
           "\"d\":[%d,%d,%d,%d],"
           "\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.0f,"
           "\"gr\":%.1f,\"gp\":%.1f,\"gy\":%.1f,"
           "\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,"
           "\"hz\":%lu,\"dt\":%.1f,\"f\":%lu,\"imu\":%d,"
           "\"rpm\":[%lu,%lu,%lu,%lu],\"tlm\":[%lu,%lu,%lu,%lu],\"still\":%d,\"block\":\"%s\","
           "\"guard\":6,\"boot\":%lu,\"tick\":%lu,\"challenge\":%lu,\"ack\":%lu,\"yp\":%.2f,\"sat\":%d,"
           "\"tof\":%d,\"rs\":%u,\"rn\":%lu,\"fx\":%d,\"fy\":%d,\"fn\":%lu,\"fq\":%u,"
           "\"bb\":%lu,\"frames\":%d,\"why\":%lu,\"drops\":%lu,\"zeroAt\":%lu,"
           "\"cal\":%d,\"tries\":%lu,\"maxUs\":%lu,\"late\":%lu,\"pg\":%d,\"present\":%d,\"quiet\":%d,\"waking\":%d}",
           (unsigned long)vbatMv, g_armed ? 1 : 0, (int)g_mode, (int)g_thr, (int)g_spin,
           (int)g_out[0], (int)g_out[1], (int)g_out[2], (int)g_out[3],
           (double)g_roll, (double)g_pitch, (double)g_yaw,
           (double)g_gr, (double)g_gp, (double)g_gy,
           (double)g_ax, (double)g_ay, (double)g_az,
           (unsigned long)g_loopHz, g_loopHz ? (1000.0 / (double)g_loopHz) : 0.0,
           (unsigned long)g_fault, imuOK ? 1 : 0,
           (unsigned long)g_rpm[0], (unsigned long)g_rpm[1], (unsigned long)g_rpm[2], (unsigned long)g_rpm[3],
           (unsigned long)g_tlmOk[0], (unsigned long)g_tlmOk[1], (unsigned long)g_tlmOk[2], (unsigned long)g_tlmOk[3], gyroReady(millis())?1:0, reason.c_str(),
           (unsigned long)bootId,(unsigned long)millis(),(unsigned long)armChallenge,(unsigned long)lastSeq,(double)P.yp,mixLimited?1:0,
           rangeValue(millis()),tofStatus,(unsigned long)tofSeq,flowX,flowY,(unsigned long)flowSeq,flowQuality,
           (unsigned long)bbSeq,(int)bbCount,(unsigned long)bbReason,(unsigned long)i2cFail,(unsigned long)g_zeroMs,
           calibrating?1:0,(unsigned long)calTries,(unsigned long)maxPeriod,(unsigned long)longPeriods,
           digitalRead(PIN_PGOOD),imuPresent?1:0,escQuiet?1:0,escWaking?1:0);
}

static void buildParamsJson(char* j, size_t n) {
  snprintf(j, n,
           "{\"angP\":%.2f,\"rp\":%.2f,\"ri\":%.3f,\"rd\":%.2f,"
           "\"pp\":%.2f,\"pi\":%.3f,\"pd\":%.2f,\"yp\":%.2f,"
           "\"idle\":%d,\"mthr\":%d,\"mang\":%.0f,\"trMax\":%.0f,"
           "\"trimR\":%.2f,\"trimP\":%.2f,"
           "\"sgR\":%d,\"sgP\":%d,\"sgY\":%d,\"rot\":%.1f}",
           (double)P.angP,
           (double)P.rp, (double)P.ri, (double)P.rd,
           (double)P.pp, (double)P.pi, (double)P.pd,
           (double)P.yp, P.idle, P.mthr, (double)P.mang, (double)P.trMax,
           (double)P.trimR, (double)P.trimP,
           P.sgR, P.sgP, P.sgY, (double)g_rot);
}

static void handleState() {
  char j[1024];
  buildStateJson(j, sizeof(j));
  sendJson(j);
}

static void handleParams() {
  char j[512];
  buildParamsJson(j, sizeof(j));
  sendJson(j);
}

// 解锁条件（对应成熟飞控的 arm check）
static void handleBB() {

  server.sendHeader("Cache-Control", "no-store");
  if (!bbFrozen || g_armed) { server.send(409, "text/plain", "recording"); return; }
  char head[512];
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  const Params& cfg = bbParams;
  snprintf(head, sizeof(head), "# seq=%lu reason=%lu frozen=%d n=%d angP=%.2f rp=%.2f ri=%.3f rd=%.3f iThr=%d yp=%.2f sgY=%d probeD=%.1f pp=%.3f pi=%.3f pd=%.4f yi=%.3f angI=%.3f mthr=%d idle=%d atArm=1\n",
           (unsigned long)bbSeq, (unsigned long)bbReason, bbFrozen ? 1 : 0, bbCount, cfg.angP, cfg.rp, cfg.ri, cfg.rd, bbIThr, cfg.yp, cfg.sgY, 0.0, cfg.pp, cfg.pi, cfg.pd, bbYi, bbAngI, cfg.mthr, cfg.idle);
  server.send(200, "text/plain", head);
  server.sendContent("ms,thr,roll,pitch,gr,gp,gy,spR,spP,oR,oP,o1,o2,o3,o4,itR,itP,stR,stP,oY,az,yaw,spY,itY,vb,cmd,age,seq,rpm1,rpm2,rpm3,rpm4,rangeMm,rangeSeq,dx,dy,flowSeq,dtUs,flags\n");
  if (!bb) return;
  String chunk;
  const int n = bbCount, start = (bbHead - n + BBN) % BBN;
  for (int i = 0; i < n; i++) {
    const BBRec& r = bb[(start + i) % BBN];
    char l[384];
    snprintf(l, sizeof(l), "%lu,%d,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%d,%.3f,%.1f,%.1f,%.1f,%u,%u,%u,%u,%u,%u,%u,%u,%d,%u,%d,%d,%u,%u,%u\n",
             (unsigned long)r.ms, r.thr, r.roll / 10.0, r.pitch / 10.0, r.gr / 10.0, r.gp / 10.0, r.gy / 10.0,
             r.spR, r.spP, r.oR, r.oP, r.o1, r.o2, r.o3, r.o4, r.itR, r.itP, r.stR / 100.0, r.stP / 100.0,
             r.oY, r.az / 1000.0, r.yaw / 10.0, r.spY / 10.0, r.itY/10.0, r.vb,r.cmd,r.age,r.seq,
             r.rpm[0],r.rpm[1],r.rpm[2],r.rpm[3],r.rangeMm,r.rangeSeq,r.dx,r.dy,r.flowSeq,r.dtUs,r.flags);
    chunk += l;
    if (chunk.length() > 1800) { server.sendContent(chunk); chunk = ""; }
  }
  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");
}

static bool canArm(String& why) {
  if (sizeof(PILOT_KEY)!=33 || sizeof(AP_KEY)<9) { why="监看固件，没有操控密钥"; return false; }
  if (escQuiet) { why="电调静默待机"; return false; }
  if (escWaking) { why="等待四路零转速回传"; return false; }
  if (!chimeDone || otaOpen || stopPending || millis()<3500) { why="等待启动完成"; return false; }
  if (!imuPresent) { why="IMU 初始化失败"; return false; }
  if (calibrating || zeroReq) { why="正在采集陀螺零偏"; return false; }
  if (!imuOK) { why="请放稳，等待自动校准"; return false; }
  if (!bb) { why="黑匣子分配失败"; return false; }
  if (g_loopHz < 450 || g_loopHz>550) { why="等待控制频率稳定"; return false; }
  if (!attSeeded || !isfinite(g_roll) || !isfinite(g_pitch) ||
      !(g_az>0.90f && g_az<1.10f) || fabsf(g_roll)>6 || fabsf(g_pitch)>6) {
    why="请水平放置，倾角需在 6° 内"; return false;
  }
  if (P.sgR!=1 || P.sgP!=-1 || P.sgY!=-1 || g_rot!=90 ||
      P.idle!=0 || P.mthr<650 || P.mthr>900 ||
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
  if (now-batteryAt>500 || vbatMv<3650 || vbatMv>4400) { why="请确认电池电压，静置需至少 3.65 V"; return false; }
  for (int i=0;i<4;i++) if (!lastEscAt[i] || (int32_t)(now-lastEscAt[i])>250) { why="电调转速回传中断"; return false; }
  if (g_armed) { why="已解锁"; return false; }
  if (!accCal) { why="加速度计校准不匹配"; return false; }
  if (dirPending>=0) { why="电调临时方向待确认"; return false; }
  if (!(P.yp > 0.001f)) { why = "偏航环未启用"; return false; }
  if (g_dshotHold || g_mode != M_IDLE) { why = "请先退出测试"; return false; }
  for (int i=0;i<4;i++) if (g_jogPm[i] || g_out[i] || g_rpm[i]) { why="请先停转"; return false; }
  if (!imuOK) { why = "IMU 未就绪"; return false; }
  if (digitalRead(PIN_PGOOD)) { why = "座子/USB 有电，禁止解锁"; return false; }
  if (g_mode == M_SPIN) { why = "起转测试中"; return false; }
  if (g_thr > 0) { why = "油门不在 0"; return false; }
  if (!gyroReady(millis())) { why="请静置一秒，若仍异常请校准陀螺仪"; return false; }
  return true;
}

static bool paired() {
  return sizeof(PILOT_KEY)==33 && server.header("X-Pilot")==PILOT_KEY;
}
static bool stoppedForUpgrade() {
  if(g_armed || g_mode!=M_IDLE || g_thr || g_spin || g_dshotHold || !chimeDone || stopPending) return false;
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
  if(escWaking && now-wakeStart>=1800 && freshStoppedEsc(now)) escWaking=false;
  if(!stoppedForUpgrade() || lease || otaOpen) {idleStart=0;return;}
  if(!idleStart) idleStart=now;
  if(now-idleStart>=45000 && freshStoppedEsc(now)) sleepEsc();
}
static void handleQuiet(){
  if(!paired() || otaOpen || calibrating || zeroReq || !freshStoppedEsc(millis())) {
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
  if(server.arg("on")=="0"){stopPending=true;sendJson("{\"ok\":1}");return;}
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
  g_thr=0; g_stkRoll=0; g_stkPitch=0; g_stkYaw=0;
  g_fault=0; armRamp=0; slewThr=0;
  angleItR=angleItP=0; tiltMs=yawMs=0; mixLimited=false;
  pidR.reset(g_gr); pidP.reset(g_gp); pidY.reset(g_gy);
  bbStart();
  g_lastStick=millis(); g_armMs=g_lastStick;
  lastSeq=0; lease=nextLease;
  if(stopPending || !imuOK || calibrating) {lease=0;stopPending=true;sendJson("{\"ok\":0}");return;}
  g_mode=M_FLY; g_armed=true;
  char j[96];
  snprintf(j,sizeof(j),"{\"ok\":1,\"lease\":%lu,\"tick\":%lu}",(unsigned long)nextLease,(unsigned long)millis());
  sendJson(j);
}
static bool applyStick(uint32_t id,uint32_t seq,uint32_t tick,uint32_t t,float r,float p,float y) {
  const uint32_t now=millis();
  if(!id || id!=lease || !seq || seq!=lastSeq+1 || now-tick>350 || t>1000 ||
     !(fabsf(r)<=1 && fabsf(p)<=1 && fabsf(y)<=1) ||
     !g_armed || stopPending || g_mode!=M_FLY || now-g_lastStick>500 ||
     (!lastSeq && (t || r || p || y))) return false;
  g_stkRoll=r; g_stkPitch=p; g_stkYaw=y; g_thr=t;
  g_lastStick=now; lastSeq=seq;
  if(!g_armed || lease!=id) { g_thr=0;return false; }
  return true;
}
// Only the UDP task writes stick input. The HTTP adapter is used by the offline harness.
#ifdef R7I_TEST_HTTP
static void handleStick() {
  uint32_t id=0,seq=0,t=0,tick=0;
  float r=0,p=0,y=0;
  if(!paired() || server.method()!=HTTP_POST ||
     !parseUint(server.arg("lease"),id) || !parseUint(server.arg("seq"),seq) ||
     !parseUint(server.arg("tick"),tick) || !parseUint(server.arg("thr"),t) ||
     !parseDecimal(server.arg("r"),-1,1,r) || !parseDecimal(server.arg("p"),-1,1,p) ||
     !parseDecimal(server.arg("y"),-1,1,y) || !applyStick(id,seq,tick,t,r,p,y)) {
    sendJson("{\"ok\":0}");return;
  }
  handleState();
}
#endif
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
#ifndef R7I_TEST_HTTP
static void udpTask(void*) {
  uint8_t buf[sizeof(PilotPacket)+1];
  char reply[1028];
  for (;;) {
    const int n=udp.parsePacket();
    if(n>0) {
      const int got=udp.read(buf,sizeof(buf));
      while(udp.available()) udp.read();
      if(n==1 && got==1 && buf[0]=='X') stopPending=true;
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

static void handleStop(){
  stopPending=true;
  sendJson("{\"ok\":1,\"pending\":1}");
}
static void handleZero(){
  if(!paired() || !stoppedForUpgrade() || !imuPresent || calibrating || zeroReq) {
    server.send(409,"text/plain","busy");return;
  }
  zeroReq=true;
  sendJson("{\"ok\":1}");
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
  if(!strcmp(s,"X") || !strcmp(s,"A,0")) { stopPending=true; return; }
  if(!strcmp(s,"V")) sendVer();
  else Serial.println("#ERR,FLIGHT_PROFILE");
}

void setup() {
  boardInit();
  bb = (BBRec*)ps_malloc(sizeof(BBRec) * BBN);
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
  camInit();
  initMeasurements();

  pinMode(PIN_PGOOD, INPUT);
  pinMode(PIN_VBAT, INPUT);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  paramsLoad();
  bootId=esp_random()|1u; armChallenge=esp_random()|1u;
  uint8_t calMac[6]={};
  const uint8_t expectedMac[]={0x10,0xbd,0xa3,0x10,0x69,0x88};
  accCal=esp_efuse_mac_get_default(calMac)==ESP_OK && memcmp(calMac,expectedMac,6)==0;
  // Only migrate the known legacy profile on the measured board, keep NVS intact.
  if (accCal && P.yp==0 && P.sgR==1 && P.sgP==-1 && P.sgY==-1 &&
      g_rot==90 && P.rp==0.5f && P.pp==0.5f && P.mthr==900 && P.idle==0)
    P.yp=0.80f;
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
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  IPAddress ip(192, 168, 4, 1), gw(192, 168, 4, 1), mask(255, 255, 255, 0);
  WiFi.softAPConfig(ip, gw, mask);
  WiFi.softAP(AP_SSID, sizeof(AP_KEY)>8 ? AP_KEY : nullptr, AP_CH, 0, 2);
  delay(150);
  dns.setErrorReplyCode(DNSReplyCode::NoError);
  dns.start(53, "*", WiFi.softAPIP());

  server.on("/", []() { server.sendHeader("Cache-Control","no-store"); server.send_P(200, "text/html; charset=utf-8", PAGE_HTML); });
  // favicon 不许落进 302，否则浏览器每次都拉一遍整页
  server.on("/favicon.ico", []() { server.send(204, "text/plain", ""); });
  server.on("/api/state", handleState);
  server.on("/api/bb", HTTP_GET, handleBB);
  server.on("/api/params", HTTP_GET, handleParams);
  server.on("/api/arm", HTTP_POST, handleArm);
  server.on("/api/probe", HTTP_POST, handleProbe);
  server.on("/api/stop", handleStop);
  server.on("/api/zero", HTTP_POST, handleZero);
  server.on("/api/wake", HTTP_POST, handleWake);
  server.on("/api/quiet", HTTP_POST, handleQuiet);
  server.on("/update", handleOtaPage);
  server.on("/api/update", HTTP_POST, handleOtaDone, handleOtaUpload);
  server.onNotFound(handleNotFound);
  server.on("/cam", []() { server.send_P(200, "text/html; charset=utf-8", CAM_HTML); });
  server.on("/api/cam/status", []() {
  
    char buf[160];
    snprintf(buf, sizeof(buf), "{\"ok\":%d,\"err\":\"0x%x\",\"psram\":%d,\"frames\":%u}",
             g_camOK ? 1 : 0, (unsigned)g_camErr, psramFound() ? 1 : 0, (unsigned)g_camFrames);
    server.send(200, "application/json", buf);
  });
  server.on("/api/cam/jpg", []() {
    if(g_armed){server.send(409,"text/plain","busy");return;}
  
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
  static const char* headers[]={"X-Pilot"};
  server.collectHeaders(headers,1);
  server.begin();
  startCamStreamServer();
  chimeDone=true; // No DShot chime commands from the flight image.
  udp.begin(4210);
  xTaskCreatePinnedToCore(udpTask, "udp", 8192, nullptr, 3, nullptr, 0);

  // ---- 控制任务 ----
  g_lastStick = millis();
  xTaskCreatePinnedToCore(ctrlTask, "ctrl", 4096, nullptr, 5, nullptr, 1);

  Serial.println();
  Serial.println("#BOOT,R7i," FW_VER ",AP_MODE,X4,PID");
  sendVer();
  if (!imuOK) Serial.println("#ERR,IMU_INIT");
}

// ---------------------------------------------------------------- loop
void loop() {
  dns.processNextRequest();
  server.handleClient();
  pollEscIdle();
  pollMeasurements();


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
    static uint32_t acc = 0; static int n = 0;
    acc += analogReadMilliVolts(PIN_VBAT);
    if (++n >= 5) { vbatMv = (uint32_t)(acc / 5.0f * VBAT_DIV); batteryAt=millis(); acc = 0; n = 0; }

    if (Serial.availableForWrite() > 160) Serial.printf("D,%lu,%lu,%d,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%lu\n",
                  (unsigned long)now, (unsigned long)vbatMv, digitalRead(PIN_PGOOD),
                  (double)g_ax, (double)g_ay, (double)g_az,
                  (double)g_gr, (double)g_gp, (double)g_gy,
                  (int)g_out[0], (int)g_out[1], (int)g_out[2], (int)g_out[3],
                  g_armed ? 1 : 0, (unsigned long)g_fault);
  }

  digitalWrite(PIN_LED, g_armed ? HIGH : ((now / 500) & 1));
  // 状态快照（200 ms）：本地 Web Serial 页靠这个刷界面，内容与 /api/state 完全一致
  static uint32_t lastS = 0;
  if (now - lastS >= 200) {
    lastS = now;
    char js[1024];
    buildStateJson(js, sizeof(js));
    if (Serial.availableForWrite() > 600) Serial.printf("#S,%s\n", js);
  }
  delay(1);
}
