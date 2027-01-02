#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_sleep.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_camera.h"

#include "r7i_pins.h"
#include "dshot_rmt.h"
#include "mounted_frame.h"
#include "mavlink_qgc.h"
#include "sensors_hw.h"
#include "tiny_jepa_s3.h"
#include "onboard_map.h"
#include "flight_guard.h"
#include "flight_log.h"
#include "esp_random.h"
#include "esp_heap_caps.h"
#include "esp_task_wdt.h"

static DShotRmt4 g_dshot;
static R7iMountedController g_ekf;
static MavlinkQgcUdp g_mav;
static SensorsHw g_hw;
// 路线 B：机载 ESP32-S3 INT8 TinyJEPA v5 + 48x48 A* 2D 建图与无碰撞安全返航
// #088 使用 portMUX 自旋锁快照在 Core 0 与 Core 1 之间无撕裂共享 AI 状态
struct AiSnap {
  float jL = 1.0f, jC = 1.0f, jR = 1.0f, jColl = 0.0f;
  float tgtX = 0.0f, tgtY = 0.0f, rthDistM = 0.0f;
  uint8_t mapMode = 0;
  uint8_t mapCovPct = 0;
  uint16_t mapObsCnt = 0;
  uint32_t autoStartMs = 0;
};
static portMUX_TYPE mutexAi = portMUX_INITIALIZER_UNLOCKED;
static AiSnap g_ai;
static OnboardMapPlanner g_map;
static float g_autoPx = 0.0f, g_autoPy = 0.0f, g_autoVx = 0.0f, g_autoVy = 0.0f, g_autoYaw = 0.0f, g_autoBias = 1.0f;
static bool g_autoAvoidLatch = false;
static float g_stuckRefX = 0.0f, g_stuckRefY = 0.0f;
static uint32_t g_stuckMs = 0;
static volatile bool g_otaConfirmed = false;
static bool otaConfirming = false;
// #090 在线热调参数（持久化到 NVS）+ #073 ADC 分压校准 + #093 可选轻量 API 鉴权 Token
static volatile float g_paramAvoidM = 0.25f;
static volatile float g_paramCruiseSpd = 0.32f;
static volatile float g_vbatScale = 1.0f;
static char g_apiToken[36] = "";
// #059 降落后 Core 0 异步写入 NVS 悬停油门基准
static volatile bool g_needSaveHover = false;
static volatile float g_saveHoverThr = 580.0f;
// #070 过温保护 + #082 RSSI 自适应图传质量
static volatile bool g_thermalThrottle = false;
static volatile int g_lastStaRssi = 0;

// Single writer: core 1 owns the estimator; core 0 exchanges bounded snapshots.
static portMUX_TYPE mutexFlight = portMUX_INITIALIZER_UNLOCKED;
struct Lock {
  Lock() { portENTER_CRITICAL(&mutexFlight); }
  ~Lock() { portEXIT_CRITICAL(&mutexFlight); }
};
static flight::Guard control;
static volatile bool driveReady = false;
struct Sensors {
  uint32_t flowSeq = 0, tofSeq = 0, flowUs = 0, tofUs = 0, batUs = 0;
  uint32_t baroUs = 0;
  int16_t dx = 0, dy = 0;
  uint8_t fq = 0, status = 255;
  uint32_t tofEvents = 0, tofDup = 0, tofErr = 0;
  int tofCounter = -1, rawMm = 0, tofPin = 255;
  float z = 0, battery = 0, baro_alt_m = 0;
};
struct Snapshot {
  CfState s;
  Sensors raw;
  uint32_t ms = 0, imuUs = 0;
  float eff = 0, trust = 0, ref = 0, terrain = 0;
  int yawIn = 0, yawRate = 0;
  float bodyRollSp = 0, bodyPitchSp = 0;
  uint32_t imuReadUs = 0, controllerUs = 0, outputUs = 0;
  uint32_t mixUs = 0, dshotUs = 0, imuSkip = 0, imuTimeout = 0, imuErr = 0;
  uint32_t overCtrl = 0, overLoop = 0;
  int m[4] = {};
};
static Sensors incoming;
static Snapshot published;
static Snapshot snapshot() {
  Lock l;
  return published;
}
static bool armed() {
  Lock l;
  return control.armed;
}
static void stopFlight(uint32_t seq = 0) {
  Lock l;
  control.stop(seq);
}

static flight::Health IRAM_ATTR health(const Snapshot& t, uint32_t us) {
  auto age = [us](uint32_t stamp) -> uint32_t {
    if (!stamp) return 999999u;
    int32_t d = (int32_t)(us - stamp);
    return d < 0 && d > -20000 ? 0 : (us - stamp) / 1000;
  };
  return {age(t.imuUs),
          age(t.raw.tofUs),
          age(t.raw.flowUs),
          t.s.roll,
          t.s.pitch,
          t.s.pz,
          age(t.raw.batUs) < 400 ? t.raw.battery : 0.0f,
          driveReady};
}
static volatile uint32_t g_dtMaxUs = 0;
static volatile uint32_t g_dtMinUs = 999999;
static volatile uint32_t g_execUs = 0;
static volatile uint32_t g_execMaxUs = 0;
static volatile uint32_t g_lateCnt = 0;
static volatile uint32_t g_imuCnt = 0, g_flowCnt = 0, g_tofCnt = 0, g_mavCnt = 0;
static volatile float g_imuHz = 0, g_flowHz = 0, g_tofHz = 0, g_mavHz = 0;
static volatile uint8_t g_visMode = 0;  // 0 手飞，3 外部坐标，4 轨迹，5 机载探索
static volatile int8_t g_txPwrQ = 56;   // quarter-dBm (56=14.0dBm empirical sweet spot)
static volatile bool g_chargeMode = false;
static volatile bool g_vinPlugged = false;
static volatile bool g_chargeManual = false;
static volatile float g_baroTempC = 0.0f;
static volatile float g_imuTempC = 0.0f;

static void setChargeMode(bool on) {
  if (on && armed()) return;
  if (g_chargeMode == on) return;
  g_chargeMode = on;
  if (on) {
    // #069 充电低功耗：Wi-Fi 发射功率降至 8 dBm (32*0.25) 显著降温省电
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    if (esp_wifi_set_max_tx_power(32) == ESP_OK) g_txPwrQ = 32;
  } else {
    esp_wifi_set_ps(WIFI_PS_NONE);
    if (esp_wifi_set_max_tx_power(56) == ESP_OK) g_txPwrQ = 56;  // 恢复 14 dBm 全速飞行
  }
}
static volatile uint8_t g_apCh = 6;
static volatile int g_chBestScore = 0;
static char g_staIp[20] = "";
static esp_netif_t* g_staNetif = nullptr;
static int g_udpVidSock = -1;
static struct sockaddr_in g_udpVidPeer = {};
static volatile int64_t g_udpVidUntilUs = 0;
static volatile uint16_t g_udpFrameId = 0;

// #094 PSRAM 扩容黑匣子：15000 帧 @ 50Hz = 300 秒（5 分钟）完整探索飞行记录（约 1.5 MB / 8 MB PSRAM）
static constexpr int BB_CAP = 15000;
static BbSample* g_bb = nullptr;
static int g_bbHead = 0, g_bbCount = 0;
static uint32_t tailUntil = 0;
static bool bbOpen = false;
static BbCamera latestCamera{};

// 单生产者、单消费者。Core 1 只排入内存，Core 0 在传感器轮询时落盘到 PSRAM。
// 队首直到写完才释放，读黑匣子时还要检查队列已经完全排空。
static constexpr unsigned BB_QUEUE = 12;
static BbSample bbPending[BB_QUEUE];
static unsigned bbRead = 0, bbWrite = 0, bbDropped = 0;
static void drainBlackbox() {
  for (unsigned n = 0; n < BB_QUEUE; ++n) {
    unsigned read;
    int idx;
    BbSample row;
    {
      Lock l;
      if (bbRead == bbWrite || bbOpen) return;
      read = bbRead;
      row = bbPending[read % BB_QUEUE];
      idx = g_bbHead;
    }
    g_bb[idx] = row;
    {
      Lock l;
      if (bbRead != read) continue;  // 写入期间换了飞行会话
      ++bbRead;
      g_bbHead = (idx + 1) % BB_CAP;
      if (g_bbCount < BB_CAP) ++g_bbCount;
    }
  }
}

static TaskHandle_t g_ctrlTaskHandle = nullptr;
static TaskHandle_t g_visTaskHandle = nullptr;
static volatile uint32_t g_drdyIrqCnt = 0;

// Hardware GPIO46 (QMI8658A INT2 DRDY) ISR registered DIRECTLY on Core 1!
static void IRAM_ATTR on_imu_drdy_isr(void* arg) {
  g_drdyIrqCnt = g_drdyIrqCnt + 1u;
  BaseType_t hp = pdFALSE;
  vTaskNotifyGiveFromISR(g_ctrlTaskHandle, &hp);
  if (hp) portYIELD_FROM_ISR();
}

// Core 1 (APP_CPU): Hardware-DRDY Synchronized Flight Control Loop
static void IRAM_ATTR __attribute__((optimize("O2"))) ctrl_task(void* arg) {
  g_ctrlTaskHandle = xTaskGetCurrentTaskHandle();
  // Init IMU on Core 1 so I2C1 + GPIO46 DRDY ISR both live on Core 1 (ZERO Core 0 contention!)
  driveReady = g_dshot.init();  // RMT 完成中断与飞控同核，避开 Core 0 图传任务
  g_hw.initImuOnly();

  gpio_config_t icfg = {};
  icfg.pin_bit_mask = (1ULL << r7i::PIN_IMU_INT);
  icfg.mode = GPIO_MODE_INPUT;
  icfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
  icfg.intr_type = GPIO_INTR_POSEDGE;
  gpio_config(&icfg);
  gpio_install_isr_service(0);
  gpio_isr_handler_add((gpio_num_t)r7i::PIN_IMU_INT, on_imu_drdy_isr, nullptr);

  int64_t last_us = esp_timer_get_time();
  uint32_t loop_cnt = 0, activeSeq = 0, nextRecord = 0, liftStart = 0;
  uint32_t recordStart = 0, lastCamera = 0;
  bool wasArmed = false;
  uint8_t previousMode = 0;
  uint8_t crashSpikeCnt = 0;
  flight::LiftWatch lift;
  float rates[3] = {}, accel[3] = {};
  Snapshot t;
  uint32_t lastSampleUs = 0;
  uint32_t lastBat = 0, lastFlow = 0, lastTof = 0, lastBaro = 0, lastGoodFlow = 0;

  while (true) {
    const uint32_t edges = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(4));
    if (!edges) ++t.imuTimeout;
    if (edges > 1) t.imuSkip += edges - 1;
    int64_t t0_us = esp_timer_get_time();
    uint32_t dt_us = (uint32_t)(t0_us - last_us);
    last_us = t0_us;
    float dt_s = (float)dt_us * 1e-6f;
    if (dt_s < 0.0005f) dt_s = 0.0005f;
    if (dt_s > 0.0030f) dt_s = 0.0030f;

    float a_g[3] = {}, g[3] = {};
    const bool readTemp = (loop_cnt % 1000u) == 0;
    const bool validImu = g_hw.readImu(a_g, g, readTemp);
    int64_t t1_us = esp_timer_get_time();
    uint32_t now_ms = (uint32_t)(t1_us / 1000), us = (uint32_t)t1_us;
    t.ms = now_ms;
    // Check both the latest complete read and the preceding acquisition gap.
    const bool stalled = t.imuUs && us - t.imuUs > 15000;
    if (validImu && (a_g[0] != 0 || a_g[1] != 0 || a_g[2] != 0)) {
      g_imuCnt = g_imuCnt + 1;
      const uint32_t interval = lastSampleUs ? (uint32_t)t0_us - lastSampleUs : dt_us;
      lastSampleUs = (uint32_t)t0_us;
      g_ekf.sampleInterval(interval);
      memcpy(rates, g, sizeof(rates));
      memcpy(accel, a_g, sizeof(accel));
      t.imuUs = us;
      g_ekf.predictImu(a_g[0], a_g[1], a_g[2], g[0], g[1], g[2], dt_s);
      if (readTemp) {
        g_imuTempC = g_hw.imu_temp_c;
        g_ekf.updateImuTemp(g_hw.imu_temp_c);
      }
    } else {
      g_ekf.sampleInterval(0);  // 读失败不对旧角速度求导，也不刷新 IMU 健康时间戳
    }
    t.imuErr = __atomic_load_n(&g_hw.imu_errors, __ATOMIC_RELAXED);
    uint8_t visMode;
    {
      Lock l;
      // A zero return can occur on the pad. In flight do not turn a string
      // of zero returns into fake fresh ground frames and a climb command.
      const auto oldStamp = t.raw.tofUs, oldSeq = t.raw.tofSeq;
      const float oldRange = t.raw.z;
      t.raw = incoming;
      if (!lift.acceptRange(t.raw.z)) {
        t.raw.tofUs = oldStamp;
        t.raw.tofSeq = oldSeq;
        t.raw.z = oldRange;
      }
    }
    const auto& f = t.raw;
    // 同一快照先更新独立气压锚点，再处理测距；无新气压时间戳就走纯惯导与测距。
    if (f.baroUs && f.baroUs != lastBaro) {
      g_ekf.updateBaro(f.baro_alt_m, lastBaro ? (f.baroUs - lastBaro) * 1e-6f : .0625f);
      lastBaro = f.baroUs;
    }
    if (f.tofUs != lastTof) {
      float interval = lastTof ? (f.tofUs - lastTof) * 1e-6f : 0.02f;
      g_ekf.updateTof(f.z, interval);
      lastTof = f.tofUs;
      if (liftStart) lift.observe(f.tofUs, f.z, g_ekf.s.pz);
    }
    if (f.flowUs != lastFlow) {
      float interval = lastFlow ? (f.flowUs - lastFlow) * 1e-6f : 0.01f;
      g_ekf.observePmw(f.dx, f.dy, interval, rates[0], rates[1], f.fq);
      if (f.fq > 0) lastGoodFlow = now_ms;
      lastFlow = f.flowUs;
    }
    if (f.batUs != lastBat) {
      g_ekf.voltageFeedforward(0, f.battery, lastBat ? (f.batUs - lastBat) * 1e-6f : .1f);
      lastBat = f.batUs;
    }
    // Do not rotate and publish the full state twice per sample.
    t.s.roll = -g_ekf.s.pitch;
    t.s.pitch = -g_ekf.s.roll;
    t.s.pz = g_ekf.s.pz;
    auto h = health(t, us);
    if (h.tofAge > 180) g_ekf.invalidateTof();
    flight::Guard c;
    {
      Lock l;
      if (stalled && control.armed) control.stop(0, flight::IMU);
      // #091 空中角速度尖峰 (> 12 rad/s 连续 2 帧) 撞桨毫秒级断桨保护，防电调过流烧管
      if (control.armed && lift.lifted && (fabsf(rates[0]) > 12.0f || fabsf(rates[1]) > 12.0f)) {
        if (++crashSpikeCnt >= 2) control.stop(0, flight::TILT);
      } else {
        crashSpikeCnt = 0;
      }
      // #049 路线 B 纯机载自主探索断链容错
      visMode = g_visMode;
      control.check(now_ms, h, visMode == 5);
      if (control.armed && control.cmd.mode == 1 && lift.lifted && control.seq == activeSeq &&
          now_ms - lastGoodFlow > 1000) {
        control.cmd.mode = 2;
        control.cmd.roll = control.cmd.pitch = control.cmd.yaw = 0;
        control.fault = flight::FLOW;
      }
      if (control.armed && control.seq == activeSeq && control.cmd.mode == 1 && liftStart && !lift.lifted &&
          now_ms - liftStart > 3000) {
        // A slow lift can already be clear of the floor despite filter lag.
        // Stop increasing thrust. Let measured descent or bounded rundown finish.
        control.cmd.mode = 2;
        control.cmd.roll = control.cmd.pitch = control.cmd.yaw = 0;
        control.fault = flight::RANGE;
      }
      c = control;
    }
    auto cmd = c.cmd;
    // Smoothly neutralize late direction packets before the link watchdog.
    float authority = CfEkfController::clampf((300.0f - (int32_t)(now_ms - c.last)) / 180.0f, 0, 1);
    cmd.pitch = (int)(cmd.pitch * authority);
    cmd.roll = (int)(cmd.roll * authority);
    cmd.yaw = (int)(cmd.yaw * authority);
    bool newSession = c.armed && (!wasArmed || c.seq != activeSeq);
    if (!c.armed && wasArmed) {
      // #059 降落稳定后异步保存学习到的悬停油门基准到 NVS（由 Core 0 写闪存）
      if (lift.lifted && g_ekf.hover_thr_est_ >= 240.0f && g_ekf.hover_thr_est_ <= 680.0f) {
        g_ekf.saved_hover_thr_ = 0.7f * g_ekf.saved_hover_thr_ + 0.3f * g_ekf.hover_thr_est_;
        g_saveHoverThr = g_ekf.saved_hover_thr_;
        g_needSaveHover = true;
      }
    }
    if (newSession || (!c.armed && wasArmed)) {
      g_ekf.resetFlight();
      liftStart = 0;
      lift = flight::LiftWatch{};
      activeSeq = c.seq;
      previousMode = 0;
      lastGoodFlow = now_ms;
      crashSpikeCnt = 0;
    }
    if (newSession) {
      Lock l;
      g_bbCount = g_bbHead = 0;
      bbRead = bbWrite;
      bbDropped = 0;
      t.overLoop = t.overCtrl = t.imuSkip = t.imuTimeout = 0;
      nextRecord = recordStart = now_ms;
      lastCamera = 0;
    }
    int motors[4] = {};
    bool done = false;
    t.mixUs = 0;
    if (c.armed && (cmd.mode || cmd.thrust || g_ekf.land_active_)) {
      if (cmd.mode == 1 && !liftStart) liftStart = now_ms;
      const bool posMode = (visMode == 3 && cmd.mode == 1);
      const bool autoJepa = (visMode == 5 && cmd.mode == 1);
      const int trajMode = (visMode == 4 && cmd.mode == 1) ? 1 : 0;
      const uint8_t navMode = cmd.mode == 1 ? visMode : 0;
      const bool changed = previousMode != navMode;
      if (changed) g_ekf.changeReference(posMode || autoJepa || trajMode);
      previousMode = navMode;
      // m=3 沿用路线 A 的绝对坐标，roll 是前向、pitch 是右向，原生轴顺序为右、前。
      float spPx = posMode ? (cmd.pitch * 0.005f) : 0.0f;
      float spPy = posMode ? (cmd.roll * 0.005f) : 0.0f;
      float ffVx = 0.0f, ffVy = 0.0f, ffAx = 0.0f, ffAy = 0.0f;
      float yawInCmd = cmd.yaw * 0.001f;
      if (autoJepa) {
        // V6.2-pro：电影级滑轨自主探索（速度+加速度双前馈 + 施密特迟滞 + 柔和偏航 + 死角脱困）
        AiSnap ai;
        portENTER_CRITICAL(&mutexAi);
        ai = g_ai;
        portEXIT_CRITICAL(&mutexAi);
        const auto bs = g_ekf.bodyState();
        if (changed || bs.pz < 0.25f) {
          g_autoPx = bs.px; g_autoPy = bs.py; g_autoVx = g_autoVy = g_autoYaw = 0.0f;
          g_autoAvoidLatch = false;
          g_stuckRefX = bs.px; g_stuckRefY = bs.py; g_stuckMs = now_ms;
        } else {
          const float jl = ai.jL, jc = ai.jC, jr = ai.jR;
          const int32_t run_ms = (int32_t)(now_ms - ai.autoStartMs);
          float vxt = 0.0f, vyt = 0.0f, yr_t = 0.0f;
          if (run_ms >= 0 && run_ms < 2800) {
            yr_t = (run_ms < 1400) ? 0.40f : -0.40f;
            g_stuckRefX = bs.px; g_stuckRefY = bs.py; g_stuckMs = now_ms;
          } else {
            const float avoid_m = g_paramAvoidM;
            if (jc < avoid_m) g_autoAvoidLatch = true;
            else if (jc > avoid_m + 0.12f) g_autoAvoidLatch = false;
            const bool hard_avoid = g_autoAvoidLatch;
            const bool soft_avoid = (!hard_avoid && jc < avoid_m + 0.18f);
            if ((hard_avoid || soft_avoid) && fabsf(jl - jr) > 0.06f) g_autoBias = (jl >= jr) ? 1.0f : -1.0f;

            const float sx = bs.px - g_stuckRefX, sy = bs.py - g_stuckRefY;
            if (sx * sx + sy * sy > .15f * .15f) {
              g_stuckRefX = bs.px; g_stuckRefY = bs.py; g_stuckMs = now_ms;
            }
            const bool stuck_escape = ((int32_t)(now_ms - g_stuckMs) > 3500) && (ai.mapMode == 0);

            float dx_t = ai.tgtX - bs.px, dy_t = ai.tgtY - bs.py;
            float dist_t = sqrtf(dx_t * dx_t + dy_t * dy_t);
            float des_yaw = (dist_t > 0.22f) ? CfEkfController::fast_atan2f(dy_t, dx_t) : bs.yaw;
            float yerr = des_yaw - bs.yaw;
            while (yerr > 3.14159265f) yerr -= 6.28318531f;
            while (yerr < -3.14159265f) yerr += 6.28318531f;

            if (ai.mapMode == 2) {
              vxt = (0.0f - bs.px) * 0.6f;
              vyt = (0.0f - bs.py) * 0.6f;
              yr_t = 0.0f;
              // #049 断链自主返航到达原点后自动切入软着陆
              if (c.fault == flight::LINK && (bs.px * bs.px + bs.py * bs.py) < 0.20f * 0.20f) {
                Lock l;
                if (control.armed && control.cmd.mode == 1) control.cmd.mode = 2;
              }
            } else if (hard_avoid || stuck_escape) {
              const float cy = cosf(bs.yaw), sy = sinf(bs.yaw);
              const float vf_t = (jc < 0.18f) ? -0.06f : 0.03f;
              const float vl_t = 0.14f * g_autoBias;
              vxt = cy * vf_t - sy * vl_t;
              vyt = sy * vf_t + cy * vl_t;
              yr_t = 0.78f * g_autoBias;  // 果断转身离开死角，朝向开阔走廊
            } else if (soft_avoid) {
              const float cy = cosf(bs.yaw), sy = sinf(bs.yaw);
              const float vf_t = fminf(0.22f, g_paramCruiseSpd * 0.75f);
              const float vl_t = 0.08f * g_autoBias;
              vxt = cy * vf_t - sy * vl_t;
              vyt = sy * vf_t + cy * vl_t;
              yr_t = 0.45f * g_autoBias;
            } else if (dist_t > 0.22f) {
              const float spd = fminf(g_paramCruiseSpd, fmaxf(0.18f, dist_t * 0.75f));
              vxt = (dx_t / dist_t) * spd;
              vyt = (dy_t / dist_t) * spd;
              yr_t = fmaxf(-0.38f, fminf(0.38f, yerr * 0.75f));
            } else {
              const float cy = cosf(bs.yaw), sy = sinf(bs.yaw);
              const float spd = fminf(0.26f, g_paramCruiseSpd);
              vxt = cy * spd;
              vyt = sy * spd;
              yr_t = 0.14f * g_autoBias;
            }
          }
          const float prev_vx = g_autoVx, prev_vy = g_autoVy;
          const float dv = 0.28f * dt_s;
          g_autoVx += fmaxf(-dv, fminf(dv, vxt - g_autoVx));
          g_autoVy += fmaxf(-dv, fminf(dv, vyt - g_autoVy));
          // #001 计算精确平滑加速度前馈 (m/s^2)
          const float inv_dt = 1.0f / fmaxf(dt_s, 0.0005f);
          const float ax_b = (g_autoVx - prev_vx) * inv_dt;
          const float ay_b = (g_autoVy - prev_vy) * inv_dt;
          g_autoYaw += (yr_t - g_autoYaw) * fminf(1.0f, 3.5f * dt_s);
          g_autoPx += g_autoVx * dt_s;
          g_autoPy += g_autoVy * dt_s;
          const float dx = g_autoPx - bs.px, dy = g_autoPy - bs.py;
          const float lead = sqrtf(dx * dx + dy * dy);
          if (lead > 0.22f) {
            g_autoPx = bs.px + dx * (0.22f / lead);
            g_autoPy = bs.py + dy * (0.22f / lead);
          }
          yawInCmd = g_autoYaw;
          ffAx = ay_b;
          ffAy = ax_b;
        }
        spPx = g_autoPy;
        spPy = g_autoPx;
        ffVx = g_autoVy;
        ffVy = g_autoVx;
      }
      const float cRoll = (posMode || trajMode || autoJepa) ? 0.0f : CfEkfController::clampf(cmd.roll * 0.001f, -0.15f, 0.15f);
      const float cPitch = (posMode || trajMode || autoJepa) ? 0.0f : CfEkfController::clampf(cmd.pitch * 0.001f, -0.15f, 0.15f);
      const int64_t mixStart = esp_timer_get_time();
      done = g_ekf.mixBody(cmd.thrust, rates[0], rates[1], dt_s, motors, cRoll,
                           cPitch, cmd.mode, yawInCmd, rates[2], cmd.cm * 0.01f, spPx, spPy, trajMode, ffVx, ffVy, ffAx, ffAy);
      t.mixUs = (uint32_t)(esp_timer_get_time() - mixStart);
    } else
      g_ekf.resetIntegrators();
    bool enabled;
    {
      Lock l;
      if (c.armed && c.seq == control.seq && done)
        control.stop(0, cmd.mode == 2 ? control.fault : flight::INVALID_STATE);
      enabled = control.armed && c.armed && c.seq == control.seq;
    }
    if (!enabled) memset(motors, 0, sizeof(motors));
    int64_t t2_us = esp_timer_get_time();

    if (!g_dshot.send(motors)) {
      {
        Lock l;
        driveReady = false;
        if (control.armed) control.stop(0, flight::DRIVE);
      }
      memset(motors, 0, sizeof(motors));
      g_dshot.send(motors);
      enabled = false;
    }
    t.dshotUs = (uint32_t)(esp_timer_get_time() - t2_us);
    t.s = g_ekf.bodyState();
    t.eff = enabled ? g_ekf.last_eff_thr_ : 0;
    t.bodyRollSp = enabled ? -g_ekf.target_native_pitch : 0;
    t.bodyPitchSp = enabled ? -g_ekf.target_native_roll : 0;
    t.trust = g_ekf.flow_trust_;
    t.ref = g_ekf.alt_ref_m_;
    t.terrain = g_ekf.terrainM();
    // Authority-adjusted yaw demand and measured body rate, both mrad/s.
    t.yawIn = enabled ? cmd.yaw : 0;
    t.yawRate = (int)lrintf(g_ekf.correctedYawRate(rates[2]) * 1000.0f);
    memcpy(t.m, motors, sizeof(motors));
    t.imuReadUs = (uint32_t)(t1_us - t0_us);
    t.controllerUs = (uint32_t)(t2_us - t1_us);
    t.outputUs = (uint32_t)(esp_timer_get_time() - t2_us);
    {
      Lock l;
      if (c.armed) tailUntil = now_ms + 500;
      published = t;
    }
    const uint32_t ex_us = (uint32_t)(esp_timer_get_time() - t0_us);
    if (t.mixUs && t.controllerUs >= 150) ++t.overCtrl;
    if (t.mixUs && t.imuReadUs + t.controllerUs + t.outputUs >= 700) ++t.overLoop;

    if (++loop_cnt > 50) {
      if (dt_us > g_dtMaxUs) g_dtMaxUs = dt_us;
      if (dt_us < g_dtMinUs) g_dtMinUs = dt_us;

      if (dt_us > 2050u) g_lateCnt = g_lateCnt + 1u;
    }

    // Wall-clock 50 Hz blackbox. Never stream the ring until the tail is frozen.
    wasArmed = c.armed;
    if (g_bb && (c.armed || (tailUntil && (int32_t)(tailUntil - now_ms) > 0)) &&
        (int32_t)(now_ms - nextRecord) >= 0) {
      nextRecord += 20;
      if ((int32_t)(now_ms - nextRecord) >= 0) nextRecord = now_ms + 20;
      auto mm = [](float x) { return (int16_t)lrintf(fminf(32767, fmaxf(-32768, x * 1000))); };
      auto ageMs = [](uint32_t a) { return (uint16_t)(a < 65535u ? a : 65535u); };
      // Last complete body-frame IMU sample. Ages are sensor ages at the
      // controller timestamp, never an estimate of actuator response time.
      auto mdps = [](float rate) { return (int32_t)lrintf(rate * 57295.77951f); };
      BbSample row = {
          now_ms,
          f.flowSeq,
          f.tofSeq,
          (uint16_t)(dt_us > 65535 ? 65535 : dt_us),
          (uint16_t)(ex_us > 65535 ? 65535 : ex_us),
          mm(t.s.px),
          mm(t.s.py),
          mm(t.s.pz),
          (int16_t)(t.s.roll * 572.958f),
          (int16_t)(t.s.pitch * 572.958f),
          (int16_t)(remainderf(t.s.yaw, 6.2831853f) * 572.958f),
          f.dx,
          f.dy,
          (uint16_t)(t.s.vbat_filt * 1000),
          (uint16_t)cmd.thrust,
          (uint16_t)t.eff,
          f.fq,
          (uint8_t)(t.trust * 100),
          (uint8_t)cmd.mode,
          (uint8_t)c.armed,
          (uint8_t)c.fault,
          c.boot,
          c.seq,
          mm(accel[0]),
          mm(accel[1]),
          mm(accel[2]),
          mdps(rates[0]),
          mdps(rates[1]),
          mdps(rates[2]),
          {(uint16_t)t.m[0], (uint16_t)t.m[1], (uint16_t)t.m[2], (uint16_t)t.m[3]},
          ageMs(h.imuAge),
          ageMs(h.flowAge),
          ageMs(h.tofAge),
          (uint16_t)lrintf(f.z * 1000),
          (uint16_t)cmd.cm,
          cmd.frame,
          (uint16_t)(c.armed ? ageMs((int32_t)(now_ms - c.last) < 0 ? 0 : now_ms - c.last) : 65535),
          (uint16_t)lrintf(h.battery * 1000),
          (int16_t)lrintf(t.bodyRollSp * 572.958f),
          (int16_t)lrintf(t.bodyPitchSp * 572.958f),
          mm(t.ref),
          {}};
      BbCamera capture;
      {
        Lock l;
        capture = latestCamera;
      }
      row.camera = newCameraSample(capture, recordStart, now_ms, lastCamera);
      Lock l;
      if (bbWrite - bbRead < BB_QUEUE) {
        bbPending[bbWrite % BB_QUEUE] = row;
        ++bbWrite;
      } else {
        ++bbDropped;
      }
    }
    // 完整周期计入抽样和入队；保留三段遥测的历史口径。
    g_execUs = (uint32_t)(esp_timer_get_time() - t0_us);
    if (loop_cnt > 50 && g_execUs > g_execMaxUs) g_execMaxUs = g_execUs;
  }
}

// Core 0: 100 Hz flow and range-ready polling, independent range cadence, 10 Hz ADC.
static void sensor_task(void* arg) {
  Sensors f;
  r7i::BaroReference reference;
  uint32_t lastZeroUs = 0;
  TickType_t wake = xTaskGetTickCount();
  int vinStableCnt = 0;
  bool vinDebounced = (gpio_get_level((gpio_num_t)r7i::PIN_PGOOD) != 0);
  g_vinPlugged = vinDebounced;
  if (vinDebounced && !armed()) setChargeMode(true);
  int64_t nextVinUs = esp_timer_get_time() + 100000LL;
  for (uint32_t tick = 0;; ++tick) {
    drainBlackbox();
    int64_t nowUs = esp_timer_get_time();
    if (nowUs >= nextVinUs) {
      nextVinUs = nowUs + 100000LL;  // 10 Hz 采样 GPIO43 (VIN_DET)
      bool rawVin = (gpio_get_level((gpio_num_t)r7i::PIN_PGOOD) != 0);
      if (rawVin != vinDebounced) {
        if (++vinStableCnt >= 15) {  // #072 1.5 s 防抖确认 USB 插拔，杜绝接触抖动误切充电模式
          vinDebounced = rawVin;
          vinStableCnt = 0;
          g_vinPlugged = vinDebounced;
          g_chargeManual = false;  // 发生真实插拔，交回自动模式
          if (!armed()) setChargeMode(vinDebounced);
        }
      } else {
        vinStableCnt = 0;
        if (!g_chargeManual && !armed() && g_chargeMode != vinDebounced) {
          setChargeMode(vinDebounced);
        }
      }
      // #059 异步把学习到的悬停油门持久化至 NVS（绝不阻塞 Core 1）
      if (g_needSaveHover && !armed()) {
        g_needSaveHover = false;
        nvs_handle_t nh;
        if (nvs_open("r7i_params", NVS_READWRITE, &nh) == ESP_OK) {
          nvs_set_i32(nh, "hover_thr_x10", (int32_t)lrintf(g_saveHoverThr * 10.0f));
          nvs_commit(nh);
          nvs_close(nh);
        }
      }
    }
    if (g_chargeMode && !armed()) {
      // 低功耗充电监控模式：跳过高频光流与 ToF 轮询，仅 10 Hz 读电压 + 1 Hz 读气压计温度
      float vb = g_hw.readVbat();
      if (vb > 0) {
        f.battery = vb;
        f.batUs = (uint32_t)esp_timer_get_time();
      }
      if ((tick % 10u) == 0u) {
        float pa;
        if (g_hw.readBaro(pa)) g_baroTempC = g_hw.baro_temp_c;
      }
      {
        Lock l;
        incoming = f;
      }
      vTaskDelay(pdMS_TO_TICKS(100));
      wake = xTaskGetTickCount();
      continue;
    }
    int16_t dx = 0, dy = 0;
    uint8_t q = 0;
    if (g_hw.readFlow(dx, dy, q)) {
      f.dx = dx;
      f.dy = dy;
      f.fq = q;
      f.flowUs = (uint32_t)esp_timer_get_time();
      g_flowCnt = ++f.flowSeq;
      Lock l;
      incoming = f;
    }
    {
      float z = 0;
      if (g_hw.readTof(z)) {
        f.z = z;
        f.tofUs = (uint32_t)esp_timer_get_time();
        g_tofCnt = ++f.tofSeq;
      }
      f.status = g_hw.rangeStatus;
      f.tofEvents = g_hw.rangeEvents;
      f.tofErr = g_hw.rangeErrors;
      f.tofCounter = g_hw.lastTofStream;
      f.rawMm = g_hw.rawRange;
      f.tofPin = g_hw.tofGpio;
      f.tofDup = g_hw.rangeDuplicates;
    }
    if (tick % 10 == 0) {
      float vb = g_hw.readVbat() * g_vbatScale;  // #073 支持 NVS 校准电池分压系数
      if (vb > 0) {
        f.battery = vb;
        f.batUs = (uint32_t)esp_timer_get_time();
        // #074 极低电未充电自动深度休眠保护（< 3.05V 持续 30 秒且未插 USB），防止 21700 过放报废
        static int lowBatSleepCnt = 0;
        if (!armed() && !g_vinPlugged && vb > 2.2f && vb < 3.05f) {
          if (++lowBatSleepCnt >= 300) {
            gpio_set_level((gpio_num_t)r7i::PIN_LED, 0);
            gpio_set_level((gpio_num_t)r7i::PIN_IMU_PWR, 0);
            esp_wifi_stop();
            esp_deep_sleep_start();
          }
        } else {
          lowBatSleepCnt = 0;
        }
      }
    }
    if (tick % 4 == 0) {
      // 25 赫兹轮询，约 16 赫兹有效样本。总线事务在快照锁外完成。
      float pa;
      if (g_hw.readBaro(pa)) {
        g_baroTempC = g_hw.baro_temp_c;
        const uint32_t us = (uint32_t)esp_timer_get_time();
        const bool ground = !armed() && f.tofUs && us - f.tofUs < 150000 && f.z < .06f;
        if (ground) {
          if (us - lastZeroUs > 1000000) reference = {};
          lastZeroUs = us;
        }
        if (reference.height(pa, ground, f.baro_alt_m)) f.baroUs = us;
      }
    }
    {
      Lock l;
      incoming = f;
    }
    xTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
  }
}

// Core 0 (PRO_CPU): Low-Latency Wi-Fi AP (WIFI_PS_NONE) + Exact 50 Hz MAVLink v2 UDP
static void wifi_mavlink_task(void* arg) {
  g_mav.init(14550);
  TickType_t mav_wake = xTaskGetTickCount();
  uint32_t tick = 0;
  int64_t t_rate = esp_timer_get_time();
  uint32_t c_imu = 0, c_flw = 0, c_tof = 0, c_mav = 0;
  while (true) {
    g_mav.pollRx();
    uint32_t ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    auto nav = snapshot();
    if ((tick % 50) == 0) {
      g_mav.sendHeartbeat(armed());
      g_mavCnt = g_mavCnt + 1u;
    }
    if ((tick % 2) == 0) {
      g_mav.sendAttitude(ms, nav.s);
      g_mavCnt = g_mavCnt + 1u;
    }
    if ((tick % 5) == 0) {
      g_mav.sendLocalPosNed(ms, nav.s);
      g_mavCnt = g_mavCnt + 1u;
    }
    int64_t now_r = esp_timer_get_time();
    if (now_r - t_rate >= 1000000LL) {
      float dt_s = (float)(now_r - t_rate) * 1e-6f;
      uint32_t ni = g_imuCnt, nf = g_flowCnt, nt = g_tofCnt, nm = g_mavCnt;
      g_imuHz = (float)(ni - c_imu) / dt_s;
      c_imu = ni;
      g_flowHz = (float)(nf - c_flw) / dt_s;
      c_flw = nf;
      g_tofHz = (float)(nt - c_tof) / dt_s;
      c_tof = nt;
      g_mavHz = (float)(nm - c_mav) / dt_s;
      c_mav = nm;
      t_rate = now_r;
    }
    tick++;
    xTaskDelayUntil(&mav_wake, pdMS_TO_TICKS(20));  // Exact 50.0 Hz loop!
  }
}

static volatile bool g_camOk = false;
static volatile bool g_camHwJpeg = false;
static volatile int g_camErr = 0;
static volatile uint32_t g_camFrames = 0;
static volatile float g_camFps = 0.0f;
static volatile float g_visEnergy = 0.0f;
static volatile float g_visDx = 0.0f, g_visDy = 0.0f, g_visConf = 0.0f, g_visMs = 0.0f;
static volatile uint32_t g_visEdges = 0;
// #092 已移除废弃的 19.2KB g_grayLatest 静态缓冲区，释放宝贵 RAM！

static void init_camera_core0() {
  camera_config_t c = {};
  c.pin_pwdn = -1;
  c.pin_reset = -1;
  c.pin_xclk = 11;
  c.pin_sccb_sda = 40;
  c.pin_sccb_scl = 41;
  c.sccb_i2c_port = 0;  // I2C0 (pins 40/41) -> I2C1 stays 100% dedicated to QMI8658A IMU!
  c.pin_d7 = 10;
  c.pin_d6 = 12;
  c.pin_d5 = 13;
  c.pin_d4 = 21;
  c.pin_d3 = 48;
  c.pin_d2 = 39;
  c.pin_d1 = 38;
  c.pin_d0 = 47;
  c.pin_vsync = 3;
  c.pin_href = 9;
  c.pin_pclk = 14;
  // V7.2-clean-cam-launch：直接干净初始化 16 MHz QQVGA YUV422 + PSRAM 双缓冲（移除本机不支持的 JPEG 探针避免脏寄存器残留）
  g_camHwJpeg = false;
  g_camOk = false;
  c.xclk_freq_hz = 16000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_YUV422;
  c.frame_size = FRAMESIZE_QQVGA;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  esp_err_t cerr = esp_camera_init(&c);
  g_camOk = (cerr == ESP_OK);
  g_camErr = (int)cerr;
  if (g_camOk) {
    sensor_t* s = esp_camera_sensor_get();
    if (s) {
      s->set_brightness(s, 1);
      s->set_contrast(s, 1);
      // 恢复自然室内自动白平衡（根因实锤为机身 PIN_LED 每 5 帧闪烁漏光进入镜头！）
      s->set_wb_mode(s, 0);
      s->set_whitebal(s, 1);
      s->set_awb_gain(s, 1);
      s->set_exposure_ctrl(s, 1);
      s->set_aec2(s, 1);
      s->set_gain_ctrl(s, 1);
      s->set_ae_level(s, 0);
      s->set_gainceiling(s, GAINCEILING_4X);
      s->set_bpc(s, 1);
      s->set_wpc(s, 1);
    }
  }
}

// Core 0: 15 Hz 高清 320x240 彩色 JPEG 分片 UDP 图传（零阻塞、不占用飞控 Core 1）
static void vision_task(void* arg) {
  g_visTaskHandle = xTaskGetCurrentTaskHandle();
  esp_task_wdt_add(nullptr);  // #089 接入 TWDT 看门狗监控视觉/AI 主循环
  TickType_t wake = xTaskGetTickCount();
  int64_t t_fps = esp_timer_get_time();
  uint32_t f_cnt = 0;
  int64_t healthySince = 0, previousFrame = 0;
  uint32_t previousImu = 0;
  const auto* running = esp_ota_get_running_partition();
  const bool otaSlot = running && running->subtype != ESP_PARTITION_SUBTYPE_APP_FACTORY;
  while (true) {
    esp_task_wdt_reset();
    // #070 过温保护：IMU 或气压计超 72°C 自动降帧降温
    g_thermalThrottle = (g_imuTempC > 72.0f || g_baroTempC > 72.0f);
    if (g_chargeMode && !armed() && (!otaSlot || g_otaConfirmed)) {
      vTaskDelay(pdMS_TO_TICKS(250));
      wake = xTaskGetTickCount();
      continue;
    }
    if (g_camOk) {
      camera_fb_t* fb = esp_camera_fb_get();
      const bool valid_hw = g_camHwJpeg && fb && fb->len > 200 && fb->len <= 38000 && fb->buf[0] == 0xFF && fb->buf[1] == 0xD8;
      const bool valid_yuv = !g_camHwJpeg && fb && fb->width >= 160 && fb->height >= 120 && fb->len >= (size_t)fb->width * fb->height * 2;
      if (valid_hw || valid_yuv) {
        int64_t tv0 = esp_timer_get_time();
        g_camFrames = g_camFrames + 1u;
        // 仅在路线 B (g_visMode==5) 需要机载 TinyJEPA-S3 推理时才采样 RGB；手飞 (m=0) 与路线 A (m=3) 零 AI 开销！
        if (g_visMode == 5) {
          static float rgb_s3[3][18][24];
          bool rgb_ready = false;
          Snapshot snap;
          { Lock l; snap = published; }
          if (valid_yuv) {
            const int w = (int)fb->width;
            const int h = (int)fb->height;
            const int pitch_shift = (int)fmaxf(-18.0f, fminf(18.0f, snap.s.pitch * 57.29578f * (h / 75.0f)));
            const uint8_t* p = fb->buf;
            for (int y = 0; y < 18; ++y) {
              int sy = (y * h) / 18 + (h / 40) - pitch_shift;
              if (sy < 0) sy = 0;
              if (sy >= h) sy = h - 1;
              for (int x = 0; x < 24; ++x) {
                int sx = ((x * w) / 24 + 2) & ~1;
                if (sx >= w - 1) sx = (w - 2) & ~1;
                const uint8_t* px = p + (sy * w + sx) * 2;
                const float Y = (float)px[0];
                const float U = (float)px[1] - 128.0f;
                const float V = (float)px[3] - 128.0f;
                float r = (Y + 1.402f * V) * (1.0f / 255.0f);
                float g = (Y - 0.344f * U - 0.714f * V) * (1.0f / 255.0f);
                float b = (Y + 1.772f * U) * (1.0f / 255.0f);
                rgb_s3[0][y][x] = r < 0.0f ? 0.0f : (r > 1.0f ? 1.0f : r);
                rgb_s3[1][y][x] = g < 0.0f ? 0.0f : (g > 1.0f ? 1.0f : g);
                rgb_s3[2][y][x] = b < 0.0f ? 0.0f : (b > 1.0f ? 1.0f : b);
              }
            }
            rgb_ready = true;
          } else {
            static uint8_t* s_rgb_psram = nullptr;
            if (!s_rgb_psram) s_rgb_psram = (uint8_t*)heap_caps_malloc(320 * 240 * 3, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (s_rgb_psram && fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, s_rgb_psram)) {
              const int pitch_shift = (int)fmaxf(-24.0f, fminf(24.0f, snap.s.pitch * 57.29578f * 3.0f));
              for (int y = 0; y < 18; ++y) {
                int sy = (y * 240) / 18 + 6 - pitch_shift;
                if (sy < 0) sy = 0;
                if (sy > 239) sy = 239;
                for (int x = 0; x < 24; ++x) {
                  const int sx = (x * 320) / 24 + 6;
                  const uint8_t* px = s_rgb_psram + (sy * 320 + sx) * 3;
                  rgb_s3[0][y][x] = (float)px[2] * (1.0f / 255.0f);
                  rgb_s3[1][y][x] = (float)px[1] * (1.0f / 255.0f);
                  rgb_s3[2][y][x] = (float)px[0] * (1.0f / 255.0f);
                }
              }
              rgb_ready = true;
            }
          }
          if (rgb_ready) {
            const auto jp = tiny_jepa::infer(rgb_s3);
            int strong_edges = 0, glass_glint = 0;
            float lum_sum = 0.0f;
            for (int y = 8; y <= 13; ++y) {
              for (int x = 8; x <= 15; ++x) {
                float lum = 0.3f * rgb_s3[0][y][x] + 0.59f * rgb_s3[1][y][x] + 0.11f * rgb_s3[2][y][x];
                float lum_r = 0.3f * rgb_s3[0][y][x + 1] + 0.59f * rgb_s3[1][y][x + 1] + 0.11f * rgb_s3[2][y][x + 1];
                float lum_d = 0.3f * rgb_s3[0][y + 1][x] + 0.59f * rgb_s3[1][y + 1][x] + 0.11f * rgb_s3[2][y + 1][x];
                lum_sum += lum;
                if (fabsf(lum - lum_r) + fabsf(lum - lum_d) > 0.24f) ++strong_edges;
                if (lum > 0.82f && fabsf(lum - lum_r) > 0.28f && fabsf(lum - lum_d) < 0.08f) ++glass_glint;
              }
            }
            const float mean_lum = lum_sum * (1.0f / 48.0f);
            const bool frame_valid = (mean_lum > 0.07f && mean_lum < 0.94f);
            static int prev_edges = 0;
            const bool looming = (strong_edges >= 22 && (strong_edges - prev_edges) >= 10);
            prev_edges = strong_edges;
            g_visEdges = (uint32_t)strong_edges;
            float jc_fused = jp.clr_c;
            if (strong_edges >= 28 || looming || glass_glint >= 12) jc_fused = fminf(jc_fused, 0.24f);

            AiSnap ai_cur;
            portENTER_CRITICAL(&mutexAi);
            ai_cur = g_ai;
            portEXIT_CRITICAL(&mutexAi);
            if (frame_valid) {
              ai_cur.jL = 0.55f * ai_cur.jL + 0.45f * jp.clr_l;
              ai_cur.jC = 0.55f * ai_cur.jC + 0.45f * jc_fused;
              ai_cur.jR = 0.55f * ai_cur.jR + 0.45f * jp.clr_r;
              ai_cur.jColl = 0.55f * ai_cur.jColl + 0.45f * jp.coll;
            }
            g_visDx = ai_cur.jL; g_visDy = ai_cur.jC; g_visConf = ai_cur.jR;
            if (!armed()) {
              g_map.reset();
              ai_cur.mapMode = 0; ai_cur.mapCovPct = 0; ai_cur.mapObsCnt = 0;
              ai_cur.tgtX = ai_cur.tgtY = ai_cur.rthDistM = 0.0f;
              ai_cur.autoStartMs = snap.ms;
            } else if (snap.s.pz > 0.22f && frame_valid) {
              g_map.updateFromJepa(snap.s.px, snap.s.py, snap.s.yaw, ai_cur.jL, ai_cur.jC, ai_cur.jR);
              int32_t elapsed_ms = (int32_t)(snap.ms - ai_cur.autoStartMs);
              if (elapsed_ms < 0) elapsed_ms = 0;
              bool link_lost = false;
              { Lock l; link_lost = (control.fault == flight::LINK); }
              const float rth_v_thresh = fminf(3.52f, 3.38f + 0.015f * g_map.rth_dist_m);
              bool want_home = link_lost || (g_map.mode >= 1) || (elapsed_ms > 45000) || (snap.s.vbat_filt < rth_v_thresh);
              if (!want_home) {
                if (!g_map.planNextWaypoint(snap.s.px, snap.s.py, false, 5.5f) && elapsed_ms > 15000) {
                  g_map.mode = 1; want_home = true;
                }
              }
              if (want_home && g_map.mode < 2) {
                g_map.mode = 1;
                g_map.planNextWaypoint(snap.s.px, snap.s.py, true, 5.8f);
              }
              ai_cur.mapMode = g_map.mode;
              ai_cur.mapCovPct = (uint8_t)fminf(100.0f, (float)g_map.explored_cnt * 100.0f / (float)(OnboardMapPlanner::N * OnboardMapPlanner::N));
              ai_cur.mapObsCnt = g_map.obs_cnt;
              ai_cur.tgtX = g_map.tgt_x; ai_cur.tgtY = g_map.tgt_y; ai_cur.rthDistM = g_map.rth_dist_m;
            }
            portENTER_CRITICAL(&mutexAi);
            g_ai = ai_cur;
            portEXIT_CRITICAL(&mutexAi);
          }
        }
        // #086 从首个健康帧计时，断流、IMU 停更或进入飞行都重新计时。
        // 确认调用可能写 Flash，须与解锁互斥，且不能持自旋锁调用。
        if (otaSlot && !g_otaConfirmed) {
          const auto state = snapshot();
          const auto nowUs = esp_timer_get_time();
          const auto imu = g_imuCnt;
          if (!driveReady || armed() || imu == previousImu || nowUs - previousFrame > 250000 ||
              health(state, (uint32_t)nowUs).imuAge > 15) {
            healthySince = 0;
          } else if (!healthySince) {
            healthySince = nowUs;
          } else if (nowUs - healthySince >= 5000000LL && g_camFrames > 15 && imu > 1000) {
            bool ready;
            {
              Lock l;
              ready = otaConfirming = !control.armed;
            }
            if (ready) {
              g_otaConfirmed = esp_ota_mark_app_valid_cancel_rollback() == ESP_OK;
              Lock l;
              otaConfirming = false;
            }
            healthySince = 0;
          }
          previousFrame = nowUs;
          previousImu = imu;
        }
        // V7.2-clean-cam-launch：停止 PIN_LED 每 5/2 帧闪烁，杜绝红蓝/紫光漏入紧邻的 OV2640 镜头干扰图传与 AI 视觉
        gpio_set_level((gpio_num_t)r7i::PIN_LED, 0);
        int64_t now = esp_timer_get_time();
        if (g_udpVidSock >= 0 && now < g_udpVidUntilUs) {
          const uint8_t* jpg = nullptr;
          uint8_t* jpg_alloc = nullptr;
          size_t jpg_len = 0;
          if (valid_hw) {
            jpg = fb->buf;
            jpg_len = fb->len;
          } else {
            uint8_t jpg_q = (g_thermalThrottle || (g_lastStaRssi < 0 && g_lastStaRssi < -78)) ? 52 : 72;
            if (frame2jpg(fb, jpg_q, &jpg_alloc, &jpg_len) && jpg_alloc && jpg_len > 100 && jpg_len <= 38000) {
              jpg = jpg_alloc;
            }
          }
          if (jpg && jpg_len > 100 && jpg_len <= 38000) {
            uint16_t fid = (uint16_t)(g_udpFrameId + 1u);
            g_udpFrameId = fid;
            constexpr size_t kChunk = 1280;
            uint8_t total = (uint8_t)((jpg_len + kChunk - 1) / kChunk);
            if (total > 0 && total <= 32) {
              static uint8_t pkt[8 + kChunk];
              for (uint8_t idx = 0; idx < total; ++idx) {
                size_t off = (size_t)idx * kChunk;
                size_t n = jpg_len - off;
                if (n > kChunk) n = kChunk;
                pkt[0] = 0x52;  // 'R'
                pkt[1] = 0x37;  // '7'
                pkt[2] = (uint8_t)(fid & 0xFF);
                pkt[3] = (uint8_t)(fid >> 8);
                pkt[4] = idx;
                pkt[5] = total;
                pkt[6] = 0xFE;  // 彩色 JPEG 分片标记
                pkt[7] = 0xFF;
                memcpy(pkt + 8, jpg + off, n);
                sendto(g_udpVidSock, pkt, 8 + n, 0, (struct sockaddr*)&g_udpVidPeer, sizeof(g_udpVidPeer));
                if (idx + 1 < total) esp_rom_delay_us(120);
              }
            }
          }
          if (jpg_alloc) free(jpg_alloc);
        }
        esp_camera_fb_return(fb);
        g_visMs = (float)(esp_timer_get_time() - tv0) * 0.001f;
        f_cnt++;
        if (now - t_fps >= 1000000LL) {
          g_camFps = (float)f_cnt * 1000000.0f / (float)(now - t_fps);
          f_cnt = 0;
          t_fps = now;
        }
        // 主动让出 1 tick 给 httpd / udp_fast，防止高负载压图饿死 HTTP 遥测！
        vTaskDelay(1);
      } else if (fb) {
        esp_camera_fb_return(fb);
        vTaskDelay(1);
      }
    }
    // 满速 25 Hz 高清图传周期（过温时降至 10 Hz）
    const uint32_t vis_period_ms = g_thermalThrottle ? 100u : 40u;
    xTaskDelayUntil(&wake, pdMS_TO_TICKS(vis_period_ms));
  }
}

static esp_err_t vis_raw_handler(httpd_req_t* req) {
  return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "use /mjpeg");
}

static esp_err_t cam_stream_handler(httpd_req_t* req) {
  return vis_raw_handler(req);
}

static esp_err_t cam_jpg_handler(httpd_req_t* req) {
  if (!g_camOk) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "cam off");
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "fb fail");
  g_camFrames = g_camFrames + 1u;
  esp_err_t res = ESP_FAIL;
  if (g_camHwJpeg) {
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    res = httpd_resp_send(req, (const char*)fb->buf, fb->len);
  } else {
    uint8_t* jpg = nullptr;
    size_t jpg_len = 0;
    if (frame2jpg(fb, 75, &jpg, &jpg_len) && jpg && jpg_len > 100) {
      httpd_resp_set_type(req, "image/jpeg");
      httpd_resp_set_hdr(req, "Cache-Control", "no-store");
      res = httpd_resp_send(req, (const char*)jpg, jpg_len);
    } else {
      res = httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "jpg fail");
    }
    if (jpg) free(jpg);
  }
  esp_camera_fb_return(fb);
  return res;
}

// Keep flash for flight code. The desktop GCS owns all motion commands.
static esp_err_t index_get_handler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_sendstr(req, R"html(<title>R7i</title><h1>R7i</h1>
<a href="/api/state">实时状态</a> · <a href="/api/bb">黑匣子</a>
<form method="post" action="/api/stop"><button>急停断桨</button></form>)html");
}

static esp_err_t resetstats_post_handler(httpd_req_t* req) {
  g_dtMaxUs = 0;
  g_dtMinUs = 999999;
  g_execMaxUs = 0;
  g_lateCnt = 0;
  return httpd_resp_sendstr(req, "{\"ok\":1}");
}

// One schema / one coherent navigation sample for both transports.
static int telemetry(char* b, size_t len, bool full) {
  flight::Guard c;
  Snapshot t;
  unsigned dropped;
  {
    Lock l;
    dropped = bbDropped;
    c = control;
    t = published;
  }
  const uint32_t nowUs = (uint32_t)esp_timer_get_time();
  const auto h = health(t, nowUs);
  const auto& s = t.s;
  const auto& f = t.raw;
  // 缺测或超过四个气压周期，发送空值，避免把无效高度显示成零米。
  char baroMm[16] = "null";
  if (f.baroUs && nowUs - f.baroUs < 250000)
    snprintf(baroMm, sizeof(baroMm), "%d", (int)lrintf(f.baro_alt_m * 1000));
  AiSnap ai_t;
  portENTER_CRITICAL(&mutexAi);
  ai_t = g_ai;
  portEXIT_CRITICAL(&mutexAi);
  // #068 21700 锂电真实电量百分比估算 (3.30V=0% .. 4.15V=100%)
  const float soc_pct = fmaxf(0.0f, fminf(100.0f, (s.vbat_filt - 3.30f) / (4.15f - 3.30f) * 100.0f));
  int n = snprintf(
      b, len,
      "{\"proto\":2,\"boot\":%lu,\"ms\":%lu,\"seq\":%lu,\"frame\":%lu,"
      "\"arm\":%d,\"thr\":%d,\"hov\":%d,\"altCm\":%d,\"fault\":%d,"
      "\"imuHz\":%.1f,\"imuAge\":%lu,\"tofAge\":%lu,\"flowAge\":%lu,"
      "\"flowSeq\":%lu,\"tofSeq\":%lu,\"rangeStatus\":%d,\"flowHz\":%.1f,\"tofHz\":%.1f,"
      "\"fdx\":%d,\"fdy\":%d,\"fq\":%d,\"trust\":%.3f,\"px\":%.4f,\"py\":%.4f,"
      "\"vx\":%.3f,\"vy\":%.3f,\"vz\":%.3f,\"altEst\":%d,\"roll\":%.2f,\"pitch\":%.2f,"
      "\"yaw\":%.2f,\"yawIn\":%d,\"yawRate\":%d,\"vb\":%d,\"eff\":%d,\"m\":[%d,%d,%d,%d],"
      "\"obs\":%.2f,\"tx\":%.2f,\"ty\":%.2f,\"exMax\":%lu,\"drive\":%d,\"bbOk\":%d,\"refMm\":%d,\"batMv\":%d,"
      "\"armAboveMv\":%d,\"armMaxMv\":%d,\"baroAltMm\":%s,\"terrainMm\":%d,"
      "\"rollSp\":%.2f,\"pitchSp\":%.2f,\"imuReadUs\":%lu,\"controllerUs\":%lu,\"outputUs\":%lu",
      (unsigned long)c.boot, (unsigned long)t.ms, (unsigned long)c.seq, (unsigned long)c.cmd.frame, c.armed,
      c.cmd.thrust, c.cmd.mode, c.cmd.cm, (int)c.fault, (double)g_imuHz, (unsigned long)h.imuAge,
      (unsigned long)h.tofAge, (unsigned long)h.flowAge, (unsigned long)f.flowSeq, (unsigned long)f.tofSeq,
      f.status, (double)g_flowHz, (double)g_tofHz, f.dx, f.dy, f.fq, (double)t.trust, (double)s.px,
      (double)s.py, (double)s.vx, (double)s.vy, (double)s.vz, (int)lrintf(s.pz * 1000), s.roll * 57.29578,
      s.pitch * 57.29578, s.yaw * 57.29578, t.yawIn, t.yawRate, flight::milliVolts(s.vbat_filt), (int)t.eff,
      t.m[0], t.m[1], t.m[2], t.m[3], (double)ai_t.jColl, (double)g_autoPx, (double)g_autoPy,
      (unsigned long)g_execMaxUs, h.drive, g_bb != nullptr, (int)(t.ref * 1000),
      flight::milliVolts(h.battery), flight::kStartAboveMv, flight::kStartMaxMv, baroMm,
      (int)lrintf(t.terrain * 1000), t.bodyRollSp * 57.29578,
      t.bodyPitchSp * 57.29578, (unsigned long)t.imuReadUs, (unsigned long)t.controllerUs,
      (unsigned long)t.outputUs);
  if (n <= 0 || (size_t)n + 2 > len) return -1;
  int extra = snprintf(b + n, len - n,
      ",\"imuSpi\":%d,\"imuErr\":%lu,\"imuSkip\":%lu,\"imuTimeout\":%lu,\"mixUs\":%lu,\"dshotUs\":%lu,"
      "\"overCtrl\":%lu,\"overLoop\":%lu,\"camFps\":%.1f,\"hwJpeg\":%d,\"visMode\":%u",
      g_hw.imu_is_spi, (unsigned long)t.imuErr, (unsigned long)t.imuSkip, (unsigned long)t.imuTimeout,
      (unsigned long)t.mixUs, (unsigned long)t.dshotUs, (unsigned long)t.overCtrl,
      (unsigned long)t.overLoop, (double)g_camFps, g_camHwJpeg, g_visMode);
  if (extra <= 0 || (size_t)(n + extra) + 2 > len) return -1;
  n += extra;
  if (full) {
    int staRssi = 0;
    wifi_sta_list_t stas = {};
    if (esp_wifi_ap_get_sta_list(&stas) == ESP_OK && stas.num > 0) staRssi = stas.sta[0].rssi;
    else {
      wifi_ap_record_t ap_rec = {};
      if (esp_wifi_sta_get_ap_info(&ap_rec) == ESP_OK) staRssi = ap_rec.rssi;
    }
    g_lastStaRssi = staRssi;
    // #071 四电机输出均衡度监测（百分比）
    int mImbal = 0;
    if (c.armed) {
      int mmin = t.m[0], mmax = t.m[0], msum = 0;
      for (int i = 0; i < 4; ++i) {
        if (t.m[i] < mmin) mmin = t.m[i];
        if (t.m[i] > mmax) mmax = t.m[i];
        msum += t.m[i];
      }
      int mavg = msum / 4;
      if (mavg > 50) mImbal = (mmax - mmin) * 100 / mavg;
    }
    // #089 栈高水位线监控（字节）
    const unsigned long ctrlStk = g_ctrlTaskHandle ? (unsigned long)uxTaskGetStackHighWaterMark(g_ctrlTaskHandle) : 0ul;
    const unsigned long visStk = g_visTaskHandle ? (unsigned long)uxTaskGetStackHighWaterMark(g_visTaskHandle) : 0ul;
    // 从 r7i-hover-v8.0-sysid-dji 升级，保留原协议，并增加相对气压高度与地形高度。
    int k = snprintf(b + n, len - n,
                     ",\"ver\":\"r7i-hover-v8.1-dji-terrain-video\",\"drdyIrq\":%lu,\"minUs\":%lu,\"maxUs\":%lu,"
                     "\"execUs\":%lu,\"execMaxUs\":%lu,\"mavHz\":%.1f,\"camOk\":%d,\"otaConfirmed\":%d,\"camErr\":%d,"
                     "\"camFrames\":%lu,\"visDx\":%.2f,\"visDy\":%.2f,\"visConf\":%.1f,"
                     "\"visMs\":%.2f,\"visEdges\":%lu,\"kf\":%d,\"bbDropped\":%u,"
                     "\"apCh\":%d,\"chScore\":%d,\"txPwr\":%d,\"staIp\":\"%s\","
                     "\"imu\":%d,\"flowOk\":%d,\"tofOk\":%d,"
                     "\"tofEvents\":%lu,\"tofDup\":%lu,\"tofErr\":%lu,\"tofCounter\":%d,"
                     "\"rangeMm\":%d,\"tofPin\":%d,\"tofPll\":%u,"
                     "\"baroOk\":%d,\"baroTempC\":%.1f,\"imuTempC\":%.1f,\"chargeMode\":%d,\"vin\":%d,\"staRssi\":%d,"
                     "\"socPct\":%.0f,\"mapMode\":%u,\"rthDistM\":%.2f,\"mapCovPct\":%u,\"mapObsCnt\":%u,"
                     "\"thermal\":%d,\"mImbal\":%d,\"ctrlStk\":%lu,\"visStk\":%lu,\"hoverThr\":%.1f",
                     (unsigned long)g_drdyIrqCnt, (unsigned long)g_dtMinUs, (unsigned long)g_dtMaxUs,
                     (unsigned long)g_execUs, (unsigned long)g_execMaxUs, (double)g_mavHz, g_camOk, g_otaConfirmed, g_camErr,
                     (unsigned long)g_camFrames, (double)g_visDx, (double)g_visDy,
                     (double)g_visConf, (double)g_visMs, (unsigned long)g_visEdges, (int)(ai_t.jColl * 100.0f), dropped,
                     g_apCh, g_chBestScore, g_txPwrQ, g_staIp, g_hw.imu_ok, g_hw.flow_ok, g_hw.tof_ok,
                     (unsigned long)f.tofEvents, (unsigned long)f.tofDup, (unsigned long)f.tofErr,
                     f.tofCounter, f.rawMm, f.tofPin, (unsigned)g_hw.tofPll, g_hw.baro_ok ? 1 : 0,
                     (double)g_baroTempC, (double)g_imuTempC, g_chargeMode ? 1 : 0, g_vinPlugged ? 1 : 0,
                     staRssi, (double)soc_pct, (unsigned)ai_t.mapMode, (double)ai_t.rthDistM,
                     (unsigned)ai_t.mapCovPct, (unsigned)ai_t.mapObsCnt, g_thermalThrottle ? 1 : 0,
                     mImbal, ctrlStk, visStk, (double)g_ekf.saved_hover_thr_);
    if (k <= 0 || (size_t)(n + k) + 2 > len) return -1;
    n += k;
  }
  b[n++] = '}';
  b[n] = 0;
  return n;
}
static esp_err_t state_get_handler(httpd_req_t* req) {
  char buf[2560];
  int n = telemetry(buf, sizeof(buf), true);
  if (n < 0) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "telemetry");
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, n);
}

static esp_err_t bb_get_handler(httpd_req_t* req) {
  const auto now = (uint32_t)(esp_timer_get_time() / 1000);
  bool busy;
  {
    Lock l;
    busy = !g_bb || control.armed || bbOpen || bbRead != bbWrite || (tailUntil && (int32_t)(tailUntil - now) > 0);
    if (!busy) bbOpen = true;
  }
  if (busy) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "no frozen recording");
  struct Release {
    ~Release() {
      Lock l;
      bbOpen = false;
    }
  } release;
  httpd_resp_set_type(req, "text/csv");
  if (httpd_resp_send_chunk(req, BB_CSV, strlen(BB_CSV)) != ESP_OK) return ESP_FAIL;
  int cnt = g_bbCount, start = (g_bbHead - cnt + BB_CAP) % BB_CAP;
  char block[1400];
  size_t used = 0;
  for (int i = 0; i < cnt; i++) {
    if (sizeof(block) - used < 480) {
      if (httpd_resp_send_chunk(req, block, used) != ESP_OK) return ESP_FAIL;
      used = 0;
    }
    const auto& sample = g_bb[(start + i) % BB_CAP];
    int n = formatSample(block + used, sizeof(block) - used, sample);
    if (n < 0) return ESP_FAIL;
    used += n;
  }
  if (used && httpd_resp_send_chunk(req, block, used) != ESP_OK) return ESP_FAIL;
  return httpd_resp_send_chunk(req, nullptr, 0);
}

static uint32_t queryUint(const char* q, const char* key) {
  char v[16] = {};
  if (httpd_query_key_value(q, key, v, sizeof(v)) != ESP_OK || v[0] < '0' || v[0] > '9') return 0;
  char* end = nullptr;
  unsigned long n = strtoul(v, &end, 10);
  return *end || n > 2147483647 ? 0 : n;
}

static esp_err_t charge_post_handler(httpd_req_t* req) {
  if (armed()) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "armed");
  char q[32] = {}, v[8] = {};
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
      httpd_query_key_value(q, "on", v, sizeof(v)) == ESP_OK) {
    g_chargeManual = true;
    setChargeMode(atoi(v) != 0);
  }
  char out[112];
  snprintf(out, sizeof(out),
           "{\"ok\":1,\"chargeMode\":%d,\"vin\":%d,\"txPwr\":%d,\"baroTempC\":%.1f,\"imuTempC\":%.1f}",
           g_chargeMode ? 1 : 0, g_vinPlugged ? 1 : 0, (int)g_txPwrQ, (double)g_baroTempC,
           (double)g_imuTempC);
  return httpd_resp_sendstr(req, out);
}

static esp_err_t arm_post_handler(httpd_req_t* req) {
  if (g_chargeMode) setChargeMode(false);
  char q[100] = {};
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK)
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing command");
  const uint32_t seq = queryUint(q, "seq"), boot = queryUint(q, "boot");
  char v[4] = {};
  bool ok = false;
  if (httpd_query_key_value(q, "on", v, sizeof(v)) == ESP_OK) {
    if (!strcmp(v, "0")) {
      stopFlight(seq);
      ok = true;
    }
    if (!strcmp(v, "1") && queryUint(q, "proto") == 2) {
      auto now = esp_timer_get_time();
      auto h = health(snapshot(), (uint32_t)now);
      Lock l;
      ok = g_bb && !bbOpen && !otaConfirming && control.arm(boot, seq, (uint32_t)(now / 1000), h);
    }
  }
  if (!ok) httpd_resp_set_status(req, "409 Conflict");
  return httpd_resp_sendstr(req, ok ? "{\"ok\":1}" : "{\"ok\":0,\"err\":\"check_failed\"}");
}
static esp_err_t stop_post_handler(httpd_req_t* req) {
  char q[64] = {};
  httpd_req_get_url_query_str(req, q, sizeof(q));
  stopFlight(queryUint(q, "seq"));
  return httpd_resp_sendstr(req, "{\"ok\":1}");
}

static esp_err_t sleep_post_handler(httpd_req_t* req) {
  if (armed()) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "armed");
  httpd_resp_sendstr(req, "{\"ok\":1,\"mode\":\"deep_sleep\"}");
  vTaskDelay(pdMS_TO_TICKS(150));
  gpio_set_level((gpio_num_t)r7i::PIN_LED, 0);
  gpio_set_level((gpio_num_t)r7i::PIN_IMU_PWR, 0);
  esp_wifi_stop();
  esp_deep_sleep_start();  // Ultra-low-power deep sleep (~20 uA) until power-cycle/reset!
  return ESP_OK;
}

// #093 轻量局域网鉴权 Token 校验（若 NVS 未配置 token 则默认放行，兼容本地无缝开发）
static bool check_api_token(httpd_req_t* req) {
  if (g_apiToken[0] == '\0') return true;
  char hdr[40] = {};
  if (httpd_req_get_hdr_value_str(req, "X-R7i-Token", hdr, sizeof(hdr)) == ESP_OK && strcmp(hdr, g_apiToken) == 0) {
    return true;
  }
  httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "invalid token");
  return false;
}

static esp_err_t ota_post_handler(httpd_req_t* req) {
  if (!check_api_token(req)) return ESP_OK;
  if (armed()) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "disarm first");
  const esp_partition_t* part = esp_ota_get_next_update_partition(nullptr);
  char contentType[96] = {};
  if (httpd_req_get_hdr_value_str(req, "Content-Type", contentType, sizeof(contentType)) != ESP_OK ||
      strcmp(contentType, "application/octet-stream") || !part || req->content_len < 1024 ||
      req->content_len >= 1043000 || req->content_len > part->size)
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "raw app binary required");
  esp_ota_handle_t h = 0;
  if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK) {
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota begin fail");
  }
  static char buf[2048];
  int rem = req->content_len;
  while (rem > 0) {
    int r = httpd_req_recv(req, buf, rem > (int)sizeof(buf) ? (int)sizeof(buf) : rem);
    if (r <= 0) {
      esp_ota_abort(h);
      return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv fail");
    }
    if (esp_ota_write(h, buf, r) != ESP_OK) {
      esp_ota_abort(h);
      return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "write fail");
    }
    rem -= r;
  }
  if (esp_ota_end(h) != ESP_OK || esp_ota_set_boot_partition(part) != ESP_OK) {
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota end fail");
  }
  httpd_resp_sendstr(req, "OK");
  vTaskDelay(pdMS_TO_TICKS(300));
  esp_restart();
  return ESP_OK;
}

static uint8_t scan_best_channel(int scores[14], int* outApCount) {
  for (int i = 0; i < 14; ++i) scores[i] = 0;
  wifi_scan_config_t sc = {};
  sc.show_hidden = true;
  sc.scan_type = WIFI_SCAN_TYPE_ACTIVE;
  sc.scan_time.active.min = 30;
  sc.scan_time.active.max = 80;
  if (esp_wifi_scan_start(&sc, true) != ESP_OK) {
    if (outApCount) *outApCount = 0;
    return g_apCh;
  }
  uint16_t n = 0;
  esp_wifi_scan_get_ap_num(&n);
  if (n > 32) n = 32;
  wifi_ap_record_t recs[32];
  if (n > 0) esp_wifi_scan_get_ap_records(&n, recs);
  if (outApCount) *outApCount = (int)n;
  static const float kOv[5] = {1.00f, 0.75f, 0.45f, 0.20f, 0.05f};
  for (uint16_t i = 0; i < n; ++i) {
    int c = recs[i].primary;
    int pwr = recs[i].rssi + 100;
    if (pwr < 1) pwr = 1;
    for (int ch = 1; ch <= 13; ++ch) {
      int d = abs(ch - c);
      if (d <= 4) scores[ch] += (int)(pwr * kOv[d]);
    }
  }
  uint8_t best = 1;
  int bestS = scores[1];
  for (uint8_t ch = 2; ch <= 13; ++ch) {
    if (scores[ch] < bestS) {
      bestS = scores[ch];
      best = ch;
    }
  }
  g_chBestScore = bestS;
  return best;
}

static esp_err_t mode_post_handler(httpd_req_t* req) {
  // 允许空中在 m=0(纯悬停) 与 m=5(纯机载AI探索) 之间无缝切换，实现一次起飞完成全部试验！
  char q[32] = {}, v[8] = {};
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
      httpd_query_key_value(q, "m", v, sizeof(v)) == ESP_OK) {
    int m = atoi(v);
    if (m >= 0 && m <= 5) {
      if (armed() && m != 0 && m != 5) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "armed");
      if (m == 5 && g_visMode != 5) {
        // 这里只发模式和计时信息，轨迹状态统一由 Core 1 在切换时重置。
        Snapshot s = snapshot();
        portENTER_CRITICAL(&mutexAi);
        g_ai.autoStartMs = s.ms;
        portEXIT_CRITICAL(&mutexAi);
      }
      Lock l;
      if (control.armed && m != 0 && m != 5) return ESP_FAIL;
      if (g_visMode != m) {
        control.cmd.roll = control.cmd.pitch = control.cmd.yaw = 0;
        g_visMode = (uint8_t)m;
      }
    }
  }
  char out[48];
  snprintf(out, sizeof(out), "{\"ok\":1,\"visMode\":%u}", (unsigned)g_visMode);
  return httpd_resp_sendstr(req, out);
}

static esp_err_t txpwr_post_handler(httpd_req_t* req) {
  if (armed()) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "armed");
  char q[32] = {}, v[8] = {};
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
      httpd_query_key_value(q, "q", v, sizeof(v)) == ESP_OK) {
    int p = atoi(v);
    if (p < 8) p = 8;
    if (p > 80) p = 80;
    if (esp_wifi_set_max_tx_power((int8_t)p) == ESP_OK) {
      int8_t actual = p;
      esp_wifi_get_max_tx_power(&actual);
      g_txPwrQ = actual;
    }
  }
  char out[64];
  snprintf(out, sizeof(out), "{\"ok\":1,\"txPwr\":%d,\"dbm\":%.2f}", (int)g_txPwrQ, (double)g_txPwrQ * 0.25);
  return httpd_resp_sendstr(req, out);
}

static esp_err_t scan_get_handler(httpd_req_t* req) {
  if (armed()) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "armed");
  char q[32] = {};
  bool apply = (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && strstr(q, "apply=1") != nullptr);
  int scores[14], apCnt = 0;
  uint8_t best = scan_best_channel(scores, &apCnt);
  if (apply && g_staIp[0] == '\0' && best != g_apCh) {
    wifi_config_t ap_cfg = {};
    esp_wifi_get_config(WIFI_IF_AP, &ap_cfg);
    ap_cfg.ap.channel = best;
    esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
    g_apCh = best;
  }
  char out[256];
  snprintf(
      out, sizeof(out),
      "{\"ok\":1,\"aps\":%d,\"bestCh\":%u,\"apCh\":%u,\"scores\":[%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d]}",
      apCnt, (unsigned)best, (unsigned)g_apCh, scores[1], scores[2], scores[3], scores[4], scores[5],
      scores[6], scores[7], scores[8], scores[9], scores[10], scores[11], scores[12], scores[13]);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(req, out);
}

// #077 修复 URL 解码（支持 %40 -> @ 等特殊字符密码）+ #076 NVS 持久化保存 Wi-Fi 凭据
static void url_decode_inplace(char* s) {
  auto hexv = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  };
  char* o = s;
  for (const char* p = s; *p; ++p) {
    if (*p == '%' && p[1] && p[2]) {
      int hi = hexv(p[1]), lo = hexv(p[2]);
      if (hi >= 0 && lo >= 0) { *o++ = (char)((hi << 4) | lo); p += 2; continue; }
    } else if (*p == '+') { *o++ = ' '; continue; }
    *o++ = *p;
  }
  *o = '\0';
}

static esp_err_t wifi_post_handler(httpd_req_t* req) {
  if (!check_api_token(req)) return ESP_OK;
  if (armed()) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "armed");
  char body[160] = {};
  int r = httpd_req_recv(req, body, sizeof(body) - 1);
  if (r <= 0) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty");
  body[r] = '\0';
  char ssid[36] = {}, pass[68] = {};
  httpd_query_key_value(body, "ssid", ssid, sizeof(ssid));
  httpd_query_key_value(body, "pass", pass, sizeof(pass));
  url_decode_inplace(ssid);
  url_decode_inplace(pass);
  wifi_config_t sta_cfg = {};
  if (strlcpy((char*)sta_cfg.sta.ssid, ssid, sizeof(sta_cfg.sta.ssid)) >= sizeof(sta_cfg.sta.ssid) ||
      strlcpy((char*)sta_cfg.sta.password, pass, sizeof(sta_cfg.sta.password)) >= sizeof(sta_cfg.sta.password))
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "wifi field too long");
  nvs_handle_t nh;
  if (nvs_open("r7i_wifi", NVS_READWRITE, &nh) == ESP_OK) {
    nvs_set_str(nh, "ssid", ssid);
    nvs_set_str(nh, "pass", pass);
    nvs_commit(nh);
    nvs_close(nh);
  }
  if (ssid[0] == '\0') {
    esp_wifi_disconnect();
    g_staIp[0] = '\0';
    return httpd_resp_sendstr(req, "{\"ok\":1,\"sta\":\"disconnected\"}");
  }
  esp_wifi_disconnect();
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
  esp_wifi_connect();
  return httpd_resp_sendstr(req, "{\"ok\":1,\"sta\":\"connecting\"}");
}

static esp_err_t reboot_post_handler(httpd_req_t* req) {
  if (armed()) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "disarm first");
  httpd_resp_sendstr(req, "{\"ok\":1,\"reboot\":1}");
  vTaskDelay(pdMS_TO_TICKS(150));
  esp_restart();
  return ESP_OK;
}

// #090 在线热调参数接口（GET/POST /api/params），支持 NVS 持久化，免重刷调参
static void load_params_from_nvs() {
  // 21700 电池真实悬停基准冷启动预设为 580‰（不改 cf_ekf.h 轻载默认 430‰ 以保持离线回归兼容）
  g_ekf.saved_hover_thr_ = 580.0f;
  g_ekf.hover_thr_est_ = 580.0f;
  nvs_handle_t nh;
  if (nvs_open("r7i_params", NVS_READONLY, &nh) != ESP_OK) return;
  int32_t v = 0;
  if (nvs_get_i32(nh, "hover_thr_x10", &v) == ESP_OK && v >= 5000 && v <= 6800) {
    g_ekf.saved_hover_thr_ = v * 0.1f;
    g_ekf.hover_thr_est_ = g_ekf.saved_hover_thr_;
  }
  if (nvs_get_i32(nh, "kp_pos_x100", &v) == ESP_OK && v >= 80 && v <= 400) g_ekf.kp_pos = v * 0.01f;
  if (nvs_get_i32(nh, "kp_vel_d10", &v) == ESP_OK && v >= 60 && v <= 240)
    g_ekf.kp_vel = (v * 0.1f) * (3.14159265f / 180.0f);
  // 旧内环允许更大的姿态增益，保留旧键供回退，避免覆盖新内模的默认值。
  if (nvs_get_i32(nh, "v8_att_x10", &v) == ESP_OK && v >= 40 && v <= 60) {
    g_ekf.kp_att = g_ekf.kp_att_p = v * 0.1f;
  }
  if (nvs_get_i32(nh, "avoid_cm", &v) == ESP_OK && v >= 15 && v <= 80) g_paramAvoidM = v * 0.01f;
  if (nvs_get_i32(nh, "cruise_cms", &v) == ESP_OK && v >= 12 && v <= 60) g_paramCruiseSpd = v * 0.01f;
  if (nvs_get_i32(nh, "vbat_sc_x1000", &v) == ESP_OK && v >= 850 && v <= 1150) g_vbatScale = v * 0.001f;
  size_t tl = sizeof(g_apiToken);
  nvs_get_str(nh, "api_token", g_apiToken, &tl);
  nvs_close(nh);
}

static esp_err_t params_get_handler(httpd_req_t* req) {
  char out[256];
  snprintf(out, sizeof(out),
           "{\"ok\":1,\"kp_pos\":%.2f,\"kp_vel_deg\":%.1f,\"kp_att\":%.1f,\"avoid_m\":%.2f,"
           "\"cruise_spd\":%.2f,\"hover_thr\":%.1f,\"vbat_scale\":%.3f,\"has_token\":%d}",
           (double)g_ekf.kp_pos, (double)(g_ekf.kp_vel * 57.29578f), (double)g_ekf.kp_att,
           (double)g_paramAvoidM, (double)g_paramCruiseSpd, (double)g_ekf.saved_hover_thr_,
           (double)g_vbatScale, g_apiToken[0] != '\0' ? 1 : 0);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(req, out);
}

static esp_err_t params_post_handler(httpd_req_t* req) {
  if (!check_api_token(req)) return ESP_OK;
  if (armed()) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "disarm first");
  char q[160] = {}, v[24] = {};
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) {
    int r = httpd_req_recv(req, q, sizeof(q) - 1);
    if (r > 0) q[r] = '\0';
  }
  nvs_handle_t nh;
  bool has_nvs = (nvs_open("r7i_params", NVS_READWRITE, &nh) == ESP_OK);
  if (httpd_query_key_value(q, "kp_pos", v, sizeof(v)) == ESP_OK) {
    float x = fmaxf(0.8f, fminf(4.0f, strtof(v, nullptr)));
    g_ekf.kp_pos = x;
    if (has_nvs) nvs_set_i32(nh, "kp_pos_x100", (int32_t)lrintf(x * 100.0f));
  }
  if (httpd_query_key_value(q, "kp_vel_deg", v, sizeof(v)) == ESP_OK) {
    float x = fmaxf(6.0f, fminf(24.0f, strtof(v, nullptr)));
    g_ekf.kp_vel = x * (3.14159265f / 180.0f);
    if (has_nvs) nvs_set_i32(nh, "kp_vel_d10", (int32_t)lrintf(x * 10.0f));
  }
  if (httpd_query_key_value(q, "kp_att", v, sizeof(v)) == ESP_OK) {
    float x = fmaxf(4.0f, fminf(6.0f, strtof(v, nullptr)));
    g_ekf.kp_att = g_ekf.kp_att_p = x;
    if (has_nvs) nvs_set_i32(nh, "v8_att_x10", (int32_t)lrintf(x * 10.0f));
  }
  if (httpd_query_key_value(q, "avoid_m", v, sizeof(v)) == ESP_OK) {
    float x = fmaxf(0.15f, fminf(0.80f, strtof(v, nullptr)));
    g_paramAvoidM = x;
    if (has_nvs) nvs_set_i32(nh, "avoid_cm", (int32_t)lrintf(x * 100.0f));
  }
  if (httpd_query_key_value(q, "cruise_spd", v, sizeof(v)) == ESP_OK) {
    float x = fmaxf(0.12f, fminf(0.60f, strtof(v, nullptr)));
    g_paramCruiseSpd = x;
    if (has_nvs) nvs_set_i32(nh, "cruise_cms", (int32_t)lrintf(x * 100.0f));
  }
  if (httpd_query_key_value(q, "vbat_scale", v, sizeof(v)) == ESP_OK) {
    float x = fmaxf(0.85f, fminf(1.15f, strtof(v, nullptr)));
    g_vbatScale = x;
    if (has_nvs) nvs_set_i32(nh, "vbat_sc_x1000", (int32_t)lrintf(x * 1000.0f));
  }
  if (httpd_query_key_value(q, "api_token", v, sizeof(v)) == ESP_OK) {
    snprintf(g_apiToken, sizeof(g_apiToken), "%s", v);
    if (has_nvs) nvs_set_str(nh, "api_token", g_apiToken);
  }
  if (has_nvs) {
    nvs_commit(nh);
    nvs_close(nh);
  }
  return params_get_handler(req);
}

// #053 机载 48x48 2D 地图 RLE 压缩回传接口（GET /api/map），单包仅 ~400 字节，PC 实时直读机载真实地图！
static esp_err_t map_get_handler(httpd_req_t* req) {
  static char out[2048];
  int n = snprintf(out, sizeof(out), "{\"n\":%d,\"res\":0.25,\"ox\":%d,\"oy\":%d,\"rle\":\"",
                   OnboardMapPlanner::N, g_map.origin_gx, g_map.origin_gy);
  uint8_t cur = g_map.grid[0][0];
  int run = 0;
  const int total = OnboardMapPlanner::N * OnboardMapPlanner::N;
  for (int i = 0; i < total; ++i) {
    uint8_t v = g_map.grid[i / OnboardMapPlanner::N][i % OnboardMapPlanner::N];
    if (v == cur && run < 99) {
      ++run;
    } else {
      if (n + 6 < (int)sizeof(out) - 8) n += snprintf(out + n, sizeof(out) - n, "%u:%d,", (unsigned)cur, run);
      cur = v;
      run = 1;
    }
  }
  if (run > 0 && n + 6 < (int)sizeof(out) - 8) n += snprintf(out + n, sizeof(out) - n, "%u:%d", (unsigned)cur, run);
  n += snprintf(out + n, sizeof(out) - n, "\"}");
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, out, n);
}

static void start_http_server() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.core_id = 0;
  cfg.stack_size = 8192;
  cfg.max_uri_handlers = 22;
  cfg.max_open_sockets = 7;
  cfg.recv_wait_timeout = 3;
  cfg.send_wait_timeout = 3;
  cfg.lru_purge_enable = true;
  httpd_handle_t srv = nullptr;
  if (httpd_start(&srv, &cfg) == ESP_OK) {
    httpd_uri_t u0 = {"/", HTTP_GET, index_get_handler, nullptr};
    httpd_uri_t u1 = {"/api/state", HTTP_GET, state_get_handler, nullptr};
    httpd_uri_t u2 = {"/api/bb", HTTP_GET, bb_get_handler, nullptr};
    httpd_uri_t u3 = {"/api/arm", HTTP_POST, arm_post_handler, nullptr};
    httpd_uri_t u5 = {"/api/stop", HTTP_POST, stop_post_handler, nullptr};
    httpd_uri_t u6 = {"/api/ota", HTTP_POST, ota_post_handler, nullptr};
    httpd_uri_t u7 = {"/api/resetstats", HTTP_POST, resetstats_post_handler, nullptr};
    httpd_uri_t u8 = {"/api/cam/jpg", HTTP_GET, cam_jpg_handler, nullptr};
    httpd_uri_t u9 = {"/api/sleep", HTTP_POST, sleep_post_handler, nullptr};
    httpd_uri_t u12 = {"/api/mode", HTTP_POST, mode_post_handler, nullptr};
    httpd_uri_t u13 = {"/api/txpwr", HTTP_POST, txpwr_post_handler, nullptr};
    httpd_uri_t u14 = {"/api/scan", HTTP_GET, scan_get_handler, nullptr};
    httpd_uri_t u15 = {"/api/wifi", HTTP_POST, wifi_post_handler, nullptr};
    httpd_uri_t u16 = {"/api/charge", HTTP_POST, charge_post_handler, nullptr};
    httpd_uri_t u17 = {"/api/reboot", HTTP_POST, reboot_post_handler, nullptr};
    httpd_uri_t u18 = {"/api/params", HTTP_GET, params_get_handler, nullptr};
    httpd_uri_t u19 = {"/api/params", HTTP_POST, params_post_handler, nullptr};
    httpd_uri_t u20 = {"/api/map", HTTP_GET, map_get_handler, nullptr};
    httpd_register_uri_handler(srv, &u0);
    httpd_register_uri_handler(srv, &u1);
    httpd_register_uri_handler(srv, &u2);
    httpd_register_uri_handler(srv, &u3);
    httpd_register_uri_handler(srv, &u5);
    httpd_register_uri_handler(srv, &u6);
    httpd_register_uri_handler(srv, &u7);
    httpd_register_uri_handler(srv, &u8);
    httpd_register_uri_handler(srv, &u9);
    httpd_register_uri_handler(srv, &u12);
    httpd_register_uri_handler(srv, &u13);
    httpd_register_uri_handler(srv, &u17);
    httpd_register_uri_handler(srv, &u14);
    httpd_register_uri_handler(srv, &u15);
    httpd_register_uri_handler(srv, &u16);
    httpd_register_uri_handler(srv, &u18);
    httpd_register_uri_handler(srv, &u19);
    httpd_register_uri_handler(srv, &u20);
  }
  // Dedicated port 81 raw video stream server on Core 0 (never blocks port 80 /api/state!)
  httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
  scfg.server_port = 81;
  scfg.ctrl_port = 32769;
  scfg.core_id = 0;
  scfg.stack_size = 6144;
  scfg.max_open_sockets = 4;
  scfg.recv_wait_timeout = 3;
  scfg.send_wait_timeout = 3;
  scfg.lru_purge_enable = true;
  httpd_handle_t ssrv = nullptr;
  if (httpd_start(&ssrv, &scfg) == ESP_OK) {
    httpd_uri_t us = {"/stream", HTTP_GET, cam_stream_handler, nullptr};
    httpd_register_uri_handler(ssrv, &us);
  }
}

static void wifi_ip_event_handler(void* arg, esp_event_base_t base, int32_t id, void* data) {
  if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
    auto* ev = (ip_event_got_ip_t*)data;
    snprintf(g_staIp, sizeof(g_staIp), IPSTR, IP2STR(&ev->ip_info.ip));
    uint8_t primary = g_apCh;
    wifi_second_chan_t second;
    if (esp_wifi_get_channel(&primary, &second) == ESP_OK) g_apCh = primary;
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
    g_staIp[0] = '\0';
    // #079 未解锁时后台自动重连 STA，办公室跨 AP 漫游自动恢复
    if (!armed()) esp_wifi_connect();
  }
}

static void init_wifi_ap_low_latency() {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_ap();
  g_staNetif = esp_netif_create_default_wifi_sta();
  ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_ip_event_handler, nullptr));
  ESP_ERROR_CHECK(
      esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, &wifi_ip_event_handler, nullptr));

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));

  wifi_config_t ap_cfg = {};
  strcpy((char*)ap_cfg.ap.ssid, "R7i-Drone");
  ap_cfg.ap.ssid_len = strlen("R7i-Drone");
  ap_cfg.ap.channel = 6;
  ap_cfg.ap.max_connection = 4;
  ap_cfg.ap.authmode = WIFI_AUTH_OPEN;

  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
  // #076 优先从 NVS 读取已保存 Wi-Fi 凭据，若为空则回落 SCF-IoT-2G；#078 消除 AP/STA 信道冲突
  wifi_config_t sta_cfg = {};
  bool has_sta = false;
  nvs_handle_t nh;
  if (nvs_open("r7i_wifi", NVS_READONLY, &nh) == ESP_OK) {
    size_t sl = sizeof(sta_cfg.sta.ssid), pl = sizeof(sta_cfg.sta.password);
    if (nvs_get_str(nh, "ssid", (char*)sta_cfg.sta.ssid, &sl) == ESP_OK && sta_cfg.sta.ssid[0] != '\0') {
      nvs_get_str(nh, "pass", (char*)sta_cfg.sta.password, &pl);
      has_sta = true;
    }
    nvs_close(nh);
  }
  if (!has_sta) {
    strcpy((char*)sta_cfg.sta.ssid, "SCF-IoT-2G");
    strcpy((char*)sta_cfg.sta.password, "SCFuture@8888");
    has_sta = true;
  }
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
  ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20));
  ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
  ESP_ERROR_CHECK(esp_wifi_start());
  if (has_sta) esp_wifi_connect();
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  esp_wifi_set_max_tx_power(g_txPwrQ);
}

// Core 0: Ultra-low-latency UDP RC/Telemetry (port 14551) + UDP Video Subscriber (port 14552)
static void udp_fast_task(void* arg) {
  int s_rc = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
  int s_vid = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
  struct sockaddr_in a1 = {}, a2 = {};
  a1.sin_family = AF_INET;
  a1.sin_port = htons(14551);
  a1.sin_addr.s_addr = htonl(INADDR_ANY);
  a2.sin_family = AF_INET;
  a2.sin_port = htons(14552);
  a2.sin_addr.s_addr = htonl(INADDR_ANY);
  bind(s_rc, (struct sockaddr*)&a1, sizeof(a1));
  bind(s_vid, (struct sockaddr*)&a2, sizeof(a2));
  g_udpVidSock = s_vid;

  struct timeval tv = {0, 20000};
  setsockopt(s_rc, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  setsockopt(s_vid, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  char rx[112], tx[1360];
  while (true) {
    struct sockaddr_in peer = {};
    socklen_t plen = sizeof(peer);
    int n = recvfrom(s_rc, rx, sizeof(rx) - 1, 0, (struct sockaddr*)&peer, &plen);
    if (n > 0) {
      rx[n] = 0;
      if (!strncmp(rx, "STOP", 4) || !strcmp(rx, "ARM=0")) {
        uint32_t seq = rx[4] == '=' ? (uint32_t)strtoul(rx + 5, nullptr, 10) : 0;
        stopFlight(seq <= 2147483647 ? seq : 0);
      } else if (n < (int)sizeof(rx) - 1 && !strncmp(rx, "THR=", 4) && (int)strlen(rx) == n) {
        flight::Input in;
        const uint8_t mode = g_visMode;
        if (flight::decode(rx + 4, in, mode == 3)) {
          const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
          Lock l;
          if (mode == g_visMode) control.accept(in, now);
        }
      }
      int m = telemetry(tx, sizeof(tx), false);
      if (m > 0) sendto(s_rc, tx, m, 0, (struct sockaddr*)&peer, plen);
    }
    plen = sizeof(peer);
    n = recvfrom(s_vid, rx, sizeof(rx) - 1, MSG_DONTWAIT, (struct sockaddr*)&peer, &plen);
    if (n > 0) {
      g_udpVidPeer = peer;
      g_udpVidUntilUs = esp_timer_get_time() + 10000000LL;  // 10s lease, renew with any UDP ping
    }
  }
}

extern "C" void app_main(void) {
  // #086 OTA 回滚保护：不再一启动就确认，改在 vision_task 稳定运行 5 秒且传感器均正常后才标记生效！
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

  // 先写灭灯电平再使能输出，摄像头首帧前也不点亮指示灯。
  gpio_set_level((gpio_num_t)r7i::PIN_LED, 0);
  gpio_set_direction((gpio_num_t)r7i::PIN_LED, GPIO_MODE_OUTPUT);
  // 配置 GPIO43 (VIN_DET) 为浮空输入（外部有 R6=100k / R7=150k 分压检测 5V 插电）
  gpio_reset_pin((gpio_num_t)r7i::PIN_PGOOD);
  gpio_set_direction((gpio_num_t)r7i::PIN_PGOOD, GPIO_MODE_INPUT);
  gpio_set_pull_mode((gpio_num_t)r7i::PIN_PGOOD, GPIO_FLOATING);

  init_wifi_ap_low_latency();
  control.boot = (esp_random() & 0x7fffffffu) | 1u;

  init_camera_core0();  // Init OV2640 GDMA + I2C0 (pins 40/41) on Core 0
  g_hw.initRest();      // Init PMW3901 SPI3 + VL53L1X sharing I2C0 + ADC VBAT on Core 0
  g_ekf.reset();
  load_params_from_nvs();
  g_bb = (BbSample*)heap_caps_calloc(BB_CAP, sizeof(BbSample), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  start_http_server();

  // Core 1: Hard real-time flight control driven by IMU DRDY
  xTaskCreatePinnedToCore(ctrl_task, "ctrlImu", 6144, nullptr, configMAX_PRIORITIES - 1, nullptr, 1);
  // Core 0: Async sensors + MAVLink v2 UDP + Web Debug Console
  xTaskCreatePinnedToCore(sensor_task, "sens100", 4096, nullptr, 8, nullptr, 0);
  xTaskCreatePinnedToCore(vision_task, "vis20", 8192, nullptr, 3, nullptr, 0);
  xTaskCreatePinnedToCore(wifi_mavlink_task, "mav_qgc", 4096, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(udp_fast_task, "udp_fast", 6144, nullptr, 7, nullptr, 0);
}
