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
#include "cf_ekf.h"
#include "mavlink_qgc.h"
#include "sensors_hw.h"
#include "onboard_vio.h"
#include "esc_1w_mute.h"

static DShotRmt4 g_dshot;
static volatile bool g_dshotHold = false;
static CfEkfController g_ekf;
static MavlinkQgcUdp g_mav;
static SensorsHw g_hw;
static OnboardVio g_vio;

static volatile bool g_armed = false;
static volatile uint32_t g_thrCmd = 0;
static volatile int g_lastMotors[4] = {0, 0, 0, 0};
static volatile float g_rollCmd = 0.0f;
static volatile float g_pitchCmd = 0.0f;
static volatile float g_yawCmd = 0.0f;
static volatile float g_altSpM = 0.45f;
static volatile int g_hoverMode = 0; // 0=manual, 1=auto-hover, 2=2s soft-land
static volatile uint32_t g_lastCmdMs = 0;
static volatile uint32_t g_dtMaxUs = 0;
static volatile uint32_t g_dtMinUs = 999999;
static volatile uint32_t g_execUs = 0;
static volatile uint32_t g_execMaxUs = 0;
static volatile uint32_t g_lateCnt = 0;
static volatile uint32_t g_imuCnt = 0, g_flowCnt = 0, g_tofCnt = 0, g_mavCnt = 0;
static volatile float g_imuHz = 0, g_flowHz = 0, g_tofHz = 0, g_mavHz = 0;
static volatile float g_yawDeg = 0.0f;
static volatile float g_lastGx = 0.0f, g_lastGy = 0.0f;
static volatile uint8_t g_visMode = 0; // 0=Hover, 1=ObstacleAvoid, 2=TargetTrack
static volatile int8_t g_txPwrQ = 56;  // quarter-dBm (56=14.0dBm empirical sweet spot)
static volatile uint8_t g_apCh = 6;
static volatile int g_chBestScore = 0;
static char g_staIp[20] = "";
static esp_netif_t* g_staNetif = nullptr;
static int g_udpVidSock = -1;
static struct sockaddr_in g_udpVidPeer = {};
static volatile int64_t g_udpVidUntilUs = 0;
static volatile uint16_t g_udpFrameId = 0;

struct BbSample {
  uint32_t ms;
  uint16_t dtUs, execUs;
  int16_t pxMm, pyMm, altMm;
  int16_t roll10, pitch10;
  uint16_t vbMv, thr;
};
static constexpr int BB_CAP = 1500;
static BbSample g_bb[BB_CAP];
static volatile int g_bbHead = 0;
static volatile int g_bbCount = 0;

static TaskHandle_t g_ctrlTaskHandle = nullptr;
static volatile uint32_t g_drdyIrqCnt = 0;

// Hardware GPIO46 (QMI8658A INT2 DRDY) ISR registered DIRECTLY on Core 1!
static void IRAM_ATTR on_imu_drdy_isr(void* arg) {
  g_drdyIrqCnt = g_drdyIrqCnt + 1u;
  BaseType_t hp = pdFALSE;
  vTaskNotifyGiveFromISR(g_ctrlTaskHandle, &hp);
  if (hp) portYIELD_FROM_ISR();
}

// Core 1 (APP_CPU): 500 Hz Hardware-DRDY Synchronized Flight Control Loop
static void ctrl_task(void* arg) {
  g_ctrlTaskHandle = xTaskGetCurrentTaskHandle();
  // Init IMU on Core 1 so I2C1 + GPIO46 DRDY ISR both live on Core 1 (ZERO Core 0 contention!)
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
  uint32_t loop_cnt = 0;

  while (true) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(4));
    int64_t t0_us = esp_timer_get_time();
    uint32_t dt_us = (uint32_t)(t0_us - last_us);
    last_us = t0_us;
    float dt_s = (float)dt_us * 1e-6f;
    if (dt_s < 0.0005f) dt_s = 0.0005f;
    if (dt_s > 0.0030f) dt_s = 0.0030f;

    float a_g[3] = {0, 0, 1}, g_rps[3] = {0, 0, 0};
    if (g_hw.readImu(a_g, g_rps)) {
      g_imuCnt = g_imuCnt + 1u;
      g_lastGx = g_rps[0];
      g_lastGy = g_rps[1];
      g_ekf.predictImu(a_g[0], a_g[1], a_g[2], g_rps[0], g_rps[1], g_rps[2], dt_s);
      g_yawDeg = g_ekf.s.yaw * 57.2958f;
    }
    int64_t t1_us = esp_timer_get_time();

    uint32_t last_cmd_ms = g_lastCmdMs;
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    int32_t cmd_age_ms = (int32_t)(now_ms - last_cmd_ms);
    if (g_armed && (cmd_age_ms > 1500 || fabsf(g_ekf.s.roll) > 1.13f || fabsf(g_ekf.s.pitch) > 1.13f)) {
      g_armed = false; // Safety interlock: link timeout or >65 deg crash flip auto-disarm!
      g_thrCmd = 0;
    }

    // Safety interlock: always reset PID integrators when disarmed so ground tilt NEVER winds up before takeoff!
    int motors[4] = {0, 0, 0, 0};
    if (!g_armed) {
      g_ekf.resetIntegrators();
    } else if (g_hoverMode > 0 || g_thrCmd > 0) {
      float base_thr = (float)g_thrCmd;
      if (base_thr > 750.0f) base_thr = 750.0f;
      bool land_done = g_ekf.computeMixer(0.0f, 0.0f, base_thr, g_rps[0], g_rps[1], dt_s, motors,
                                          g_rollCmd, g_pitchCmd, g_hoverMode, g_yawCmd, g_rps[2], g_altSpM);
      if (land_done) {
        g_armed = false;
        g_thrCmd = 0;
        g_hoverMode = 0;
        for (int i = 0; i < 4; ++i) motors[i] = 0;
      }
    } else {
      g_ekf.resetIntegrators();
    }
    int64_t t2_us = esp_timer_get_time();

    if (!g_dshotHold) {
      g_dshot.send(motors);
    }
    for (int i = 0; i < 4; ++i) g_lastMotors[i] = motors[i];

    int64_t t3_us = esp_timer_get_time();
    uint32_t ex_us = (uint32_t)(t3_us - t0_us);
    g_execUs = ex_us;
    uint32_t d0 = (uint32_t)(t1_us - t0_us);
    uint32_t d1 = (uint32_t)(t2_us - t1_us);
    uint32_t d2 = (uint32_t)(t3_us - t2_us);
    g_hw.spi_diag[0] = (uint8_t)(d0 > 255 ? 255 : d0);
    g_hw.spi_diag[1] = (uint8_t)(d1 > 255 ? 255 : d1);
    g_hw.spi_diag[2] = (uint8_t)(d2 > 255 ? 255 : d2);

    if (loop_cnt > 50) {
      if (dt_us > g_dtMaxUs) g_dtMaxUs = dt_us;
      if (dt_us < g_dtMinUs) g_dtMinUs = dt_us;
      if (ex_us > g_execMaxUs) g_execMaxUs = ex_us;
      if (dt_us > 2050u) g_lateCnt = g_lateCnt + 1u;
    }

    // Freeze on-drone blackbox on disarm (with 0.5s tail) so flight data is NEVER overwritten by idle ground data!
    static uint32_t s_bbTail = 0;
    if (g_armed) s_bbTail = 250;
    if (s_bbTail > 0 && (loop_cnt % 10) == 0) { // 50 Hz blackbox @ 500 Hz loop
      if (!g_armed) s_bbTail--;
      int idx = g_bbHead;
      g_bb[idx].ms = now_ms;
      g_bb[idx].dtUs = (uint16_t)(dt_us > 65535u ? 65535u : dt_us);
      g_bb[idx].execUs = (uint16_t)(ex_us > 65535u ? 65535u : ex_us);
      g_bb[idx].pxMm = (int16_t)(g_ekf.s.px * 1000.0f);
      g_bb[idx].pyMm = (int16_t)(g_ekf.s.py * 1000.0f);
      g_bb[idx].altMm = (int16_t)(g_ekf.s.pz * 1000.0f);
      g_bb[idx].roll10 = (int16_t)(g_ekf.s.roll * 572.958f);
      g_bb[idx].pitch10 = (int16_t)(g_ekf.s.pitch * 572.958f);
      g_bb[idx].vbMv = (uint16_t)(g_ekf.s.vbat_filt * 1000.0f);
      g_bb[idx].thr = (uint16_t)g_thrCmd;
      g_bbHead = (idx + 1) % BB_CAP;
      if (g_bbCount < BB_CAP) g_bbCount = g_bbCount + 1;
    }
    loop_cnt++;
  }
}

// Core 0 (PRO_CPU): Exact 100.0 Hz Hardware SPI3 Flow + 50.0 Hz I2C0 ToF + 10.0 Hz ADC VBAT (xTaskDelayUntil locked!)
static void sensor_task(void* arg) {
  int64_t last_flow_us = esp_timer_get_time();
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t tick = 0;
  while (true) {
    int16_t dx = 0, dy = 0;
    uint8_t squal = 0;
    if (g_hw.readFlow(dx, dy, squal)) {
      g_flowCnt = g_flowCnt + 1u;
      int64_t now_us = esp_timer_get_time();
      float dt_flow = (float)(now_us - last_flow_us) * 1e-6f;
      last_flow_us = now_us;
      // Verified from blackbox (px=-0.37 when pitching -12 deg fwd, py=-0.26 when rolling +10.8 deg right): negate both (-dy, -dx)!
      g_ekf.updateFlow(-dy, -dx, dt_flow, g_lastGx, g_lastGy, (float)squal / 120.0f);
    }
    if ((tick % 2) == 0) {
      float z_m = 0;
      if (g_hw.readTof(z_m)) { g_tofCnt = g_tofCnt + 1u; g_ekf.updateTof(z_m); }
    }
    if ((tick % 10) == 0) {
      g_ekf.voltageFeedforward(0.0f, g_hw.readVbat());
    }
    tick++;
    xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10)); // Exact 100.0 Hz Flow / 50.0 Hz ToF!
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
    if ((tick % 50) == 0) { g_mav.sendHeartbeat(g_armed); g_mavCnt = g_mavCnt + 1u; }
    if ((tick % 2) == 0)  { g_mav.sendAttitude(ms, g_ekf.s); g_mavCnt = g_mavCnt + 1u; }
    if ((tick % 5) == 0)  { g_mav.sendLocalPosNed(ms, g_ekf.s); g_mavCnt = g_mavCnt + 1u; }
    int64_t now_r = esp_timer_get_time();
    if (now_r - t_rate >= 1000000LL) {
      float dt_s = (float)(now_r - t_rate) * 1e-6f;
      uint32_t ni = g_imuCnt, nf = g_flowCnt, nt = g_tofCnt, nm = g_mavCnt;
      g_imuHz = (float)(ni - c_imu) / dt_s; c_imu = ni;
      g_flowHz = (float)(nf - c_flw) / dt_s; c_flw = nf;
      g_tofHz = (float)(nt - c_tof) / dt_s; c_tof = nt;
      g_mavHz = (float)(nm - c_mav) / dt_s; c_mav = nm;
      t_rate = now_r;
    }
    tick++;
    xTaskDelayUntil(&mav_wake, pdMS_TO_TICKS(20)); // Exact 50.0 Hz loop!
  }
}

static volatile bool g_camOk = false;
static volatile int g_camErr = 0;
static volatile uint32_t g_camFrames = 0;
static volatile float g_camFps = 0.0f;
static volatile float g_visEnergy = 0.0f;
static volatile float g_visDx = 0.0f, g_visDy = 0.0f, g_visConf = 0.0f, g_visMs = 0.0f;
static volatile uint32_t g_visEdges = 0;

static uint8_t g_grayLatest[160 * 120];

static void init_camera_core0() {
  camera_config_t c = {};
  c.pin_pwdn = -1; c.pin_reset = -1;
  c.pin_xclk = 11;
  c.pin_sccb_sda = 40; c.pin_sccb_scl = 41;
  c.sccb_i2c_port = 0; // I2C0 (pins 40/41) -> I2C1 stays 100% dedicated to QMI8658A IMU!
  c.pin_d7 = 10; c.pin_d6 = 12; c.pin_d5 = 13; c.pin_d4 = 21;
  c.pin_d3 = 48; c.pin_d2 = 39; c.pin_d1 = 38; c.pin_d0 = 47;
  c.pin_vsync = 3; c.pin_href = 9; c.pin_pclk = 14;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_GRAYSCALE; // Raw 160x120 8-bit grayscale for TRUE onboard ESP32-S3 vision!
  c.frame_size = FRAMESIZE_QQVGA;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_DRAM; // 38 KB in Internal SRAM -> ZERO PSRAM/Flash contention!
  c.grab_mode = CAMERA_GRAB_LATEST;
  esp_err_t cerr = esp_camera_init(&c);
  g_camErr = (int)cerr;
  g_camOk = (cerr == ESP_OK);
}

// Core 0: TRUE Onboard 20.0 Hz Sobel Edge Extraction + 2D SAD Block-Matching Visual Localization!
static void vision_task(void* arg) {
  TickType_t wake = xTaskGetTickCount();
  int64_t t_fps = esp_timer_get_time();
  uint32_t f_cnt = 0;
  while (true) {
    if (g_camOk) {
      camera_fb_t* fb = esp_camera_fb_get();
      if (fb && fb->len >= 160 * 120) {
        int64_t tv0 = esp_timer_get_time();
        memcpy(g_grayLatest, fb->buf, 160 * 120);
        esp_camera_fb_return(fb);

        g_vio.processFrame(g_grayLatest, g_ekf.s.px, g_ekf.s.py, g_ekf.s.pz, g_yawDeg, g_armed);
        g_ekf.updateVio(g_vio.visDx, g_vio.visDy, g_vio.visConf);
        g_visDx = g_vio.visDx;
        g_visDy = g_vio.visDy;
        g_visConf = g_vio.visConf;
        g_visEdges = g_vio.visEdges;
        g_visMs = (float)(esp_timer_get_time() - tv0) * 0.001f;
        g_camFrames = g_camFrames + 1u;
        // Heartbeat LED blink: 2Hz steady when disarmed, 5Hz fast when armed!
        uint32_t blinkDiv = g_armed ? 2u : 5u;
        gpio_set_level((gpio_num_t)r7i::PIN_LED, ((g_camFrames / blinkDiv) & 1u) ? 1 : 0);
        // True 20.0 Hz SINGLE-PACKET UDP video push: 64x44 4-bit = 1408B = 1 UDP pkt/frame (zero fragmentation!)
        int64_t now = esp_timer_get_time();
        if (g_udpVidSock >= 0 && now < g_udpVidUntilUs) {
          uint16_t fid = (uint16_t)(g_udpFrameId + 1u);
          g_udpFrameId = fid;
          static uint8_t pkt[1416];
          pkt[0] = 0x52; pkt[1] = 0x37; // 'R','7'
          pkt[2] = (uint8_t)(fid & 0xFF); pkt[3] = (uint8_t)(fid >> 8);
          pkt[4] = 0; pkt[5] = 1; pkt[6] = 64; pkt[7] = 44; // 1 pkt/frame, 64x44 4-bit
          uint8_t* out = pkt + 8;
          for (int y = 0; y < 44; ++y) {
            int sy = (y * 120) / 44;
            const uint8_t* row = g_grayLatest + sy * 160;
            for (int x = 0; x < 32; ++x) {
              uint8_t p0 = row[(x * 2 * 160) / 64] >> 4;
              uint8_t p1 = row[((x * 2 + 1) * 160) / 64] >> 4;
              out[y * 32 + x] = (uint8_t)((p0 << 4) | (p1 & 0x0F));
            }
          }
          sendto(g_udpVidSock, pkt, sizeof(pkt), 0, (struct sockaddr*)&g_udpVidPeer, sizeof(g_udpVidPeer));
        }
        f_cnt++;
        if (now - t_fps >= 1000000LL) {
          g_camFps = (float)f_cnt * 1000000.0f / (float)(now - t_fps);
          f_cnt = 0;
          t_fps = now;
        }
      } else if (fb) {
        esp_camera_fb_return(fb);
      }
    }
    xTaskDelayUntil(&wake, pdMS_TO_TICKS(50)); // Exact 20.0 Hz onboard vision!
  }
}

static esp_err_t vis_raw_handler(httpd_req_t* req) {
  int fd = httpd_req_to_sockfd(req);
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_type(req, "application/octet-stream");
  httpd_resp_send_chunk(req, (const char*)g_grayLatest, sizeof(g_grayLatest));
  httpd_resp_send_chunk(req, (const char*)g_vio.curEdge(), OnboardVio::N);
  return httpd_resp_send_chunk(req, nullptr, 0);
}

static esp_err_t cam_stream_handler(httpd_req_t* req) {
  return vis_raw_handler(req);
}

static esp_err_t cam_jpg_handler(httpd_req_t* req) {
  if (!g_camOk) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "cam off");
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "fb fail");
  g_camFrames = g_camFrames + 1u;
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t res = httpd_resp_send(req, (const char*)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

// Built-in Web Debug Console at http://<ip>/ (zero external deps, Core 0)
static const char INDEX_HTML[] = R"HTML(<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>R7i 机载实时监控 HUD</title>
<style>body{margin:0;background:#0b1120;color:#e2e8f0;font-family:system-ui,sans-serif;padding:12px}h1{font-size:17px;margin:0 0 10px;color:#38bdf8}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:8px;margin-bottom:10px}.card{background:#131c31;border:1px solid #263450;border-radius:8px;padding:9px}.lbl{font-size:11px;color:#94a3b8}.val{font-size:16px;font-weight:700;margin-top:3px}canvas{width:100%;background:#070b14;border:1px solid #263450;border-radius:8px;display:block}button{background:#1e293b;color:#e2e8f0;border:1px solid #334155;border-radius:7px;padding:7px 12px;font-size:13px;font-weight:600;cursor:pointer;margin:0 6px 6px 0}button.on{background:#0284c7;border-color:#38bdf8;color:#fff}button.stop{background:#dc2626;border-color:#f87171;color:#fff}</style></head>
<body><h1>R7i 机载实时监控 HUD (ESP-IDF 6.1.1)</h1>
<div class="grid">
  <div class="card"><div class="lbl">IMU / 执行最大耗时</div><div class="val" id="ex" style="color:#38bdf8">-</div></div>
  <div class="card"><div class="lbl">视觉帧率 / 置信度</div><div class="val" id="camstat" style="color:#a855f7">-</div></div>
  <div class="card"><div class="lbl">姿态 Roll / Pitch / Yaw</div><div class="val" id="att">-</div></div>
  <div class="card"><div class="lbl">位置 X / Y / 高度</div><div class="val" id="pos">-</div></div>
  <div class="card"><div class="lbl">Wi-Fi 信道 / 功率 / STA</div><div class="val" id="wf" style="color:#22c55e">-</div></div>
  <div class="card"><div class="lbl">电池 / 外设</div><div class="val" id="vb">-</div></div>
</div>
<div style="margin-bottom:8px;display:flex;flex-wrap:wrap;align-items:center;gap:6px">
  <button class="stop" onclick="stopAll()">急停上锁</button>
  <button id="armBtn" onclick="toggleArm()" style="background:#b45309;border-color:#f59e0b;color:#fff">解锁电机</button>
  <span style="font-size:13px;color:#f59e0b;font-weight:700">油门 <b id="tv">0</b>%</span>
  <input id="ts" type="range" min="0" max="100" value="0" style="width:160px;accent-color:#f59e0b" oninput="setThr(this.value)">
  <button id="m0" onclick="setM(0)">悬停</button>
  <button id="m1" onclick="setM(1)">避障</button>
  <button id="m2" onclick="setM(2)">跟踪</button>
  <button onclick="fetch('/api/resetstats',{method:'POST'});trail.length=0;">重置</button>
  <button onclick="location.href='/api/bb'">黑匣子CSV</button>
</div>
<div style="display:grid;grid-template-columns:320px 1fr 220px;gap:10px;align-items:start">
  <canvas id="cam" width="320" height="240" style="height:240px"></canvas>
  <canvas id="cv" style="height:240px"></canvas>
  <canvas id="traj" style="height:240px"></canvas>
</div>
<script>
const hist=[],trail=[];let st={obsSteer:0,tgtX:0,tgtY:0,visMode:0};
const cv=document.getElementById('cv'),tr=document.getElementById('traj'),cam=document.getElementById('cam'),cc=cam.getContext('2d');
const off=document.createElement('canvas');off.width=160;off.height=120;const oc=off.getContext('2d'),img=oc.createImageData(160,120);
function setM(m){fetch('/api/mode?m='+m,{method:'POST'});}
let curThr=0;
function stopAll(){curThr=0;document.getElementById('ts').value=0;document.getElementById('tv').textContent='0';fetch('/api/stop',{method:'POST'});}
function toggleArm(){if(st.arm){stopAll();return;}if(confirm('确认周围安全、手已远离桨叶并解锁电机？')){curThr=0;document.getElementById('ts').value=0;document.getElementById('tv').textContent='0';fetch('/api/arm?on=1',{method:'POST'});}}
function setThr(v){curThr=+v;document.getElementById('tv').textContent=v;if(st.arm)fetch('/api/stick?thr='+Math.round(curThr*10),{method:'POST'});}
function draw(){const w=cv.clientWidth||360,h=240;cv.width=w;cv.height=h;const c=cv.getContext('2d');c.clearRect(0,0,w,h);
c.strokeStyle='#22c55e55';c.beginPath();c.moveTo(0,h*0.44);c.lineTo(w,h*0.44);c.stroke();
c.strokeStyle='#38bdf8';c.lineWidth=2;c.beginPath();
hist.forEach((v,i)=>{const x=i*(w/120),y=h-Math.min(h-4,Math.max(4,(v/2000)*h));if(!i)c.moveTo(x,y);else c.lineTo(x,y);});c.stroke();
c.fillStyle='#94a3b8';c.font='12px monospace';c.fillText('Core1 execUs (线=1116us)',8,16);
const tw=tr.clientWidth||220,th=240;tr.width=tw;tr.height=th;const g=tr.getContext('2d');g.clearRect(0,0,tw,th);
g.strokeStyle='#334155';g.beginPath();g.moveTo(tw/2,0);g.lineTo(tw/2,th);g.moveTo(0,th/2);g.lineTo(tw,th/2);g.stroke();
g.strokeStyle='#22c55e';g.lineWidth=2;g.beginPath();
trail.forEach((p,i)=>{const x=tw/2+p[0]*80,y=th/2-p[1]*80;if(!i)g.moveTo(x,y);else g.lineTo(x,y);});g.stroke();
if(trail.length){const l=trail[trail.length-1];g.fillStyle='#f59e0b';g.beginPath();g.arc(tw/2+l[0]*80,th/2-l[1]*80,4,0,6.28);g.fill();}
g.fillStyle='#94a3b8';g.font='12px monospace';g.fillText('2D 融合轨迹 (±1m)',8,16);}
async function poll(){try{const r=await fetch('/api/state');const d=await r.json();st=d;
document.getElementById('ex').textContent=d.imuHz+'Hz / '+d.execMaxUs+'us';
document.getElementById('camstat').textContent=d.camFps+'fps / '+d.visConf+'%';
document.getElementById('att').textContent=d.roll+' / '+d.pitch+' / '+d.yaw+'°';
document.getElementById('pos').textContent=d.px+' / '+d.py+' / '+d.altEst+'mm';
document.getElementById('wf').textContent='CH'+d.apCh+' / '+(d.txPwr*0.25)+'dBm '+(d.staIp||'AP');
document.getElementById('vb').textContent=(d.vb/1000).toFixed(2)+'V (I'+d.imu+'C'+d.camOk+'F'+d.flowOk+'T'+d.tofOk+')';
for(let i=0;i<3;i++)document.getElementById('m'+i).className=(d.visMode===i)?'on':'';
const ab=document.getElementById('armBtn');ab.textContent=d.arm?'已解锁(点此上锁)':'解锁电机';ab.style.background=d.arm?'#15803d':'#b45309';
if(d.arm)fetch('/api/stick?thr='+Math.round(curThr*10),{method:'POST'});
hist.push(d.execUs);if(hist.length>120)hist.shift();trail.push([d.px,d.py]);if(trail.length>200)trail.shift();draw();}catch(e){}}
async function pullCam(){try{const r=await fetch('http://'+location.hostname+':81/stream');const b=new Uint8Array(await r.arrayBuffer());
if(b.length>=19200){const p=img.data;for(let i=0,j=0;i<19200;i++,j+=4){const v=b[i];p[j]=v;p[j+1]=v;p[j+2]=v;p[j+3]=255;}
oc.putImageData(img,0,0);cc.drawImage(off,0,0,320,240);
const tx=160+st.tgtX*160,ty=120+st.tgtY*120;cc.strokeStyle='#22c55e';cc.lineWidth=2;
cc.beginPath();cc.moveTo(tx-10,ty);cc.lineTo(tx+10,ty);cc.moveTo(tx,ty-10);cc.lineTo(tx,ty+10);cc.stroke();
cc.strokeStyle='#38bdf8';cc.lineWidth=3;cc.beginPath();cc.moveTo(160,215);cc.lineTo(160+st.obsSteer*90,215);cc.stroke();
}}catch(e){}setTimeout(pullCam,60);}
setInterval(poll,150);poll();pullCam();
</script></body></html>)HTML";

static esp_err_t index_get_handler(httpd_req_t* req) {
  int fd = httpd_req_to_sockfd(req);
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  const char* p = INDEX_HTML;
  size_t rem = strlen(INDEX_HTML);
  while (rem > 0) {
    size_t chunk = rem > 1024 ? 1024 : rem;
    if (httpd_resp_send_chunk(req, p, chunk) != ESP_OK) return ESP_FAIL;
    p += chunk;
    rem -= chunk;
  }
  return httpd_resp_send_chunk(req, nullptr, 0);
}

static esp_err_t resetstats_post_handler(httpd_req_t* req) {
  g_dtMaxUs = 0; g_dtMinUs = 999999; g_execMaxUs = 0; g_lateCnt = 0;
  return httpd_resp_sendstr(req, "{\"ok\":1}");
}

static esp_err_t state_get_handler(httpd_req_t* req) {
  int fd = httpd_req_to_sockfd(req);
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  char buf[768];
  int n = snprintf(buf, sizeof(buf),
    "{\"ver\":\"r7i-espidf-6.1.1-hud-rf\",\"hz\":%d,\"imuSpi\":%d,\"spiWho\":%u,\"spiDiag\":[%u,%u,%u,%u],\"drdyIrq\":%lu,\"minUs\":%lu,\"maxUs\":%lu,"
    "\"execUs\":%lu,\"execMaxUs\":%lu,\"imuHz\":%.1f,\"flowHz\":%.1f,\"tofHz\":%.1f,\"mavHz\":%.1f,"
    "\"camOk\":%d,\"camErr\":%d,\"camFrames\":%lu,\"camFps\":%.1f,\"visDx\":%.2f,\"visDy\":%.2f,\"visConf\":%.1f,\"visMs\":%.2f,\"visEdges\":%lu,\"kf\":%d,\"obsSteer\":%.2f,\"tgtX\":%.2f,\"tgtY\":%.2f,\"visMode\":%u,"
    "\"apCh\":%u,\"chScore\":%d,\"txPwr\":%d,\"staIp\":\"%s\","
    "\"imu\":%d,\"flowOk\":%d,\"tofOk\":%d,\"vb\":%u,\"arm\":%d,\"thr\":%lu,"
    "\"altEst\":%d,\"px\":%.2f,\"py\":%.2f,\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,\"fdx\":%d,\"fdy\":%d,\"fq\":%u,\"rpm\":[0,0,0,0]}",
    g_hw.imu_is_spi ? 1000 : 448, g_hw.imu_is_spi ? 1 : 0, (unsigned)g_hw.spi_who_dbg,
    (unsigned)g_hw.spi_diag[0], (unsigned)g_hw.spi_diag[1], (unsigned)g_hw.spi_diag[2], (unsigned)g_hw.spi_diag[3], (unsigned long)g_drdyIrqCnt,
    (unsigned long)(g_dtMinUs == 999999 ? 0 : g_dtMinUs), (unsigned long)g_dtMaxUs,
    (unsigned long)g_execUs, (unsigned long)g_execMaxUs,
    (double)g_imuHz, (double)g_flowHz, (double)g_tofHz, (double)g_mavHz,
    g_camOk ? 1 : 0, (int)g_camErr, (unsigned long)g_camFrames, (double)g_camFps, (double)g_visDx, (double)g_visDy, (double)g_visConf, (double)g_visMs, (unsigned long)g_visEdges, g_vio.kfCount, (double)g_vio.obsSteer, (double)g_vio.tgtX, (double)g_vio.tgtY, (unsigned)g_visMode,
    (unsigned)g_apCh, (int)g_chBestScore, (int)g_txPwrQ, g_staIp,
    g_hw.imu_ok ? 1 : 0, g_hw.flow_ok ? 1 : 0, g_hw.tof_ok ? 1 : 0,
    (unsigned)(g_ekf.s.vbat_filt * 1000.0f), g_armed ? 1 : 0, (unsigned long)g_thrCmd,
    (int)(g_ekf.s.pz * 1000.0f), (double)g_ekf.s.px, (double)g_ekf.s.py,
    (double)(g_ekf.s.roll * 57.2958f), (double)(g_ekf.s.pitch * 57.2958f), (double)g_yawDeg,
    (int)g_hw.last_flow_dx, (int)g_hw.last_flow_dy, (unsigned)g_hw.last_flow_q);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, n);
}

static esp_err_t bb_get_handler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/csv");
  const char* hdr = "ms,dtUs,execUs,px,py,altEst,roll,pitch,vb,thr\n";
  httpd_resp_send_chunk(req, hdr, strlen(hdr));
  int cnt = g_bbCount;
  int start = (g_bbHead - cnt + BB_CAP) % BB_CAP;
  char line[112];
  for (int i = 0; i < cnt; ++i) {
    const BbSample& s = g_bb[(start + i) % BB_CAP];
    int n = snprintf(line, sizeof(line), "%lu,%u,%u,%d,%d,%d,%.1f,%.1f,%u,%u\n",
      (unsigned long)s.ms, (unsigned)s.dtUs, (unsigned)s.execUs, (int)s.pxMm, (int)s.pyMm, (int)s.altMm,
      (double)s.roll10 * 0.1, (double)s.pitch10 * 0.1, (unsigned)s.vbMv, (unsigned)s.thr);
    httpd_resp_send_chunk(req, line, n);
  }
  return httpd_resp_send_chunk(req, nullptr, 0);
}

static volatile uint32_t g_cmdSeq = 0;

static esp_err_t arm_post_handler(httpd_req_t* req) {
  char q[64] = {}, v[16] = {};
  bool wantArm = false;
  uint32_t seq = 0;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    if (httpd_query_key_value(q, "on", v, sizeof(v)) == ESP_OK) wantArm = (atoi(v) != 0);
    if (httpd_query_key_value(q, "seq", v, sizeof(v)) == ESP_OK) seq = (uint32_t)strtoul(v, nullptr, 10);
  }
  if (wantArm && seq > 0 && seq <= g_cmdSeq) {
    httpd_resp_set_status(req, "409 Conflict");
    return httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"stale_seq\"}");
  }
  if (seq > g_cmdSeq) g_cmdSeq = seq;
  g_thrCmd = 0;
  if (wantArm) {
    g_ekf.s.px = 0; g_ekf.s.py = 0;
    g_dtMaxUs = 0; g_dtMinUs = 999999; g_execMaxUs = 0; g_lateCnt = 0;
    g_lastCmdMs = (uint32_t)(esp_timer_get_time() / 1000ULL);
    g_armed = true;
  } else {
    g_armed = false;
  }
  return httpd_resp_sendstr(req, "{\"ok\":1}");
}

static esp_err_t stick_post_handler(httpd_req_t* req) {
  if (!g_armed) {
    g_thrCmd = 0;
    return httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"disarmed\"}");
  }
  char q[64] = {};
  httpd_req_get_url_query_str(req, q, sizeof(q));
  char val[16] = {};
  if (httpd_query_key_value(q, "thr", val, sizeof(val)) == ESP_OK) {
    int v = atoi(val);
    g_thrCmd = (uint32_t)(v < 0 ? 0 : (v > 1000 ? 1000 : v));
    g_lastCmdMs = (uint32_t)(esp_timer_get_time() / 1000ULL);
  }
  return httpd_resp_sendstr(req, "{\"ok\":1}");
}

static esp_err_t stop_post_handler(httpd_req_t* req) {
  char q[64] = {}, v[16] = {};
  uint32_t seq = 0;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
      httpd_query_key_value(q, "seq", v, sizeof(v)) == ESP_OK) {
    seq = (uint32_t)strtoul(v, nullptr, 10);
  }
  g_armed = false;
  g_thrCmd = 0;
  g_rollCmd = 0.0f;
  g_pitchCmd = 0.0f;
  g_hoverMode = 0;
  g_lastCmdMs = 0;
  if (seq > g_cmdSeq) g_cmdSeq = seq;
  else if (seq == 0) g_cmdSeq = g_cmdSeq + 1;
  return httpd_resp_sendstr(req, "{\"ok\":1}");
}

static esp_err_t cs_post_handler(httpd_req_t* req) {
  char q[32] = {};
  httpd_req_get_url_query_str(req, q, sizeof(q));
  if (strstr(q, "probe=1")) {
    // Run 3-wire SPI bit-bang diagnostics across modes & CTRL1 values
    gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_CS);
    gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_SCK);
    gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_SDIO);
    gpio_set_direction((gpio_num_t)r7i::PIN_IMU_CS, GPIO_MODE_OUTPUT);
    gpio_set_direction((gpio_num_t)r7i::PIN_IMU_SCK, GPIO_MODE_OUTPUT);
    gpio_set_direction((gpio_num_t)r7i::PIN_IMU_SDIO, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 1);
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_SCK, 1);
    auto wr = [&](uint8_t b) {
      gpio_set_direction((gpio_num_t)r7i::PIN_IMU_SDIO, GPIO_MODE_OUTPUT);
      for (int i = 7; i >= 0; --i) {
        gpio_set_level((gpio_num_t)r7i::PIN_IMU_SCK, 0);
        gpio_set_level((gpio_num_t)r7i::PIN_IMU_SDIO, (b >> i) & 1);
        esp_rom_delay_us(10);
        gpio_set_level((gpio_num_t)r7i::PIN_IMU_SCK, 1);
        esp_rom_delay_us(10);
      }
    };
    auto rd = [&]() -> uint8_t {
      gpio_set_direction((gpio_num_t)r7i::PIN_IMU_SDIO, GPIO_MODE_INPUT);
      uint8_t v = 0;
      for (int i = 7; i >= 0; --i) {
        gpio_set_level((gpio_num_t)r7i::PIN_IMU_SCK, 0);
        esp_rom_delay_us(10);
        gpio_set_level((gpio_num_t)r7i::PIN_IMU_SCK, 1);
        esp_rom_delay_us(5);
        if (gpio_get_level((gpio_num_t)r7i::PIN_IMU_SDIO)) v |= (1u << i);
        esp_rom_delay_us(5);
      }
      return v;
    };
    // Write CTRL1(0x02)=0xC0, read WHO(0x00), REV(0x01), CTRL1(0x02)
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 0); esp_rom_delay_us(10);
    wr(0x02); wr(0xC0);
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 1); esp_rom_delay_us(50);

    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 0); esp_rom_delay_us(10);
    wr(0x80); uint8_t w0 = rd();
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 1); esp_rom_delay_us(50);

    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 0); esp_rom_delay_us(10);
    wr(0x81); uint8_t w1 = rd();
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 1); esp_rom_delay_us(50);

    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 0); esp_rom_delay_us(10);
    wr(0x82); uint8_t w2 = rd();
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 1);

    char out[96];
    snprintf(out, sizeof(out), "{\"w0\":%u,\"w1\":%u,\"w2\":%u}", w0, w1, w2);
    return httpd_resp_sendstr(req, out);
  }
  int low = (strstr(q, "low=1") != nullptr) ? 1 : 0;
  gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_CS);
  gpio_set_direction((gpio_num_t)r7i::PIN_IMU_CS, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, low ? 0 : 1);
  return httpd_resp_sendstr(req, low ? "{\"ok\":1,\"cs\":0}" : "{\"ok\":1,\"cs\":1}");
}

static esp_err_t sleep_post_handler(httpd_req_t* req) {
  g_armed = false;
  g_thrCmd = 0;
  httpd_resp_sendstr(req, "{\"ok\":1,\"mode\":\"deep_sleep\"}");
  vTaskDelay(pdMS_TO_TICKS(150));
  gpio_set_level((gpio_num_t)r7i::PIN_LED, 0);
  gpio_set_level((gpio_num_t)r7i::PIN_IMU_PWR, 0);
  esp_wifi_stop();
  esp_deep_sleep_start(); // Ultra-low-power deep sleep (~20 uA) until power-cycle/reset!
  return ESP_OK;
}

static esp_err_t ota_post_handler(httpd_req_t* req) {
  if (g_armed) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "disarm first");
  const esp_partition_t* part = esp_ota_get_next_update_partition(nullptr);
  if (!part) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no ota part");
  esp_ota_handle_t h = 0;
  if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK) {
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "ota begin fail");
  }
  static char buf[2048];
  int rem = req->content_len;
  while (rem > 0) {
    int r = httpd_req_recv(req, buf, rem > (int)sizeof(buf) ? (int)sizeof(buf) : rem);
    if (r <= 0) { esp_ota_abort(h); return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "recv fail"); }
    if (esp_ota_write(h, buf, r) != ESP_OK) { esp_ota_abort(h); return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "write fail"); }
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

static esp_err_t esc_mute_get_handler(httpd_req_t* req) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_type(req, "application/json");
  if (g_armed) {
    httpd_resp_send(req, "{\"ok\":0,\"err\":\"armed\"}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
  }
  char q[64] = {0};
  bool dry = true;
  int beaconVal = 0;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    char v[16] = {0};
    if (httpd_query_key_value(q, "dry", v, sizeof(v)) == ESP_OK) dry = (atoi(v) != 0);
    if (httpd_query_key_value(q, "beacon", v, sizeof(v)) == ESP_OK) beaconVal = atoi(v);
  }
  g_dshotHold = true;
  vTaskDelay(pdMS_TO_TICKS(10));
  g_dshot.deinit();
  char resp[768];
  esc1w::runMuteAll(dry, beaconVal, resp, sizeof(resp));
  g_dshot.init();
  g_dshotHold = false;
  httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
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
    if (scores[ch] < bestS) { bestS = scores[ch]; best = ch; }
  }
  g_chBestScore = bestS;
  return best;
}

static esp_err_t mode_post_handler(httpd_req_t* req) {
  char q[32] = {}, v[8] = {};
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
      httpd_query_key_value(q, "m", v, sizeof(v)) == ESP_OK) {
    int m = atoi(v);
    if (m >= 0 && m <= 2) g_visMode = (uint8_t)m;
  }
  char out[48];
  snprintf(out, sizeof(out), "{\"ok\":1,\"visMode\":%u}", (unsigned)g_visMode);
  return httpd_resp_sendstr(req, out);
}

static esp_err_t txpwr_post_handler(httpd_req_t* req) {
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
  snprintf(out, sizeof(out),
    "{\"ok\":1,\"aps\":%d,\"bestCh\":%u,\"apCh\":%u,\"scores\":[%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d]}",
    apCnt, (unsigned)best, (unsigned)g_apCh,
    scores[1], scores[2], scores[3], scores[4], scores[5], scores[6], scores[7],
    scores[8], scores[9], scores[10], scores[11], scores[12], scores[13]);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(req, out);
}

static esp_err_t wifi_post_handler(httpd_req_t* req) {
  char body[160] = {};
  int r = httpd_req_recv(req, body, sizeof(body) - 1);
  if (r <= 0) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty");
  body[r] = '\0';
  char ssid[36] = {}, pass[68] = {};
  httpd_query_key_value(body, "ssid", ssid, sizeof(ssid));
  httpd_query_key_value(body, "pass", pass, sizeof(pass));
  if (ssid[0] == '\0') {
    esp_wifi_disconnect();
    g_staIp[0] = '\0';
    return httpd_resp_sendstr(req, "{\"ok\":1,\"sta\":\"disconnected\"}");
  }
  wifi_config_t sta_cfg = {};
  snprintf((char*)sta_cfg.sta.ssid, sizeof(sta_cfg.sta.ssid), "%s", ssid);
  snprintf((char*)sta_cfg.sta.password, sizeof(sta_cfg.sta.password), "%s", pass);
  esp_wifi_disconnect();
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
  esp_wifi_connect();
  return httpd_resp_sendstr(req, "{\"ok\":1,\"sta\":\"connecting\"}");
}

static void start_http_server() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.core_id = 0;
  cfg.stack_size = 8192;
  cfg.max_uri_handlers = 18;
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
    httpd_uri_t u4 = {"/api/stick", HTTP_POST, stick_post_handler, nullptr};
    httpd_uri_t u5 = {"/api/stop", HTTP_POST, stop_post_handler, nullptr};
    httpd_uri_t u6 = {"/api/ota", HTTP_POST, ota_post_handler, nullptr};
    httpd_uri_t u7 = {"/api/resetstats", HTTP_POST, resetstats_post_handler, nullptr};
    httpd_uri_t u8 = {"/api/cam/jpg", HTTP_GET, cam_jpg_handler, nullptr};
    httpd_uri_t u9 = {"/api/sleep", HTTP_POST, sleep_post_handler, nullptr};
    httpd_uri_t u10 = {"/api/cs", HTTP_GET, cs_post_handler, nullptr};
    httpd_uri_t u11 = {"/api/esc/1w_mute", HTTP_GET, esc_mute_get_handler, nullptr};
    httpd_uri_t u12 = {"/api/mode", HTTP_POST, mode_post_handler, nullptr};
    httpd_uri_t u13 = {"/api/txpwr", HTTP_POST, txpwr_post_handler, nullptr};
    httpd_uri_t u14 = {"/api/scan", HTTP_GET, scan_get_handler, nullptr};
    httpd_uri_t u15 = {"/api/wifi", HTTP_POST, wifi_post_handler, nullptr};
    httpd_register_uri_handler(srv, &u0);
    httpd_register_uri_handler(srv, &u1);
    httpd_register_uri_handler(srv, &u2);
    httpd_register_uri_handler(srv, &u3);
    httpd_register_uri_handler(srv, &u4);
    httpd_register_uri_handler(srv, &u5);
    httpd_register_uri_handler(srv, &u6);
    httpd_register_uri_handler(srv, &u7);
    httpd_register_uri_handler(srv, &u8);
    httpd_register_uri_handler(srv, &u9);
    httpd_register_uri_handler(srv, &u10);
    httpd_register_uri_handler(srv, &u11);
    httpd_register_uri_handler(srv, &u12);
    httpd_register_uri_handler(srv, &u13);
    httpd_register_uri_handler(srv, &u14);
    httpd_register_uri_handler(srv, &u15);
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
    uint8_t primary = g_apCh; wifi_second_chan_t second;
    if (esp_wifi_get_channel(&primary, &second) == ESP_OK) g_apCh = primary;
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
    g_staIp[0] = '\0';
  }
}

static void init_wifi_ap_low_latency() {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_ap();
  g_staNetif = esp_netif_create_default_wifi_sta();
  ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_ip_event_handler, nullptr));
  ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, &wifi_ip_event_handler, nullptr));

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
  ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20));
  ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  esp_wifi_set_max_tx_power(g_txPwrQ);

  // Auto-scan 2.4GHz channels 1-13 and pick the cleanest channel on boot!
  int scores[14], apCnt = 0;
  uint8_t bestCh = scan_best_channel(scores, &apCnt);
  if (bestCh >= 1 && bestCh <= 13) {
    ap_cfg.ap.channel = bestCh;
    esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
    g_apCh = bestCh;
  }
}

// Core 0: Ultra-low-latency UDP RC/Telemetry (port 14551) + UDP Video Subscriber (port 14552)
static void udp_fast_task(void* arg) {
  int s_rc = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
  int s_vid = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
  struct sockaddr_in a1 = {}, a2 = {};
  a1.sin_family = AF_INET; a1.sin_port = htons(14551); a1.sin_addr.s_addr = htonl(INADDR_ANY);
  a2.sin_family = AF_INET; a2.sin_port = htons(14552); a2.sin_addr.s_addr = htonl(INADDR_ANY);
  bind(s_rc, (struct sockaddr*)&a1, sizeof(a1));
  bind(s_vid, (struct sockaddr*)&a2, sizeof(a2));
  g_udpVidSock = s_vid;

  struct timeval tv = {0, 20000};
  setsockopt(s_rc, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  setsockopt(s_vid, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  char rx[64], tx[280];
  while (true) {
    struct sockaddr_in peer = {};
    socklen_t plen = sizeof(peer);
    int n = recvfrom(s_rc, rx, sizeof(rx) - 1, 0, (struct sockaddr*)&peer, &plen);
    if (n > 0) {
      rx[n] = '\0';
      if (strncmp(rx, "STOP", 4) == 0) {
        g_armed = false;
        g_thrCmd = 0;
        g_rollCmd = 0.0f;
        g_pitchCmd = 0.0f;
        g_yawCmd = 0.0f;
        g_altSpM = 0.45f;
        g_hoverMode = 0;
        g_lastCmdMs = 0;
        if (rx[4] == '=') {
          uint32_t seq = (uint32_t)strtoul(rx + 5, nullptr, 10);
          if (seq > g_cmdSeq) g_cmdSeq = seq;
        } else {
          g_cmdSeq = g_cmdSeq + 1;
        }
      } else if (strncmp(rx, "ARM=", 4) == 0) {
        bool want = (rx[4] == '1');
        g_armed = want;
        if (!want) { g_thrCmd = 0; g_hoverMode = 0; }
        g_lastCmdMs = (uint32_t)(esp_timer_get_time() / 1000ULL);
      } else if (strncmp(rx, "REBOOT", 6) == 0 && !g_armed) {
        esp_restart();
      } else if (strncmp(rx, "THR=", 4) == 0) {
        if (g_armed) {
          char* p = rx + 4;
          int v = (int)strtol(p, &p, 10);
          int r_mr = (*p == ',') ? (int)strtol(p + 1, &p, 10) : 0;
          int p_mr = (*p == ',') ? (int)strtol(p + 1, &p, 10) : 0;
          int hov  = (*p == ',') ? (int)strtol(p + 1, &p, 10) : 0;
          int y_mr = (*p == ',') ? (int)strtol(p + 1, &p, 10) : 0;
          int a_cm = (*p == ',') ? (int)strtol(p + 1, &p, 10) : 45;
          g_thrCmd = (uint32_t)(v < 0 ? 0 : (v > 1000 ? 1000 : v));
          g_rollCmd = (float)r_mr * 0.001f;
          g_pitchCmd = (float)p_mr * 0.001f;
          g_yawCmd = (float)y_mr * 0.001f;
          if (a_cm < 15) a_cm = 15;
          if (a_cm > 150) a_cm = 150;
          g_altSpM = (float)a_cm * 0.01f;
          g_hoverMode = (hov == 2) ? 2 : (hov != 0 ? 1 : 0);
          g_lastCmdMs = (uint32_t)(esp_timer_get_time() / 1000ULL);
        } else {
          g_thrCmd = 0;
          g_rollCmd = 0.0f;
          g_pitchCmd = 0.0f;
          g_yawCmd = 0.0f;
          g_hoverMode = 0;
        }
      }
      int m = snprintf(tx, sizeof(tx),
        "{\"imuHz\":%.1f,\"exMax\":%lu,\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,\"vb\":%u,\"altEst\":%d,\"obs\":%.2f,\"tx\":%.2f,\"ty\":%.2f,\"arm\":%d,\"thr\":%lu,\"seq\":%lu,\"m\":[%d,%d,%d,%d]}",
        (double)g_imuHz, (unsigned long)g_execMaxUs,
        (double)(g_ekf.s.roll * 57.2958f), (double)(g_ekf.s.pitch * 57.2958f), (double)g_yawDeg,
        (unsigned)(g_ekf.s.vbat_filt * 1000.0f), (int)(g_ekf.s.pz * 1000.0f), (double)g_vio.obsSteer, (double)g_vio.tgtX, (double)g_vio.tgtY,
        g_armed ? 1 : 0, (unsigned long)g_thrCmd, (unsigned long)g_cmdSeq,
        (int)g_lastMotors[0], (int)g_lastMotors[1], (int)g_lastMotors[2], (int)g_lastMotors[3]);
      sendto(s_rc, tx, m, 0, (struct sockaddr*)&peer, plen);
    }
    plen = sizeof(peer);
    n = recvfrom(s_vid, rx, sizeof(rx) - 1, 0, (struct sockaddr*)&peer, &plen);
    if (n > 0) {
      g_udpVidPeer = peer;
      g_udpVidUntilUs = esp_timer_get_time() + 10000000LL; // 10s lease, renew with any UDP ping
    }
  }
}

extern "C" void app_main(void) {
  esp_ota_mark_app_valid_cancel_rollback();
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

  gpio_set_direction((gpio_num_t)r7i::PIN_LED, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)r7i::PIN_LED, 1);

  init_wifi_ap_low_latency();
  start_http_server();

  g_dshot.init();
  init_camera_core0(); // Init OV2640 GDMA + I2C0 (pins 40/41) on Core 0
  g_hw.initRest();     // Init PMW3901 SPI3 + VL53L1X sharing I2C0 + ADC VBAT on Core 0
  g_ekf.reset();

  // Core 1: Hard real-time 500 Hz flight control driven by Core 1 hardware GPTimer ISR
  xTaskCreatePinnedToCore(ctrl_task, "ctrl500", 4096, nullptr, configMAX_PRIORITIES - 1, nullptr, 1);
  // Core 0: Async sensors + MAVLink v2 UDP + Web Debug Console
  xTaskCreatePinnedToCore(sensor_task, "sens100", 4096, nullptr, 8, nullptr, 0);
  xTaskCreatePinnedToCore(vision_task, "vis20", 4096, nullptr, 6, nullptr, 0);
  xTaskCreatePinnedToCore(wifi_mavlink_task, "mav_qgc", 4096, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(udp_fast_task, "udp_fast", 4096, nullptr, 7, nullptr, 0);
}
