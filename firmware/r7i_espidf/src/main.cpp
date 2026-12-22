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
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "nvs_flash.h"
#include "driver/gpio.h"

#include "r7i_pins.h"
#include "dshot_rmt.h"
#include "cf_ekf.h"
#include "mavlink_qgc.h"
#include "sensors_hw.h"

static DShotRmt4 g_dshot;
static CfEkfController g_ekf;
static MavlinkQgcUdp g_mav;
static SensorsHw g_hw;

static volatile bool g_armed = false;
static volatile uint32_t g_thrCmd = 0;
static volatile uint32_t g_lastCmdMs = 0;
static volatile uint32_t g_dtMaxUs = 0;
static volatile uint32_t g_lateCnt = 0;
static volatile float g_lastGx = 0, g_lastGy = 0;

struct BbSample {
  uint32_t ms;
  uint16_t dtUs;
  int16_t pxMm, pyMm, altMm;
  int16_t roll10, pitch10;
  uint16_t vbMv, thr;
};
static constexpr int BB_CAP = 1500; // 30s @ 50Hz
static BbSample g_bb[BB_CAP];
static volatile int g_bbHead = 0;
static volatile int g_bbCount = 0;

static TaskHandle_t g_ctrlTaskHandle = nullptr;
static void ctrl_timer_cb(void* arg) {
  xTaskNotifyGive(g_ctrlTaskHandle);
}

// Core 1 (APP_CPU): 500 Hz Hard Real-Time Flight Control Loop (driven by 2000us hardware esp_timer!)
// Target: 2000 +/- 25 us, 0 interrupts disabled, 100% hardware I2C1 1MHz IMU + RMT DShot300
static void ctrl_task(void* arg) {
  g_ctrlTaskHandle = xTaskGetCurrentTaskHandle();
  esp_timer_create_args_t targs = {};
  targs.callback = ctrl_timer_cb;
  targs.dispatch_method = ESP_TIMER_TASK;
  targs.name = "ctrl500";
  esp_timer_handle_t htimer = nullptr;
  esp_timer_create(&targs, &htimer);
  esp_timer_start_periodic(htimer, 2000); // Exact 2000 us hardware timer!

  int64_t last_us = esp_timer_get_time();
  uint32_t loop_cnt = 0;

  while (true) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    int64_t now_us = esp_timer_get_time();
    uint32_t dt_us = (uint32_t)(now_us - last_us);
    last_us = now_us;
    if (loop_cnt > 50) { // Skip initial boot settle
      if (dt_us > g_dtMaxUs) g_dtMaxUs = dt_us;
      if (dt_us > 2150u) g_lateCnt = g_lateCnt + 1u;
    }

    float a_g[3] = {0, 0, 1}, g_rps[3] = {0, 0, 0};
    if (g_hw.readImu(a_g, g_rps)) {
      g_lastGx = g_rps[0];
      g_lastGy = g_rps[1];
      g_ekf.predictImu(a_g[0], a_g[1], a_g[2], g_rps[0], g_rps[1], g_rps[2], r7i::CTRL_DT);
    }

    uint32_t now_ms = (uint32_t)(now_us / 1000ULL);
    if (g_armed && (now_ms - g_lastCmdMs > 1500u)) {
      g_armed = false; // Link-loss failsafe
      g_thrCmd = 0;
    }

    int motors[4] = {0, 0, 0, 0};
    if (g_armed && g_thrCmd > 0) {
      // Altitude hold PI around 0.45m when thrCmd == 500
      float alt_err = 0.45f - g_ekf.s.pz;
      float base_thr = (float)g_thrCmd + 180.0f * alt_err;
      if (base_thr < 120.0f) base_thr = 120.0f;
      if (base_thr > 720.0f) base_thr = 720.0f;
      g_ekf.computeMixer(0.0f, 0.0f, base_thr, g_rps[0], g_rps[1], r7i::CTRL_DT, motors);
    }
    g_dshot.send(motors);

    if ((loop_cnt % 10) == 0) { // 50 Hz blackbox
      int idx = g_bbHead;
      g_bb[idx].ms = now_ms;
      g_bb[idx].dtUs = (uint16_t)(dt_us > 65535u ? 65535u : dt_us);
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

// Core 0 (PRO_CPU): 100 Hz Hardware SPI3 Flow + I2C0 ToF + ADC VBAT
static void sensor_task(void* arg) {
  int64_t last_flow_us = esp_timer_get_time();
  uint32_t tick = 0;
  while (true) {
    int16_t dx = 0, dy = 0;
    uint8_t squal = 0;
    if (g_hw.readFlow(dx, dy, squal)) {
      int64_t now_us = esp_timer_get_time();
      float dt_flow = (float)(now_us - last_flow_us) * 1e-6f;
      last_flow_us = now_us;
      g_ekf.updateFlow(dx, dy, dt_flow, g_lastGx, g_lastGy, (float)squal / 120.0f);
    }
    if ((tick % 2) == 0) {
      float z_m = 0;
      if (g_hw.readTof(z_m)) g_ekf.updateTof(z_m);
    }
    if ((tick % 10) == 0) {
      g_ekf.voltageFeedforward(0.0f, g_hw.readVbat());
    }
    tick++;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// Core 0 (PRO_CPU): Low-Latency Wi-Fi AP (WIFI_PS_NONE) + MAVLink v2 UDP (QGC)
static void wifi_mavlink_task(void* arg) {
  g_mav.init(14550);
  uint32_t tick = 0;
  while (true) {
    g_mav.pollRx();
    uint32_t ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    if ((tick % 50) == 0) g_mav.sendHeartbeat(g_armed);       // 1 Hz
    if ((tick % 2) == 0)  g_mav.sendAttitude(ms, g_ekf.s);    // 25 Hz
    if ((tick % 5) == 0)  g_mav.sendLocalPosNed(ms, g_ekf.s); // 10 Hz
    tick++;
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

static esp_err_t state_get_handler(httpd_req_t* req) {
  char buf[320];
  int n = snprintf(buf, sizeof(buf),
    "{\"ver\":\"r7i-espidf-6.0.1-rc4\",\"hz\":500,\"maxUs\":%lu,\"late\":%lu,"
    "\"imu\":%d,\"flowOk\":%d,\"tofOk\":%d,\"vb\":%u,\"arm\":%d,\"thr\":%lu,"
    "\"altEst\":%d,\"px\":%.2f,\"py\":%.2f,\"roll\":%.1f,\"pitch\":%.1f,\"rpm\":[0,0,0,0]}",
    (unsigned long)g_dtMaxUs, (unsigned long)g_lateCnt,
    g_hw.imu_ok ? 1 : 0, g_hw.flow_ok ? 1 : 0, g_hw.tof_ok ? 1 : 0,
    (unsigned)(g_ekf.s.vbat_filt * 1000.0f), g_armed ? 1 : 0, (unsigned long)g_thrCmd,
    (int)(g_ekf.s.pz * 1000.0f), (double)g_ekf.s.px, (double)g_ekf.s.py,
    (double)(g_ekf.s.roll * 57.2958f), (double)(g_ekf.s.pitch * 57.2958f));
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, n);
}

static esp_err_t bb_get_handler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/csv");
  const char* hdr = "ms,dtUs,px,py,altEst,roll,pitch,vb,thr\n";
  httpd_resp_send_chunk(req, hdr, strlen(hdr));
  int cnt = g_bbCount;
  int start = (g_bbHead - cnt + BB_CAP) % BB_CAP;
  char line[96];
  for (int i = 0; i < cnt; ++i) {
    const BbSample& s = g_bb[(start + i) % BB_CAP];
    int n = snprintf(line, sizeof(line), "%lu,%u,%d,%d,%d,%.1f,%.1f,%u,%u\n",
      (unsigned long)s.ms, (unsigned)s.dtUs, (int)s.pxMm, (int)s.pyMm, (int)s.altMm,
      (double)s.roll10 * 0.1, (double)s.pitch10 * 0.1, (unsigned)s.vbMv, (unsigned)s.thr);
    httpd_resp_send_chunk(req, line, n);
  }
  return httpd_resp_send_chunk(req, nullptr, 0);
}

static esp_err_t arm_post_handler(httpd_req_t* req) {
  char q[64] = {};
  httpd_req_get_url_query_str(req, q, sizeof(q));
  if (strstr(q, "on=1")) {
    g_ekf.s.px = 0; g_ekf.s.py = 0;
    g_dtMaxUs = 0; g_lateCnt = 0;
    g_lastCmdMs = (uint32_t)(esp_timer_get_time() / 1000ULL);
    g_armed = true;
  } else {
    g_armed = false;
    g_thrCmd = 0;
  }
  return httpd_resp_sendstr(req, "{\"ok\":1}");
}

static esp_err_t stick_post_handler(httpd_req_t* req) {
  char q[64] = {};
  httpd_req_get_url_query_str(req, q, sizeof(q));
  char val[16] = {};
  if (httpd_query_key_value(q, "thr", val, sizeof(val)) == ESP_OK) {
    g_thrCmd = (uint32_t)atoi(val);
    g_lastCmdMs = (uint32_t)(esp_timer_get_time() / 1000ULL);
  }
  return httpd_resp_sendstr(req, "{\"ok\":1}");
}

static esp_err_t stop_post_handler(httpd_req_t* req) {
  g_armed = false;
  g_thrCmd = 0;
  return httpd_resp_sendstr(req, "{\"ok\":1}");
}

// Raw binary OTA upload endpoint: POST /api/ota (disarmed only!)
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

static void start_http_server() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.core_id = 0; // Strictly pinned to Core 0!
  cfg.stack_size = 8192; // Ample stack for OTA writes
  cfg.max_uri_handlers = 10;
  httpd_handle_t srv = nullptr;
  if (httpd_start(&srv, &cfg) == ESP_OK) {
    httpd_uri_t u1 = {"/api/state", HTTP_GET, state_get_handler, nullptr};
    httpd_uri_t u2 = {"/api/bb", HTTP_GET, bb_get_handler, nullptr};
    httpd_uri_t u3 = {"/api/arm", HTTP_POST, arm_post_handler, nullptr};
    httpd_uri_t u4 = {"/api/stick", HTTP_POST, stick_post_handler, nullptr};
    httpd_uri_t u5 = {"/api/stop", HTTP_POST, stop_post_handler, nullptr};
    httpd_uri_t u6 = {"/api/ota", HTTP_POST, ota_post_handler, nullptr};
    httpd_register_uri_handler(srv, &u1);
    httpd_register_uri_handler(srv, &u2);
    httpd_register_uri_handler(srv, &u3);
    httpd_register_uri_handler(srv, &u4);
    httpd_register_uri_handler(srv, &u5);
    httpd_register_uri_handler(srv, &u6);
  }
}

static void init_wifi_ap_low_latency() {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_ap();

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));

  wifi_config_t ap_cfg = {};
  strcpy((char*)ap_cfg.ap.ssid, "R7i-Drone");
  ap_cfg.ap.ssid_len = strlen("R7i-Drone");
  ap_cfg.ap.channel = 6;
  ap_cfg.ap.max_connection = 4;
  ap_cfg.ap.authmode = WIFI_AUTH_OPEN;

  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE)); // Zero Modem-Sleep latency!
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

  g_dshot.init();
  g_hw.initAll();
  g_ekf.reset();
  init_wifi_ap_low_latency();
  start_http_server();

  // Core 1: Hard real-time 500 Hz flight control (highest app priority)
  xTaskCreatePinnedToCore(ctrl_task, "ctrl500", 4096, nullptr, 22, nullptr, 1);
  // Core 0: Async sensors + MAVLink v2 UDP for QGroundControl
  xTaskCreatePinnedToCore(sensor_task, "sens100", 4096, nullptr, 8, nullptr, 0);
  xTaskCreatePinnedToCore(wifi_mavlink_task, "mav_qgc", 4096, nullptr, 5, nullptr, 0);
}
