#include <stdio.h>
#include <string.h>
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
static volatile uint32_t g_dtMaxUs = 0;
static volatile uint32_t g_lateCnt = 0;
static volatile float g_lastGx = 0, g_lastGy = 0;

// Core 1 (APP_CPU): 500 Hz Hard Real-Time Flight Control Loop
// Target: 2000 +/- 50 us, 0 interrupts disabled, 100% hardware SPI IMU + RMT DShot300
static void ctrl_task(void* arg) {
  int64_t last_us = esp_timer_get_time();
  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(2); // 500 Hz @ CONFIG_FREERTOS_HZ=1000

  while (true) {
    vTaskDelayUntil(&last_wake, period);
    int64_t now_us = esp_timer_get_time();
    uint32_t dt_us = (uint32_t)(now_us - last_us);
    last_us = now_us;
    if (dt_us > g_dtMaxUs) g_dtMaxUs = dt_us;
    if (dt_us > 2150u) g_lateCnt = g_lateCnt + 1u;

    float a_g[3] = {0, 0, 1}, g_rps[3] = {0, 0, 0};
    if (g_hw.readImu(a_g, g_rps)) {
      g_lastGx = g_rps[0];
      g_lastGy = g_rps[1];
      g_ekf.predictImu(a_g[0], a_g[1], a_g[2], g_rps[0], g_rps[1], g_rps[2], r7i::CTRL_DT);
    }

    int motors[4] = {0, 0, 0, 0};
    if (g_armed) {
      g_ekf.computeMixer(0.0f, 0.0f, 480.0f, g_rps[0], g_rps[1], r7i::CTRL_DT, motors);
    }
    g_dshot.send(motors);
  }
}

// Core 0 (PRO_CPU): 100 Hz Hardware SPI Flow + I2C ToF + ADC VBAT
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

static esp_err_t status_get_handler(httpd_req_t* req) {
  char buf[256];
  int n = snprintf(buf, sizeof(buf),
    "{\"ver\":\"r7i-espidf-6.0.1\",\"hz\":500,\"dtMaxUs\":%lu,\"lateCnt\":%lu,"
    "\"imuOk\":%d,\"flowOk\":%d,\"tofOk\":%d,\"vbat\":%.2f,\"armed\":%d}",
    (unsigned long)g_dtMaxUs, (unsigned long)g_lateCnt,
    g_hw.imu_ok ? 1 : 0, g_hw.flow_ok ? 1 : 0, g_hw.tof_ok ? 1 : 0,
    (double)g_ekf.s.vbat_filt, g_armed ? 1 : 0);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, n);
}

static void start_http_server() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.core_id = 0; // Strictly pinned to Core 0!
  httpd_handle_t srv = nullptr;
  if (httpd_start(&srv, &cfg) == ESP_OK) {
    httpd_uri_t st = {"/api/status", HTTP_GET, status_get_handler, nullptr};
    httpd_register_uri_handler(srv, &st);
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
