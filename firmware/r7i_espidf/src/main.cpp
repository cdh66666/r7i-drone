#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "driver/gpio.h"

#include "r7i_pins.h"
#include "dshot_rmt.h"
#include "cf_ekf.h"
#include "mavlink_qgc.h"

static DShotRmt4 g_dshot;
static CfEkfController g_ekf;
static MavlinkQgcUdp g_mav;

static volatile bool g_armed = false;
static volatile uint32_t g_dtMaxUs = 0;
static volatile uint32_t g_lateCnt = 0;

// Core 1 (APP_CPU): 500 Hz Hard Real-Time Flight Control Loop
// Target: 2000 +/- 50 us, 0 interrupts disabled, 100% hardware RMT DShot300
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

    // Predict & compute mixer (disarmed -> always emit 0-throttle hardware RMT frames)
    int motors[4] = {0, 0, 0, 0};
    if (g_armed) {
      g_ekf.computeMixer(0.0f, 0.0f, 480.0f, 0.0f, 0.0f, r7i::CTRL_DT, motors);
    }
    g_dshot.send(motors);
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
  g_ekf.reset();
  init_wifi_ap_low_latency();

  // Core 1: Hard real-time 500 Hz flight control (highest app priority)
  xTaskCreatePinnedToCore(ctrl_task, "ctrl500", 4096, nullptr, 22, nullptr, 1);
  // Core 0: MAVLink v2 UDP for QGroundControl (zero interference with Core 1)
  xTaskCreatePinnedToCore(wifi_mavlink_task, "mav_qgc", 4096, nullptr, 5, nullptr, 0);
}
