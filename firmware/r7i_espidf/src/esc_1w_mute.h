#pragma once
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "soc/gpio_struct.h"
#include "esp_cpu.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "r7i_pins.h"

// BLHeli_S / Bluejay 1-Wire (19200 bps half-duplex on PIN_DSHOT[0..3])
// Permanently sets Beacon_Strength (0x1A1C) = 0 and Beacon_Delay (0x1A1D) = 5.
// Uses UART_NUM_2 for RX and open-drain GPIO.enable_w1ts/w1tc for TX.
namespace esc1w {

static constexpr uint32_t OW_BIT_CYC = 12500u; // 240MHz / 19200 = 12500 cycles
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    uint8_t b = data[i];
    for (int bit = 0; bit < 8; bit++) {
      if (((b ^ (uint8_t)crc) & 1u) != 0) crc = (crc >> 1) ^ 0xA001u;
      else crc >>= 1;
      b >>= 1;
    }
  }
  return crc;
}

static void txByte(int pin, uint8_t b) {
  uint32_t mask = (1u << pin);
  GPIO.out_w1tc = mask;
  uint32_t t0 = esp_cpu_get_cycle_count();
  portENTER_CRITICAL(&s_mux);
  GPIO.enable_w1ts = mask; // start bit LOW
  while ((esp_cpu_get_cycle_count() - t0) < OW_BIT_CYC) {}
  for (int i = 0; i < 8; i++) {
    if ((b >> i) & 1u) GPIO.enable_w1tc = mask;
    else GPIO.enable_w1ts = mask;
    uint32_t target = OW_BIT_CYC * (uint32_t)(i + 2);
    while ((esp_cpu_get_cycle_count() - t0) < target) {}
  }
  GPIO.enable_w1tc = mask; // stop bit HIGH
  uint32_t endCyc = OW_BIT_CYC * 10u;
  while ((esp_cpu_get_cycle_count() - t0) < endCyc) {}
  portEXIT_CRITICAL(&s_mux);
}

static void txBuf(int pin, const uint8_t* buf, size_t len) {
  uart_flush_input(UART_NUM_2);
  for (size_t i = 0; i < len; i++) txByte(pin, buf[i]);
  // Deterministically consume our exact `len` echoed TX bytes so we never race with ESC reply!
  size_t drained = 0;
  int64_t t0 = esp_timer_get_time();
  while (drained < len && (esp_timer_get_time() - t0) < 5000) {
    uint8_t dummy = 0;
    if (uart_read_bytes(UART_NUM_2, &dummy, 1, 0) == 1) drained++;
  }
}

static bool rxBuf(uint8_t* out, size_t n, uint32_t firstTimeoutUs) {
  int64_t t0 = esp_timer_get_time();
  size_t got = 0;
  while (got < n) {
    uint8_t b = 0;
    int r = uart_read_bytes(UART_NUM_2, &b, 1, 0);
    if (r == 1) {
      out[got++] = b;
      t0 = esp_timer_get_time();
    } else {
      uint32_t limit = (got == 0) ? firstTimeoutUs : 15000u;
      if ((uint32_t)(esp_timer_get_time() - t0) > limit) return false;
      esp_rom_delay_us(50);
    }
  }
  return true;
}

static bool rxByte(uint8_t* out, uint32_t timeoutUs) {
  return rxBuf(out, 1, timeoutUs);
}

static void sendCmd(int pin, const uint8_t* cmd, size_t len) {
  uint8_t tmp[16];
  memcpy(tmp, cmd, len);
  uint16_t c = crc16(tmp, len);
  tmp[len] = (uint8_t)(c & 0xFF);
  tmp[len + 1] = (uint8_t)(c >> 8);
  txBuf(pin, tmp, len + 2);
}

static bool initEsc(int pin, uint8_t info[8]) {
  static const uint8_t initSeq[25] = {
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
    0x0D, 'B','L','H','e','l','i', 0xF4, 0x7D
  };
  vTaskDelay(pdMS_TO_TICKS(20));
  uart_flush_input(UART_NUM_2);
  txBuf(pin, initSeq, sizeof(initSeq));
  uint8_t rx[9] = {0};
  if (!rxBuf(rx, 9, 60000u)) return false;
  memcpy(info, rx, 8);
  return (rx[8] == 0x30);
}

static bool read256(int pin, uint16_t baseAddr, uint8_t out[256]) {
  uint8_t chunk[67];
  for (int blk = 0; blk < 4; blk++) {
    uint16_t a = baseAddr + (uint16_t)(blk * 64);
    uint8_t setAddr[4] = {0xFF, 0x00, (uint8_t)(a >> 8), (uint8_t)(a & 0xFF)};
    uint8_t ack = 0;
    sendCmd(pin, setAddr, 4);
    if (!rxByte(&ack, 20000u) || ack != 0x30) return false;
    uint8_t readCmd[2] = {0x03, 64};
    sendCmd(pin, readCmd, 2);
    if (!rxBuf(chunk, 67, 25000u)) return false;
    if (chunk[66] != 0x30) return false;
    uint16_t expCrc = crc16(chunk, 64);
    uint16_t gotCrc = (uint16_t)chunk[64] | ((uint16_t)chunk[65] << 8);
    if (gotCrc != expCrc) return false;
    memcpy(&out[blk * 64], chunk, 64);
  }
  return true;
}

static int runMuteAll(bool dry, int beaconVal, char* outJson, size_t outCap) {
  for (int c = 0; c < 4; c++) {
    gpio_num_t gp = (gpio_num_t)r7i::PIN_DSHOT[c];
    gpio_reset_pin(gp);
    gpio_set_direction(gp, GPIO_MODE_INPUT);
    gpio_pullup_en(gp);
  }
  vTaskDelay(pdMS_TO_TICKS(850)); // Wait 850ms idle HIGH so all 4 Bluejay ESCs enter 1-Wire listen

  uart_config_t ucfg = {};
  ucfg.baud_rate = 19200;
  ucfg.data_bits = UART_DATA_8_BITS;
  ucfg.parity = UART_PARITY_DISABLE;
  ucfg.stop_bits = UART_STOP_BITS_1;
  ucfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  ucfg.source_clk = UART_SCLK_DEFAULT;
  uart_driver_install(UART_NUM_2, 512, 0, 0, nullptr, 0);
  uart_param_config(UART_NUM_2, &ucfg);
  uart_set_rx_full_threshold(UART_NUM_2, 1);

  int pos = snprintf(outJson, outCap, "{\"ok\":1,\"dry\":%d,\"beacon\":%d,\"ch\":[", dry ? 1 : 0, beaconVal);
  uint8_t page[256];
  uint8_t verify[256];

  for (int ch = 0; ch < 4; ch++) {
    if (ch > 0 && pos < (int)outCap - 2) outJson[pos++] = ',';
    int pin = r7i::PIN_DSHOT[ch];
    uart_set_pin(UART_NUM_2, UART_PIN_NO_CHANGE, pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    gpio_pullup_en((gpio_num_t)pin);

    uint8_t info[8] = {0};
    bool okInit = false;
    for (int attempt = 0; attempt < 3 && !okInit; attempt++) {
      okInit = initEsc(pin, info);
      if (!okInit) vTaskDelay(pdMS_TO_TICKS(40));
    }
    if (!okInit) {
      uint8_t runCmd[4] = {0, 0, 0, 0};
      txBuf(pin, runCmd, 4);
      pos += snprintf(outJson + pos, outCap - pos, "{\"i\":%d,\"ok\":0,\"err\":\"init_fail\"}", ch);
      continue;
    }

    bool okRead = read256(pin, 0x1A00, page);
    bool sigOk = okRead && ((memcmp(&page[0x50], "#BLHELI$", 8) == 0) || (page[0x1B] == 40 && (page[0x1C] == 80 || page[0x1C] == 0)));
    int oldBeep = okRead ? (int)page[0x1B] : -1;
    int oldBeacon = okRead ? (int)page[0x1C] : -1;
    int oldDelay = okRead ? (int)page[0x1D] : -1;
    bool okWrite = false;
    int mism = -1;

    if (sigOk && !dry) {
      page[0x1C] = (uint8_t)beaconVal; // Beacon_Strength = 0
      page[0x1D] = 5;                  // Beacon_Delay = Infinite
      uint8_t setAddr[4] = {0xFF, 0x00, 0x1A, 0x00};
      uint8_t ack = 0;
      sendCmd(pin, setAddr, 4);
      bool s1 = rxByte(&ack, 20000u) && (ack == 0x30);
      uint8_t eraseCmd[2] = {0x02, 0x01};
      bool s2 = false;
      if (s1) {
        sendCmd(pin, eraseCmd, 2);
        s2 = rxByte(&ack, 80000u) && (ack == 0x30);
      }
      uint8_t setBufCmd[4] = {0xFE, 0x00, 0x01, 0x00};
      bool s3 = false;
      if (s2) {
        sendCmd(pin, setBufCmd, 4);
        esp_rom_delay_us(500);
        uint16_t pcrc = crc16(page, 256);
        txBuf(pin, page, 256);
        uint8_t cb[2] = {(uint8_t)(pcrc & 0xFF), (uint8_t)(pcrc >> 8)};
        txBuf(pin, cb, 2);
        s3 = rxByte(&ack, 40000u) && (ack == 0x30);
      }
      uint8_t progCmd[2] = {0x01, 0x01};
      bool s4 = false;
      if (s3) {
        sendCmd(pin, setAddr, 4);
        if (rxByte(&ack, 20000u) && (ack == 0x30)) {
          sendCmd(pin, progCmd, 2);
          s4 = rxByte(&ack, 80000u) && (ack == 0x30);
        }
      }
      if (s4 && read256(pin, 0x1A00, verify)) {
        mism = 0;
        for (int i = 0; i < 256; i++) if (verify[i] != page[i]) mism++;
        okWrite = (mism == 0);
      }
    }

    uint8_t runCmd[4] = {0, 0, 0, 0};
    txBuf(pin, runCmd, 4);
    pos += snprintf(outJson + pos, outCap - pos,
      "{\"i\":%d,\"ok\":%d,\"sig\":%d,\"oldBeep\":%d,\"oldBeacon\":%d,\"oldDelay\":%d,\"wrote\":%d,\"mism\":%d}",
      ch, (sigOk && (dry || okWrite)) ? 1 : 0, sigOk ? 1 : 0, oldBeep, oldBeacon, oldDelay, okWrite ? 1 : 0, mism);
  }

  uart_driver_delete(UART_NUM_2);
  pos += snprintf(outJson + pos, outCap - pos, "]}");
  vTaskDelay(pdMS_TO_TICKS(40));
  return pos;
}

} // namespace esc1w
