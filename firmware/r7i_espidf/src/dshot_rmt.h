#pragma once
#include <stdint.h>
#include <string.h>
#include "driver/rmt_tx.h"
#include "driver/gpio.h"
#include "r7i_pins.h"

// Native ESP-IDF 5.x 4-Channel Concurrent Hardware RMT DShot300 Driver
// - 40 MHz clock (25 ns resolution)
// - Bit 0: 1.000 us HIGH (40 ticks) + 2.325 us LOW (93 ticks)
// - Bit 1: 2.325 us HIGH (93 ticks) + 1.000 us LOW (40 ticks)
// - Zero interrupts disabled, < 15 us total CPU time for all 4 motors!
class DShotRmt4 {
 public:
  bool init() {
    rmt_bytes_encoder_config_t enc_cfg = {};
    // Exact DShot300 spec @ 40 MHz (3.325 us/bit = 133 ticks):
    // Bit 0: 1.250 us HIGH (50 ticks) + 2.075 us LOW (83 ticks)
    // Bit 1: 2.500 us HIGH (100 ticks) + 0.825 us LOW (33 ticks)
    enc_cfg.bit0.level0 = 1;
    enc_cfg.bit0.duration0 = 50;
    enc_cfg.bit0.level1 = 0;
    enc_cfg.bit0.duration1 = 83;
    enc_cfg.bit1.level0 = 1;
    enc_cfg.bit1.duration0 = 100;
    enc_cfg.bit1.level1 = 0;
    enc_cfg.bit1.duration1 = 33;
    enc_cfg.flags.msb_first = 1;

    bool all_ok = true;
    for (int i = 0; i < 4; ++i) {
      rmt_tx_channel_config_t tx_cfg = {};
      tx_cfg.gpio_num = (gpio_num_t)r7i::PIN_DSHOT[i];
      tx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
      tx_cfg.resolution_hz = 40000000;  // 40 MHz = 25 ns/tick
      tx_cfg.mem_block_symbols = 48;
      tx_cfg.trans_queue_depth = 2;
      tx_cfg.flags.invert_out = false;
      tx_cfg.flags.with_dma = false;

      if (rmt_new_tx_channel(&tx_cfg, &ch_[i]) != ESP_OK ||
          rmt_new_bytes_encoder(&enc_cfg, &enc_[i]) != ESP_OK || rmt_enable(ch_[i]) != ESP_OK) {
        ok_[i] = false;
        all_ok = false;
      } else {
        ok_[i] = true;
      }
    }
    return all_ok;
  }

  // throttle_pm: 0..1000 per motor (0 = disarmed/stop, 1..1000 -> DShot 48..2047)
  bool send(const int throttle_pm[4]) {
    bool success = true;
    rmt_transmit_config_t tcfg = {};
    tcfg.loop_count = 0;
    tcfg.flags.eot_level = 0;  // Idle LOW for standard DShot300
    for (int i = 0; i < 4; ++i) {
      if (!ok_[i]) {
        success = false;
        continue;
      }
      int v = throttle_pm[i];
      if (v < 0) v = 0;
      if (v > 1000) v = 1000;
      uint16_t v11 = (v == 0) ? 0u : (uint16_t)(48u + (uint32_t)v * 1999u / 1000u);
      uint16_t p = (uint16_t)(v11 << 1);
      uint16_t crc = (p ^ (p >> 4) ^ (p >> 8)) & 0x0Fu;
      uint16_t frame = (uint16_t)((p << 4) | crc);
      buf_[i][0] = (uint8_t)(frame >> 8);
      buf_[i][1] = (uint8_t)(frame & 0xFF);
      if (rmt_transmit(ch_[i], enc_[i], buf_[i], 2, &tcfg) != ESP_OK) success = false;
    }
    return success;
  }

  bool isOk(int i) const { return (i >= 0 && i < 4) ? ok_[i] : false; }

  void deinit() {
    for (int i = 0; i < 4; ++i) {
      if (ch_[i]) {
        rmt_disable(ch_[i]);
        rmt_del_channel(ch_[i]);
        ch_[i] = nullptr;
      }
      if (enc_[i]) {
        rmt_del_encoder(enc_[i]);
        enc_[i] = nullptr;
      }
      ok_[i] = false;
    }
  }

 private:
  rmt_channel_handle_t ch_[4] = {};
  rmt_encoder_handle_t enc_[4] = {};
  uint8_t buf_[4][2] = {};
  bool ok_[4] = {};
};
