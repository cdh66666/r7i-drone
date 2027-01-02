#pragma once
#include <stdint.h>
#include <string.h>
#include "esp_attr.h"
#include "driver/rmt_tx.h"
#include "driver/gpio.h"
#include "r7i_pins.h"

// 四路硬件 RMT，DShot300。每路独立提交，16 位的完整线时为 53.2 µs。
class DShotRmt4 {
 public:
  bool init() {
    rmt_bytes_encoder_config_t enc_cfg = {};
    // 40 MHz，每位 133 个计数，0 和 1 的高电平分别为 1.25 和 2.5 µs。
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
      tx_cfg.trans_queue_depth = kQueueDepth;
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

  // 0 始终发送停转帧，正油门沿用原有映射和校验顺序。
  bool IRAM_ATTR send(const int throttle_pm[4]) {
    bool success = true;
    rmt_transmit_config_t tcfg = {};
    tcfg.loop_count = 0;
    tcfg.flags.eot_level = 0;
    // 队列满时立即将故障交给主循环的 DRIVE 保护，不能卡在等待描述符上。
    tcfg.flags.queue_nonblocking = 1;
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
      // IDF 异步持有源指针。每路最多两笔在途，另留一槽供本次提交，失败不推进。
      auto& payload = buf_[i][next_[i]];
      payload[0] = (uint8_t)(frame >> 8);
      payload[1] = (uint8_t)frame;
      if (rmt_transmit(ch_[i], enc_[i], payload, sizeof(payload), &tcfg) == ESP_OK) {
        if (++next_[i] == kQueueDepth + 1) next_[i] = 0;
      } else {
        success = false;
      }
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
  static constexpr int kQueueDepth = 2;
  rmt_channel_handle_t ch_[4] = {};
  rmt_encoder_handle_t enc_[4] = {};
  uint8_t buf_[4][kQueueDepth + 1][2] = {};
  uint8_t next_[4] = {};
  bool ok_[4] = {};
};
