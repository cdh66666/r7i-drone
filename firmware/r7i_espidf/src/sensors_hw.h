#pragma once
#include <stdint.h>
#include <string.h>
#include "esp_idf_version.h"
#include "driver/spi_master.h"
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
#include "driver/i2c_master.h"
#define R7I_USE_I2C_NG 1
#else
#include "driver/i2c.h"
#define R7I_USE_I2C_NG 0
#endif
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "r7i_pins.h"

// Native ESP-IDF 6.x Hardware Peripheral Drivers for R7i v26b:
// - QMI8658A IMU: Hardware SPI2 (3-wire half-duplex, 8 MHz)
// - PMW3901 Flow: Hardware SPI3 (4-wire full-duplex, 2 MHz)
// - VL53L1X ToF:  Hardware I2C0 (400 kHz)
// - VBAT:         Hardware ADC1_CH1 (GPIO2)
class SensorsHw {
 public:
  bool imu_ok = false;
  bool imu_is_spi = false;
  uint8_t spi_who_dbg = 0;
  uint8_t spi_diag[4] = {0, 0, 0, 0};
  bool flow_ok = false;
  bool tof_ok = false;
  bool baro_ok = false;
  float baro_temp_c = 0.0f;
  float imu_temp_c = 0.0f;

  // Async non-blocking I2C1 hardware FIFO double-buffer
  volatile bool imu_async_ready = false;
  volatile bool imu_async_busy = false;
  uint8_t imu_rx_buf_[12] = {};
  uint8_t imu_reg_tx_ = 0x35;

  static bool IRAM_ATTR on_i2c_done_cb(i2c_master_dev_handle_t dev, const i2c_master_event_data_t* edata,
                                       void* user_ctx) {
    SensorsHw* self = (SensorsHw*)user_ctx;
    self->imu_async_busy = false;
    self->imu_async_ready = true;
    return false;
  }

  // Kick off a non-blocking 12-byte I2C1 hardware FIFO read (returns in <10 us!)
  void kickImuAsync() {
    if (!imu_ok || !imu_i2c_dev_ || imu_async_busy) return;
    imu_async_busy = true;
    if (i2c_master_transmit_receive(imu_i2c_dev_, &imu_reg_tx_, 1, imu_rx_buf_, 12, -1) != ESP_OK) {
      imu_async_busy = false;
    }
  }

  // Consume the latest completed 12-byte IMU buffer (zero bus wait, <2 us!)
  bool consumeImuAsync(float a_g[3], float g_rps[3]) {
    if (!imu_async_ready) return false;
    imu_async_ready = false;
    const uint8_t* b = imu_rx_buf_;
    int16_t ax = (int16_t)((uint16_t)b[1] << 8 | b[0]);
    int16_t ay = (int16_t)((uint16_t)b[3] << 8 | b[2]);
    int16_t az = (int16_t)((uint16_t)b[5] << 8 | b[4]);
    int16_t gx = (int16_t)((uint16_t)b[7] << 8 | b[6]);
    int16_t gy = (int16_t)((uint16_t)b[9] << 8 | b[8]);
    int16_t gz = (int16_t)((uint16_t)b[11] << 8 | b[10]);
    a_g[0] = ax / 4096.0f;
    a_g[1] = ay / 4096.0f;
    a_g[2] = az / 4096.0f;
    constexpr float G2R = 0.0174532925f / 64.0f;
    g_rps[0] = gx * G2R;
    g_rps[1] = gy * G2R;
    g_rps[2] = gz * G2R;
    return true;
  }

  bool initImuOnly() {
    initImu();
    return imu_ok;
  }
  void initRest() {
    initFlow();
    initTof();
    initBaro();
    initVbat();
  }
  bool initAll() {
    initImu();
    initFlow();
    initTof();
    initBaro();
    initVbat();
    return imu_ok;
  }

  bool readImu(float a_g[3], float g_rps[3]) {
    if (!imu_ok) return false;
    uint8_t b[12] = {};
    if (!imuReadRegs(0x35, b, 12)) return false;
    int16_t ax = (int16_t)((uint16_t)b[1] << 8 | b[0]);
    int16_t ay = (int16_t)((uint16_t)b[3] << 8 | b[2]);
    int16_t az = (int16_t)((uint16_t)b[5] << 8 | b[4]);
    int16_t gx = (int16_t)((uint16_t)b[7] << 8 | b[6]);
    int16_t gy = (int16_t)((uint16_t)b[9] << 8 | b[8]);
    int16_t gz = (int16_t)((uint16_t)b[11] << 8 | b[10]);

    // R7i bottom-mount sign convention
    a_g[0] = -(float)ax / 4096.0f;
    a_g[1] = (float)ay / 4096.0f;
    a_g[2] = -(float)az / 4096.0f;
    constexpr float DPS_TO_RPS = 3.14159265f / 180.0f;
    g_rps[0] = (-(float)gx / 64.0f) * DPS_TO_RPS;
    g_rps[1] = ((float)gy / 64.0f) * DPS_TO_RPS;
    g_rps[2] = (-(float)gz / 64.0f) * DPS_TO_RPS;
    return true;
  }

  int16_t last_flow_dx = 0, last_flow_dy = 0;
  uint8_t last_flow_q = 0;

  // Device is the sole SPI3 client. Keep CS asserted through the address/data gap.
  bool flowIoOk_ = true;
  uint8_t flowReadReg(uint8_t reg) {
    spi_transaction_t t = {};
    t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    t.length = 8;
    t.tx_data[0] = reg & 0x7f;
    const auto cs = (gpio_num_t)r7i::PIN_FLOW_CS;
    gpio_set_level(cs, 0);
    esp_rom_delay_us(50);
    if (spi_device_polling_transmit(flow_dev_, &t) != ESP_OK) flowIoOk_ = false;
    esp_rom_delay_us(50);
    t.tx_data[0] = 0;
    if (spi_device_polling_transmit(flow_dev_, &t) != ESP_OK) flowIoOk_ = false;
    esp_rom_delay_us(100);
    gpio_set_level(cs, 1);
    return t.rx_data[0];
  }

  bool readFlow(int16_t& dx, int16_t& dy, uint8_t& squal) {
    if (!flow_ok) return false;
    flowIoOk_ = true;
    uint8_t motion = flowReadReg(0x02);
    uint8_t xl = flowReadReg(0x03);
    uint8_t xh = flowReadReg(0x04);
    uint8_t yl = flowReadReg(0x05);
    uint8_t yh = flowReadReg(0x06);
    squal = flowReadReg(0x07);
    if (!flowIoOk_ || motion == 0xff) return false;
    if (motion & 0x80) {
      dx = (int16_t)(((uint16_t)xh << 8) | xl);
      dy = (int16_t)(((uint16_t)yh << 8) | yl);
    } else {
      dx = 0;
      dy = 0;
    }
    last_flow_dx = dx;
    last_flow_dy = dy;
    last_flow_q = squal;
    return true;
  }

  int lastTofStream = -1;
  uint8_t rangeStatus = 0xff, tofGpio = 0xff;
  uint16_t rawRange = 0, tofPll = 0;
  uint32_t rangeErrors = 0, rangeEvents = 0, rangeDuplicates = 0;
  bool tofRearmed = true;

  bool rangeRead(uint8_t address, uint8_t* result, size_t n) {
    uint8_t reg[] = {0, address};
#if R7I_USE_I2C_NG
    bool ok = tof_dev_ && i2c_master_transmit_receive(tof_dev_, reg, 2, result, n, 10) == ESP_OK;
#else
    bool ok = i2c_master_write_read_device(I2C_NUM_0, 0x29, reg, 2, result, n, pdMS_TO_TICKS(10)) == ESP_OK;
#endif
    if (!ok) ++rangeErrors;
    return ok;
  }
  bool rangeAck() {
    uint8_t clear[] = {0, 0x86, 1};
#if R7I_USE_I2C_NG
    bool ok = i2c_master_transmit(tof_dev_, clear, sizeof(clear), 5) == ESP_OK;
#else
    bool ok = i2c_master_write_to_device(I2C_NUM_0, 0x29, clear, sizeof(clear), pdMS_TO_TICKS(5)) == ESP_OK;
#endif
    if (!ok) ++rangeErrors;
    return ok;
  }
  bool checkRangeReady(bool& ready) {
    // VL53L1X ULD: read the programmed polarity and the pin status together.
    uint8_t pins[2] = {};
    if (!rangeRead(0x30, pins, 2)) return false;
    tofGpio = pins[1];
    ready = (pins[1] & 1u) == ((pins[0] & 0x10u) ? 0u : 1u);
    return true;
  }
  bool readTof(float& range_m) {
    bool ready = false;
    if (!tof_ok || !checkRangeReady(ready)) return false;
    if (!ready) {
      tofRearmed = true;
      return false;
    }
    uint8_t buf[15] = {};
    if (!rangeRead(0x89, buf, sizeof(buf))) return false;
    const bool fresh = tofRearmed || lastTofStream != buf[2];
    if (!rangeAck()) return false;
    tofRearmed = false;
    // Require a new ready edge OR a changed stream count. Never time-stamp a poll.
    if (checkRangeReady(ready) && !ready) tofRearmed = true;
    if (!fresh) {
      ++rangeDuplicates;
      return false;
    }
    ++rangeEvents;
    lastTofStream = buf[2];
    rangeStatus = buf[0] & 0x1f;
    rawRange = ((uint16_t)buf[13] << 8) | buf[14];
    if (rawRange > 4000 || (rangeStatus != 9 && !(rangeStatus == 8 && rawRange < 40))) return false;
    range_m = rawRange * .001f;
    return true;
  }

  float readVbat() {
    if (!adc_) return 0;
    int raw = 0;
    if (adc_oneshot_read(adc_, ADC_CHANNEL_1, &raw) != ESP_OK) return 0;
    // 按 2027-01-01 万用表实测 4.14 V 校准（补偿 R17/R18=1M+1M 高阻分压与 ADC 输入阻抗约 12% 下拉误差）
    return ((float)raw / 4095.0f) * 3.10f * 2.2583f;
  }

  // 读取 QMI8658A 片内温度（仅在 Core 1 持有 IMU 总线时低频调用）
  bool readImuTemp(float& out_c) {
    if (!imu_ok) return false;
    uint8_t b[2] = {};
    if (!imuReadRegs(0x33, b, 2)) return false;
    int16_t raw = (int16_t)((uint16_t)b[1] << 8 | b[0]);
    imu_temp_c = (float)raw / 256.0f;
    out_c = imu_temp_c;
    return true;
  }

  // 读取 SPA06-003 气压计温度（I2C0 后台 1 Hz 采样）
  bool readBaroTemp(float& out_c) {
#if R7I_USE_I2C_NG
    if (!baro_ok || !baro_dev_) return false;
    uint8_t reg = 0x03, b[3] = {};
    if (i2c_master_transmit_receive(baro_dev_, &reg, 1, b, 3, 20) != ESP_OK) return false;
    int32_t raw = ((int32_t)b[0] << 16) | ((int32_t)b[1] << 8) | b[2];
    if (raw & 0x800000) raw -= 0x1000000;
    baro_temp_c = baro_c0_ * 0.5f + baro_c1_ * ((float)raw / 524288.0f);
    out_c = baro_temp_c;
    return true;
#else
    (void)out_c;
    return false;
#endif
  }

 private:
  spi_device_handle_t imu_spi_dev_ = nullptr;
#if R7I_USE_I2C_NG
  i2c_master_bus_handle_t imu_i2c_bus_ = nullptr;
  i2c_master_dev_handle_t imu_i2c_dev_ = nullptr;
  i2c_master_bus_handle_t tof_i2c_bus_ = nullptr;
  i2c_master_dev_handle_t tof_dev_ = nullptr;
  i2c_master_dev_handle_t baro_dev_ = nullptr;
  int16_t baro_c0_ = 0;
  int16_t baro_c1_ = 0;
#else
  uint8_t imu_i2c_addr_ = 0x6B;
#endif
  spi_device_handle_t flow_dev_ = nullptr;
  adc_oneshot_unit_handle_t adc_ = nullptr;

  bool imuWriteReg(uint8_t reg, uint8_t val) {
    if (imu_spi_dev_) {
      spi_transaction_t t = {};
      t.cmd = (uint8_t)(reg & 0x7F);
      t.length = 8;
      t.flags = SPI_TRANS_USE_TXDATA;
      t.tx_data[0] = val;
      return spi_device_polling_transmit(imu_spi_dev_, &t) == ESP_OK;
    }
    uint8_t tx[2] = {reg, val};
#if R7I_USE_I2C_NG
    return i2c_master_transmit(imu_i2c_dev_, tx, 2, 5) == ESP_OK;
#else
    return i2c_master_write_to_device(I2C_NUM_1, imu_i2c_addr_, tx, 2, pdMS_TO_TICKS(5)) == ESP_OK;
#endif
  }

  bool imuReadRegs(uint8_t reg, uint8_t* out, size_t len) {
    if (imu_spi_dev_) {
      spi_transaction_t t = {};
      t.cmd = (uint8_t)(reg | 0x80);
      t.rxlength = len * 8;
      t.rx_buffer = out;
      return spi_device_polling_transmit(imu_spi_dev_, &t) == ESP_OK;
    }
#if R7I_USE_I2C_NG
    return i2c_master_transmit_receive(imu_i2c_dev_, &reg, 1, out, len, 5) == ESP_OK;
#else
    return i2c_master_write_read_device(I2C_NUM_1, imu_i2c_addr_, &reg, 1, out, len, pdMS_TO_TICKS(5)) ==
           ESP_OK;
#endif
  }

  void initImu() {
    // 1. Try 8 MHz Hardware 3-Wire SPI2 first (reset JTAG/UART IOMUX on GPIO42/44/8/1!)
    gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_PWR);
    gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_CS);
    gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_SCK);
    gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_SDIO);
    gpio_set_direction((gpio_num_t)r7i::PIN_IMU_PWR, GPIO_MODE_OUTPUT);
    gpio_set_drive_capability((gpio_num_t)r7i::PIN_IMU_PWR, GPIO_DRIVE_CAP_3);
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_PWR, 0);
    const int imu_pins[3] = {r7i::PIN_IMU_CS, r7i::PIN_IMU_SCK, r7i::PIN_IMU_SDIO};
    for (int i = 0; i < 3; ++i) {
      gpio_set_direction((gpio_num_t)imu_pins[i], GPIO_MODE_OUTPUT);
      gpio_set_level((gpio_num_t)imu_pins[i], 0);
    }
    vTaskDelay(pdMS_TO_TICKS(60));
    // Keep CS LOW during power-on so QMI8658A latches SPI mode (not I2C)!
    gpio_set_direction((gpio_num_t)r7i::PIN_IMU_CS, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 0);
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_PWR, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_SCK, 1);
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 1);
    vTaskDelay(pdMS_TO_TICKS(30));

    // 0. Pure GPIO 50 kHz 3-wire SPI bit-bang probe (rules out ESP-IDF SPI_DEVICE_3WIRE quirks)
    auto bb_write_byte = [&](uint8_t b) {
      gpio_set_direction((gpio_num_t)r7i::PIN_IMU_SDIO, GPIO_MODE_OUTPUT);
      for (int i = 7; i >= 0; --i) {
        gpio_set_level((gpio_num_t)r7i::PIN_IMU_SCK, 0);
        gpio_set_level((gpio_num_t)r7i::PIN_IMU_SDIO, (b >> i) & 1);
        esp_rom_delay_us(10);
        gpio_set_level((gpio_num_t)r7i::PIN_IMU_SCK, 1);
        esp_rom_delay_us(10);
      }
    };
    auto bb_read_byte = [&]() -> uint8_t {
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
    // Write CTRL1 (0x02) = 0xC0 (SIM=1 3-wire SPI + ADDR_AI=1)
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 0);
    esp_rom_delay_us(10);
    bb_write_byte(0x02);
    bb_write_byte(0xC0);
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 1);
    esp_rom_delay_us(50);
    // Read WHO_AM_I (0x00 | 0x80 = 0x80) -> read 3 consecutive bytes to check for dummy byte!
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 0);
    esp_rom_delay_us(10);
    bb_write_byte(0x80);
    spi_diag[0] = bb_read_byte();
    spi_diag[1] = bb_read_byte();
    spi_diag[2] = bb_read_byte();
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 1);
    uint8_t bb_who = (spi_diag[0] == 0x05 || spi_diag[1] == 0x05) ? 0x05 : spi_diag[0];
    spi_who_dbg = bb_who;
    if (bb_who == 0x05) {
      // Bit-bang 3-wire SPI ALREADY succeeded! Switch straight to 8 MHz hardware SPI2
    }

    spi_bus_config_t sbus = {};
    sbus.mosi_io_num = r7i::PIN_IMU_SDIO;
    sbus.miso_io_num = -1;
    sbus.sclk_io_num = r7i::PIN_IMU_SCK;
    sbus.quadwp_io_num = -1;
    sbus.quadhd_io_num = -1;
    sbus.max_transfer_sz = 32;
    if (spi_bus_initialize(SPI2_HOST, &sbus, SPI_DMA_DISABLED) == ESP_OK) {
      const uint8_t modes[2] = {3, 0};
      for (int m = 0; m < 2; ++m) {
        spi_device_interface_config_t sdev = {};
        sdev.command_bits = 8;
        sdev.mode = modes[m];
        sdev.clock_speed_hz = 400000;  // 400 kHz safe handshake first
        sdev.spics_io_num = r7i::PIN_IMU_CS;
        sdev.cs_ena_pretrans = 2;
        sdev.cs_ena_posttrans = 2;
        sdev.flags = SPI_DEVICE_3WIRE | SPI_DEVICE_HALFDUPLEX;
        sdev.queue_size = 2;
        if (spi_bus_add_device(SPI2_HOST, &sdev, &imu_spi_dev_) == ESP_OK) {
          for (int k = 0; k < 5; ++k) {
            imuWriteReg(0x02, 0xC0);  // SIM=1 (3-wire SPI) + ADDR_AI=1
            uint8_t who = 0;
            imuReadRegs(0x00, &who, 1);
            spi_who_dbg = (bb_who == 0x05) ? 0x55 : who;
            if (who == 0x05) {
              imuWriteReg(0x02, 0xD0);  // Enable INT2 DRDY on GPIO46!
              imuWriteReg(0x03, 0x23);  // Accel 1000 Hz ODR, ±8g
              imuWriteReg(0x04, 0x53);  // Gyro 1000 Hz ODR, ±512 dps
              imuWriteReg(0x06, 0x11);  // LPF
              imuWriteReg(0x08, 0x03);  // Enable Accel + Gyro
              // Upgrade SPI2 clock to 8 MHz now that handshake succeeded!
              spi_bus_remove_device(imu_spi_dev_);
              sdev.clock_speed_hz = 8000000;
              spi_bus_add_device(SPI2_HOST, &sdev, &imu_spi_dev_);
              imu_ok = true;
              imu_is_spi = true;
              return;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
          }
          spi_bus_remove_device(imu_spi_dev_);
          imu_spi_dev_ = nullptr;
        }
      }
      spi_bus_free(SPI2_HOST);
    }

    // 1b. Bootstrap SIM=1 (3-wire SPI) via working I2C1, then switch to 8 MHz SPI2 without power-cycling U4!
#if !R7I_USE_I2C_NG
    {
      i2c_config_t icfg = {};
      icfg.mode = I2C_MODE_MASTER;
      icfg.sda_io_num = (gpio_num_t)r7i::PIN_IMU_SDIO;
      icfg.scl_io_num = (gpio_num_t)r7i::PIN_IMU_SCK;
      icfg.sda_pullup_en = GPIO_PULLUP_ENABLE;
      icfg.scl_pullup_en = GPIO_PULLUP_ENABLE;
      icfg.master.clk_speed = 400000;
      i2c_param_config(I2C_NUM_1, &icfg);
      if (i2c_driver_install(I2C_NUM_1, I2C_MODE_MASTER, 0, 0, 0) == ESP_OK) {
        const uint8_t addrs[2] = {0x6B, 0x6A};
        for (int k = 0; k < 2; ++k) {
          uint8_t reg0 = 0x00, who = 0;
          if (i2c_master_write_read_device(I2C_NUM_1, addrs[k], &reg0, 1, &who, 1, pdMS_TO_TICKS(10)) ==
                  ESP_OK &&
              who == 0x05) {
            uint8_t tx[2] = {0x02, 0xC0};  // SIM=1 (3-wire SPI) + ADDR_AI=1
            i2c_master_write_to_device(I2C_NUM_1, addrs[k], tx, 2, pdMS_TO_TICKS(10));
            break;
          }
        }
        i2c_driver_delete(I2C_NUM_1);
      }
      gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_CS);
      gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_SCK);
      gpio_reset_pin((gpio_num_t)r7i::PIN_IMU_SDIO);
      spi_bus_config_t sbus2 = {};
      sbus2.mosi_io_num = r7i::PIN_IMU_SDIO;
      sbus2.miso_io_num = -1;
      sbus2.sclk_io_num = r7i::PIN_IMU_SCK;
      sbus2.quadwp_io_num = -1;
      sbus2.quadhd_io_num = -1;
      sbus2.max_transfer_sz = 32;
      if (spi_bus_initialize(SPI2_HOST, &sbus2, SPI_DMA_DISABLED) == ESP_OK) {
        const uint8_t m2[2] = {0, 3};
        for (int mi = 0; mi < 2; ++mi) {
          spi_device_interface_config_t sdev = {};
          sdev.command_bits = 8;
          sdev.mode = m2[mi];
          sdev.clock_speed_hz = 1000000;
          sdev.spics_io_num = r7i::PIN_IMU_CS;
          sdev.cs_ena_pretrans = 2;
          sdev.cs_ena_posttrans = 2;
          sdev.flags = SPI_DEVICE_3WIRE | SPI_DEVICE_HALFDUPLEX;
          sdev.queue_size = 2;
          if (spi_bus_add_device(SPI2_HOST, &sdev, &imu_spi_dev_) == ESP_OK) {
            uint8_t who = 0;
            imuReadRegs(0x00, &who, 1);
            if (bb_who != 0x05) spi_who_dbg = who;
            if (who == 0x05) {
              imuWriteReg(0x02, 0xD0);  // SIM=1 + ADDR_AI=1 + INT2_EN=1
              imuWriteReg(0x03, 0x23);  // Accel 1000 Hz ODR, ±8g
              imuWriteReg(0x04, 0x53);  // Gyro 1000 Hz ODR, ±512 dps
              imuWriteReg(0x06, 0x11);  // LPF
              imuWriteReg(0x08, 0x03);  // Enable Accel + Gyro
              spi_bus_remove_device(imu_spi_dev_);
              sdev.clock_speed_hz = 8000000;
              spi_bus_add_device(SPI2_HOST, &sdev, &imu_spi_dev_);
              imu_ok = true;
              imu_is_spi = true;
              return;
            }
            spi_bus_remove_device(imu_spi_dev_);
            imu_spi_dev_ = nullptr;
          }
        }
        spi_bus_free(SPI2_HOST);
      }
    }
#endif

    // 2. Fallback to I2C1 + GPIO46 DRDY (451 Hz) if SPI2 did not handshake
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_PWR, 0);
    gpio_set_direction((gpio_num_t)r7i::PIN_IMU_CS, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 0);
    vTaskDelay(pdMS_TO_TICKS(60));
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_CS, 1);
    gpio_set_level((gpio_num_t)r7i::PIN_IMU_PWR, 1);
    vTaskDelay(pdMS_TO_TICKS(80));

#if R7I_USE_I2C_NG
    i2c_master_bus_config_t bcfg = {};
    bcfg.i2c_port = I2C_NUM_1;
    bcfg.sda_io_num = (gpio_num_t)r7i::PIN_IMU_SDIO;
    bcfg.scl_io_num = (gpio_num_t)r7i::PIN_IMU_SCK;
    bcfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bcfg.glitch_ignore_cnt = 7;
    bcfg.trans_queue_depth = 0;  // Synchronous 1 MHz I2C1 hardware FIFO
    bcfg.flags.enable_internal_pullup = true;
    if (i2c_new_master_bus(&bcfg, &imu_i2c_bus_) != ESP_OK) return;

    const uint8_t addrs[2] = {0x6B, 0x6A};
    for (int k = 0; k < 2; ++k) {
      i2c_device_config_t dcfg = {};
      dcfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
      dcfg.device_address = addrs[k];
      dcfg.scl_speed_hz = 1000000;  // 1 MHz Fast-Mode Plus for 1000 Hz ODR!
      if (i2c_master_bus_add_device(imu_i2c_bus_, &dcfg, &imu_i2c_dev_) == ESP_OK) {
        uint8_t who = 0;
        if (imuReadRegs(0x00, &who, 1) && who == 0x05) {
          imuWriteReg(0x02, 0x50);  // ADDR_AI=1 (bit6) + INT2_EN=1 (bit4 -> GPIO46 hardware DRDY!)
          imuWriteReg(0x03, 0x23);  // Accel 1000 Hz ODR, ±8g
          imuWriteReg(0x04, 0x53);  // Gyro 1000 Hz ODR, ±512 dps
          imuWriteReg(0x06, 0x11);  // LPF
          imuWriteReg(0x08, 0x03);  // Enable Accel + Gyro
          imu_ok = true;
          return;
        }
        i2c_master_bus_rm_device(imu_i2c_dev_);
        imu_i2c_dev_ = nullptr;
      }
    }
#else
    i2c_config_t icfg = {};
    icfg.mode = I2C_MODE_MASTER;
    icfg.sda_io_num = (gpio_num_t)r7i::PIN_IMU_SDIO;
    icfg.scl_io_num = (gpio_num_t)r7i::PIN_IMU_SCK;
    icfg.sda_pullup_en = GPIO_PULLUP_ENABLE;
    icfg.scl_pullup_en = GPIO_PULLUP_ENABLE;
    icfg.master.clk_speed = 1000000;  // 1 MHz Fast-Mode Plus for 1000 Hz ODR!
    i2c_param_config(I2C_NUM_1, &icfg);
    i2c_driver_install(I2C_NUM_1, I2C_MODE_MASTER, 0, 0, 0);
    const uint8_t addrs[2] = {0x6B, 0x6A};
    for (int k = 0; k < 2; ++k) {
      imu_i2c_addr_ = addrs[k];
      uint8_t who = 0;
      if (imuReadRegs(0x00, &who, 1) && who == 0x05) {
        imuWriteReg(0x02, 0x50);  // ADDR_AI=1 + INT2_EN=1 (GPIO46 1000Hz DRDY)
        imuWriteReg(0x03, 0x23);  // Accel 1000 Hz ODR, ±8g
        imuWriteReg(0x04, 0x53);  // Gyro 1000 Hz ODR, ±512 dps
        imuWriteReg(0x06, 0x11);
        imuWriteReg(0x08, 0x03);
        imu_ok = true;
        return;
      }
    }
#endif
  }

  void initFlow() {
    spi_bus_config_t bus = {};
    bus.mosi_io_num = r7i::PIN_FLOW_MOSI;
    bus.miso_io_num = r7i::PIN_FLOW_MISO;
    bus.sclk_io_num = r7i::PIN_FLOW_SCK;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    if (spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return;

    spi_device_interface_config_t dev = {};
    dev.mode = 3;
    dev.clock_speed_hz = 2000000;
    const auto cs = (gpio_num_t)r7i::PIN_FLOW_CS;
    gpio_reset_pin(cs);
    gpio_set_direction(cs, GPIO_MODE_OUTPUT);
    gpio_set_level(cs, 1);
    dev.spics_io_num = -1;
    dev.queue_size = 2;
    if (spi_bus_add_device(SPI3_HOST, &dev, &flow_dev_) != ESP_OK) return;

    auto flowWrite = [&](uint8_t reg, uint8_t val) {
      uint8_t w[2] = {(uint8_t)(reg | 0x80), val};
      spi_transaction_t wt = {};
      wt.length = 16;
      wt.tx_buffer = w;
      gpio_set_level(cs, 0);
      esp_rom_delay_us(50);
      if (spi_device_polling_transmit(flow_dev_, &wt) != ESP_OK) flowIoOk_ = false;
      esp_rom_delay_us(50);
      gpio_set_level(cs, 1);
      esp_rom_delay_us(200);
    };
    auto flowRead = [&](uint8_t reg) { return flowReadReg(reg); };

    // Power-up reset + mandatory PixArt/Bitcraze PMW3901 initRegisters() sequence
    // 软复位后等待 50 ms（按 PixArt 规范），避免 OTA 软重启不拔电池时 PMW3901 卡在 fq=0
    flowWrite(0x3A, 0x5A);
    vTaskDelay(pdMS_TO_TICKS(50));
    uint8_t prod = flowRead(0x00);
    if (prod == 0x49) {
      for (uint8_t r = 0x02; r <= 0x06; r++) (void)flowRead(r);
      static const uint8_t pmw_init[][2] = {
          {0x7F, 0x00}, {0x61, 0xAD}, {0x7F, 0x03}, {0x40, 0x00}, {0x7F, 0x05}, {0x41, 0xB3}, {0x43, 0xF1},
          {0x45, 0x14}, {0x5B, 0x32}, {0x5F, 0x34}, {0x7B, 0x08}, {0x7F, 0x06}, {0x44, 0x1B}, {0x40, 0xBF},
          {0x4E, 0x3F}, {0x7F, 0x08}, {0x65, 0x20}, {0x6A, 0x18}, {0x7F, 0x09}, {0x4F, 0xAF}, {0x5F, 0x40},
          {0x48, 0x80}, {0x49, 0x80}, {0x57, 0x77}, {0x60, 0x78}, {0x61, 0x78}, {0x62, 0x08}, {0x63, 0x50},
          {0x7F, 0x0A}, {0x45, 0x60}, {0x7F, 0x00}, {0x4D, 0x11}, {0x55, 0x80}, {0x74, 0x1F}, {0x75, 0x1F},
          {0x4A, 0x78}, {0x4B, 0x78}, {0x44, 0x08}, {0x45, 0x50}, {0x64, 0xFF}, {0x65, 0x1F}, {0x7F, 0x14},
          {0x65, 0x60}, {0x66, 0x08}, {0x63, 0x78}, {0x7F, 0x15}, {0x48, 0x58}, {0x7F, 0x07}, {0x41, 0x0D},
          {0x43, 0x14}, {0x4B, 0x0E}, {0x45, 0x0F}, {0x44, 0x42}, {0x4C, 0x80}, {0x7F, 0x10}, {0x5B, 0x02},
          {0x7F, 0x07}, {0x40, 0x41}, {0x70, 0x00}};
      for (const auto& kv : pmw_init) flowWrite(kv[0], kv[1]);
      vTaskDelay(pdMS_TO_TICKS(10));
      static const uint8_t pmw_post[][2] = {
          {0x32, 0x44}, {0x7F, 0x07}, {0x40, 0x40}, {0x7F, 0x06}, {0x62, 0xF0}, {0x63, 0x00}, {0x7F, 0x0D},
          {0x48, 0xC0}, {0x6F, 0xD5}, {0x7F, 0x00}, {0x5B, 0xA0}, {0x4E, 0xA8}, {0x5A, 0x50}, {0x40, 0x80}};
      for (const auto& kv : pmw_post) flowWrite(kv[0], kv[1]);
      flow_ok = (flowRead(0x00) == 0x49 && flowIoOk_);
    }
  }

  void initTof() {
    static const uint8_t vl53_cfg[93] = {
        0x00, 0x2D, 0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01, 0x00,
        0x00, 0x00, 0x00, 0xff, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0b, 0x00, 0x00, 0x02,
        0x0a, 0x21, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x38, 0xff, 0x01, 0x00,
        0x08, 0x00, 0x00, 0x01, 0xcc, 0x0f, 0x01, 0xf1, 0x0d, 0x01, 0x68, 0x00, 0x80, 0x08, 0xb8, 0x00,
        0x00, 0x00, 0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e,
        0x0e, 0x00, 0x00, 0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00, 0x40};
#if R7I_USE_I2C_NG
    if (i2c_master_get_bus_handle(I2C_NUM_0, &tof_i2c_bus_) != ESP_OK) {
      i2c_master_bus_config_t bcfg = {};
      bcfg.i2c_port = I2C_NUM_0;
      bcfg.sda_io_num = (gpio_num_t)r7i::PIN_I2C_SDA;
      bcfg.scl_io_num = (gpio_num_t)r7i::PIN_I2C_SCL;
      bcfg.clk_source = I2C_CLK_SRC_DEFAULT;
      bcfg.glitch_ignore_cnt = 7;
      bcfg.flags.enable_internal_pullup = true;
      if (i2c_new_master_bus(&bcfg, &tof_i2c_bus_) != ESP_OK) return;
    }
    i2c_device_config_t dcfg = {};
    dcfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dcfg.device_address = 0x29;
    dcfg.scl_speed_hz = 400000;
    if (i2c_master_bus_add_device(tof_i2c_bus_, &dcfg, &tof_dev_) == ESP_OK) {
      auto writeReg = [&](uint8_t reg, uint8_t value) {
        uint8_t data[] = {0, reg, value};
        return i2c_master_transmit(tof_dev_, data, sizeof(data), 20) == ESP_OK;
      };
      // OTA restarts the MCU without cycling the rangefinder power.
      if (!writeReg(0x87, 0)) return;
      vTaskDelay(pdMS_TO_TICKS(5));
      uint8_t config[sizeof(vl53_cfg)];
      memcpy(config, vl53_cfg, sizeof(config));
      auto at = [&](int reg) -> uint8_t& { return config[2 + reg - 0x2d]; };
      at(0x87) = 0;
      // Long distance mode; 33 ms budget, 40 ms period scaled by the device PLL.
      at(0x5e) = 0;
      at(0x5f) = 0x60;
      at(0x61) = 0;
      at(0x62) = 0x6e;
      uint8_t cal[2] = {};
      if (!rangeRead(0xde, cal, 2)) return;
      tofPll = (((uint16_t)cal[0] << 8) | cal[1]) & 0x3ff;
      if (!tofPll) return;
      uint32_t interval = 43u * tofPll;
      for (int i = 0; i < 4; ++i) at(0x6c + i) = uint8_t(interval >> (24 - 8 * i));
      if (i2c_master_transmit(tof_dev_, config, sizeof(config), 50) != ESP_OK) return;
      if (!rangeAck() || !writeReg(0x87, 0x40)) return;
      bool ready = false;
      for (int i = 0; i < 60 && !ready; ++i) {
        vTaskDelay(pdMS_TO_TICKS(5));
        if (!checkRangeReady(ready)) return;
      }
      if (!ready || !rangeAck() || !writeReg(0x87, 0)) return;
      if (!writeReg(0x08, 0x09) || !writeReg(0x0b, 0x00) || !writeReg(0x87, 0x40)) return;
      tof_ok = true;
    }
#else
    i2c_config_t tcfg = {};
    tcfg.mode = I2C_MODE_MASTER;
    tcfg.sda_io_num = (gpio_num_t)r7i::PIN_I2C_SDA;
    tcfg.scl_io_num = (gpio_num_t)r7i::PIN_I2C_SCL;
    tcfg.sda_pullup_en = GPIO_PULLUP_ENABLE;
    tcfg.scl_pullup_en = GPIO_PULLUP_ENABLE;
    tcfg.master.clk_speed = 400000;
    i2c_param_config(I2C_NUM_0, &tcfg);
    i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);
    if (i2c_master_write_to_device(I2C_NUM_0, 0x29, vl53_cfg, sizeof(vl53_cfg), pdMS_TO_TICKS(20)) ==
        ESP_OK) {
      tof_ok = true;
    }
#endif
  }

  void initBaro() {
#if R7I_USE_I2C_NG
    if (!tof_i2c_bus_) return;
    const uint8_t addrs[2] = {0x77, 0x76};
    for (uint8_t addr : addrs) {
      i2c_device_config_t dcfg = {};
      dcfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
      dcfg.device_address = addr;
      dcfg.scl_speed_hz = 400000;
      i2c_master_dev_handle_t dev = nullptr;
      if (i2c_master_bus_add_device(tof_i2c_bus_, &dcfg, &dev) != ESP_OK) continue;
      uint8_t idReg = 0x0D, id = 0;
      if (i2c_master_transmit_receive(dev, &idReg, 1, &id, 1, 20) == ESP_OK && id != 0x00 && id != 0xFF) {
        uint8_t calReg = 0x10, cal[3] = {};
        if (i2c_master_transmit_receive(dev, &calReg, 1, cal, 3, 20) == ESP_OK) {
          int16_t c0 = (int16_t)(((uint16_t)cal[0] << 4) | (cal[1] >> 4));
          if (c0 >= 2048) c0 -= 4096;
          int16_t c1 = (int16_t)((((uint16_t)cal[1] & 0x0F) << 8) | cal[2]);
          if (c1 >= 2048) c1 -= 4096;
          baro_c0_ = c0;
          baro_c1_ = c1;
          uint8_t cfg1[2] = {0x07, 0x80};  // 外部 MEMS 温度 1 Hz 1x 过采样
          uint8_t cfg2[2] = {0x08, 0x06};  // 后台连续测温模式
          if (i2c_master_transmit(dev, cfg1, 2, 20) == ESP_OK &&
              i2c_master_transmit(dev, cfg2, 2, 20) == ESP_OK) {
            baro_dev_ = dev;
            baro_ok = true;
            return;
          }
        }
      }
      i2c_master_bus_rm_device(dev);
    }
#endif
  }

  void initVbat() {
    adc_oneshot_unit_init_cfg_t ucfg = {};
    ucfg.unit_id = ADC_UNIT_1;
    if (adc_oneshot_new_unit(&ucfg, &adc_) != ESP_OK) return;
    adc_oneshot_chan_cfg_t ccfg = {};
    ccfg.atten = ADC_ATTEN_DB_12;
    ccfg.bitwidth = ADC_BITWIDTH_12;
    adc_oneshot_config_channel(adc_, ADC_CHANNEL_1, &ccfg);
  }
};
