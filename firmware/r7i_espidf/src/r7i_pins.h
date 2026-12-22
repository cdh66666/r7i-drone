#pragma once
#include <stdint.h>

// R7i v26b Hardware Pinout (ESP32-S3)
namespace r7i {
  // Motors: M1=Front-Left(IO7), M2=Front-Right(IO6), M3=Rear-Left(IO5), M4=Rear-Right(IO4)
  static constexpr int PIN_DSHOT[4] = {7, 6, 5, 4};

  // I2C0: VL53L1X (0x29), SPA06-003 (0x77), Servo PCA (0x40)
  static constexpr int PIN_I2C_SDA = 40;
  static constexpr int PIN_I2C_SCL = 41;

  // IMU QMI8658A (3-wire SPI)
  static constexpr int PIN_IMU_CS   = 8;
  static constexpr int PIN_IMU_SCK  = 42;
  static constexpr int PIN_IMU_SDIO = 1;
  static constexpr int PIN_IMU_INT  = 46;
  static constexpr int PIN_IMU_PWR  = 44;

  // Optical Flow PMW3901 (4-wire SPI)
  static constexpr int PIN_FLOW_CS   = 15;
  static constexpr int PIN_FLOW_MISO = 16;
  static constexpr int PIN_FLOW_SCK  = 17;
  static constexpr int PIN_FLOW_MOSI = 18;

  // Battery & Status
  static constexpr int PIN_VBAT  = 2;
  static constexpr int PIN_PGOOD = 43;
  static constexpr int PIN_LED   = 45;

  // Control loop: 1000 Hz (1000 us hard real-time Core 1 GPTimer)
  static constexpr uint32_t CTRL_HZ = 1000;
  static constexpr float    CTRL_DT = 1.0f / 1000.0f;
}
