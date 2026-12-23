# R7i Drone Handoff to @Cindy (2026-12-23)

- **Repo & Branch**: `https://github.com/cdh66666/r7i-drone-public` (branch: `perf/178-rc16-pro-vision`)
- **Firmware Project**: `firmware/r7i_espidf` (Native ESP-IDF 6.0.1 via PlatformIO, `pio run -e r7i_s3_espidf`, OTA via `POST http://192.168.4.1/api/ota`)

## 1. Current Firmware Status (`r7i-espidf-6.0.1-vio-spi2-ready`)
- **Already flashed on the live R7i drone**:
  - `src/sensors_hw.h`: Auto-handshakes **3-Wire SPI2 (`1 MHz -> 8 MHz`, Mode 3 & Mode 0) + GPIO46 hardware DRDY (1000 Hz)**, with automatic fallback to **I2C1 (`400 kHz`) + GPIO46 DRDY (451 Hz)**.
  - `src/onboard_vio.h`: 100% onboard ESP32-S3 Core 0 **ZNCC (flicker-immune) + 2D parabolic sub-pixel VIO + 32-keyframe Auto-RTH backtrack**.
  - `src/main.cpp`: `xTaskDelayUntil` exact rate locking + `/api/sleep` ultra-low-power Deep Sleep + `TCP_NODELAY` / Keep-Alive HTTP.
- **Latest Live Diagnostic (2026-12-23 13:05, right after @星猫 reflowed U1 Pin 12 & U4)**:
  - **U4 (QMI8658A IMU)**: Currently **no response on both SPI2 (`spiWho = 0xFF`) and I2C1 (`imu = 0`)** — likely LGA-14 shift / bridge / cold joint during reflow. Once @星猫 re-seats U4 with flux + hot air, just query `http://192.168.4.1/api/state` to verify `imuSpi=1`, `imuHz=1000.0`, `drdyIrq=1`!
  - **All other peripherals 100% healthy**:
    - PMW3901 Flow (`SPI3`): `flowOk=1`, **100.1 Hz**
    - VL53L1X ToF (`I2C0`): `tofOk=1`, **50.0 Hz**
    - OV2640 Camera + Onboard VIO: `camOk=1`, **20.0 fps** (`4.38 ms/frame`)
    - Wi-Fi / OTA / MAVLink: **35.3 pkt/s**, `vb=3299 mV`

## 2. Approved 3D Print Job Ready for `x2d-3` (`cad/i2_v33_wire_clamp/`)
- @星猫 already approved printing on **`x2d-3`** (`#星猫diy:292954c1 msg=3d908319`):
  - **1× `I2_Frame.stl`** (v33, 30° integrated flat-bottom camera mount, post height 13.37 mm unchanged; PETG, 0.4 mm nozzle, 0.2 mm layer, 3 walls, 15% infill, auto support from build plate only).
  - **6× `R7i_I2_WireClamp_PrintFlat.stl`** (4 needed + 2 spare; 0.24 g each, printed upside-down flat on bed, **0 supports**, `0.0000 mm³` interference with `I2_Frame`, 2.40 mm wire clamping gap above arm deck).
  - Preview image: `cad/i2_v33_wire_clamp/R7i_I2_Frame_with_4Clips_Preview.png`.

## 3. Key Hardware & Battery Facts
- **Battery**: **EVE 21700 50E** (1S 5000 mAh, 4.20 V full, 2.50 V cutoff, 2.75 V auto-land).
- **Safety**: Never arm/spin motors without @星猫's explicit approval.
