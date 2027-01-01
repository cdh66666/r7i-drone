#pragma once
#include "cf_ekf.h"

// R7i mounting from the v12 record: the working inner loop is in board axes.
// U=-board pitch tilts right, V=+board roll tilts forward. In particular,
// right motion generates positive PMW dx, forward motion negative PMW dy.
// Keep the IDF rate loop, native gyro samples and four ESC assignments untouched.
class R7iMountedController final : public CfEkfController {
 public:
  R7iMountedController() : CfEkfController(HorizontalBasis::RightForward) {}

  void observePmw(int16_t dx, int16_t dy, float seconds, float boardGx, float boardGy, uint8_t quality) {
    // Avoid signed wrap on a corrupt -32768 count. Invalid exposures consume
    // their gyro window but cannot refresh the last valid optical reading.
    if (dx == INT16_MIN || dy == INT16_MIN) {
      dx = dy = 0;
      quality = 0;
    }
    updateFlow(dx, -dy, seconds, boardGx, boardGy, quality / 120.0f);
  }

  bool mixBody(float throttle, float gx, float gy, float dt, int out[4], float roll, float pitch, int mode,
               float yawRate, float gz, float targetZ, float spPx = 0.0f, float spPy = 0.0f, int trajMode = 0,
               float ffVx = 0.0f, float ffVy = 0.0f, float ffAx = 0.0f, float ffAy = 0.0f) {
    return computeMixer(spPx, spPy, throttle, gx, gy, dt, out, -pitch, -roll, mode, yawRate, gz, targetZ, trajMode,
                        ffVx, ffVy, ffAx, ffAy);
  }

  // Only this view leaves the estimator. The raw black-box IMU columns
  // stay in board axes. Physical roll is right-positive, pitch nose-up.
  CfState bodyState() const {
    CfState view = s;
    view.roll = -s.pitch;
    view.pitch = -s.roll;
    view.px = s.py;
    view.py = s.px;
    view.vx = s.vy;
    view.vy = s.vx;
    view.gx_bias = -s.gy_bias;
    view.gy_bias = -s.gx_bias;
    return view;
  }
};
