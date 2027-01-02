// Native regression tests for the same header used by ESP-IDF. All inputs
// below are synthetic signals. No peripherals or radio commands are involved.
#include "../firmware/r7i_espidf/src/cf_ekf.h"
#include <stdio.h>
#include <stdlib.h>
#include <initializer_list>

#define CHECK(x)                                                  \
  do {                                                            \
    if (!(x)) {                                                   \
      fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #x); \
      exit(1);                                                    \
    }                                                             \
  } while (0)

namespace {
constexpr float dt = .001f;
using FC = CfEkfController;

struct Rig {
  FC f;
  int m[4] = {};
  int sum() const { return m[0] + m[1] + m[2] + m[3]; }
  int roll() const { return m[2] + m[3] - m[0] - m[1]; }
  int pitch() const { return m[1] + m[3] - m[0] - m[2]; }
  bool mix(int mode, float thr = 0, float r = 0, float p = 0, float yaw = 0) {
    const bool stop = f.computeMixer(0, 0, thr, 0, 0, dt, m, r, p, mode, yaw);
    for (int n : m) CHECK(n >= 0 && n <= 980);
    if (stop) CHECK(sum() == 0);
    return stop;
  }
  void hover(float z = .45f) {
    f.s.pz = z;
    for (int i = 0; i < 1200; i++) {
      if (i % 20 == 0) f.updateTof(z);
      if (i % 10 == 0) f.updateFlow(0, 0, .01f, 0, 0, 1);
      f.predictImu(0, 0, 1, 0, 0, 0, dt);
      CHECK(!mix(1));
    }
    CHECK(f.flow_trust_ > .93f);
    CHECK(f.takeoff_ramp_ == 1.0f);
  }
};

void idleAndManual() {
  Rig r;
  CHECK(r.mix(2, 700));  // LAND on the idle pad must not spin up.
  CHECK(r.sum() == 0);
  r.f.resetFlight();
  CHECK(!r.f.land_active_);
  CHECK(!r.mix(0, 430, .060f));
  CHECK(r.roll() > 0 && r.pitch() == 0);
  r.f.resetFlight();
  CHECK(!r.mix(0, 430, 0, -.060f));
  CHECK(r.pitch() < 0 && r.roll() == 0);
  CHECK(r.f.computeMixer(0, 0, 430, NAN, 0, dt, r.m));
  CHECK(r.sum() == 0);
  r.f.resetFlight();
  CHECK(!r.mix(0, 0));
  CHECK(r.sum() == 0);
}

void landingFallback() {
  Rig r;
  CHECK(!r.mix(0, 320));
  int prev = r.sum();
  for (int i = 0; i <= 2001; i++) {
    if (i % 100 == 0) r.f.voltageFeedforward(0, 3.0f);
    const bool done = r.mix(i == 0 ? 2 : 1, 750, -.15f, .18f, .4f);
    CHECK(r.sum() <= prev);
    CHECK(!r.roll() && !r.pitch());
    CHECK(r.f.land_active_);
    prev = r.sum();
    if (done) {
      CHECK(i > 1900);
      CHECK(r.mix(1, 600));
      return;
    }
  }
  CHECK(false);
}

void landingMeasured() {
  Rig r;
  r.hover();
  int start = r.sum();
  for (int i = 0; i < 3000; ++i) {
    // Emulate a range sensor tracing the reference. This checks sequencing,
    // not the physical craft's descent dynamics or touchdown force.
    if (i % 20 == 0) r.f.updateTof(fmaxf(.012f, .45f - .22f * i * dt));
    bool done = r.mix(i == 0 ? 2 : 1, 750, .1f, .1f, -.5f);
    CHECK(r.f.land_active_ && r.sum() <= start + 4);
    CHECK(!r.roll() && !r.pitch());
    if (done) {
      CHECK(i > 2000 && i < 2800);
      return;
    }
  }
  CHECK(false);
}

void lostAndStuckRange() {
  for (int mode = 0; mode < 3; ++mode) {
    Rig r;
    r.hover();
    CHECK(!r.mix(2));
    int last = r.sum();
    bool done = false;
    for (int i = 0; i < 5500; ++i) {
      if (mode == 0 && i == 0) r.f.invalidateTof();
      if (i % 20 == 0 && (mode == 2 || i > 500)) r.f.updateTof(.45f);
      done = r.mix(1);
      if (mode == 0 || (mode == 1 && i > 260)) CHECK(r.sum() <= last);
      last = r.sum();
      if (done) {
        CHECK(mode == 2 ? (i > 3000 && i < 5200) : i < 2300);
        break;
      }
    }
    CHECK(done);
  }
}

void tofTiming() {
  for (float period : {.01f, .02f, .04f}) {
    FC f;
    f.updateTof(.10f, period);
    for (int i = 1; i <= int(1.0f / period); ++i) f.updateTof(.10f + .25f * period * i, period);
    CHECK(fabsf(f.s.vz - .25f) < .002f);
    float z = f.s.pz;
    f.updateTof(NAN, .02f);
    f.updateTof(1.0f, 0);
    CHECK(f.s.pz == z);
    f.updateTof(.9f, .4f);
    CHECK(f.s.vz == 0);
    f.resetFlight();
    CHECK(f.s.pz > .1f && f.s.vz == 0);
  }
}

void flowTravelAndLoss() {
  Rig r;
  r.hover();
  const float expected = 200.0f * FC::THETAPIX / FC::NPIX * .45f;
  for (int i = 0; i < 1600; i++) {
    r.f.predictImu(0, 0, 1, 0, 0, 0, dt);
    if (i % 10 == 9) r.f.updateFlow(i < 1000 ? 2 : 0, 0, .01f, 0, 0, 1);
  }
  CHECK(fabsf(r.f.s.px - expected) < .0001f && r.f.s.py == 0);
  CHECK(!r.mix(1));
  CHECK(r.pitch() > 0);  // Moving forward must request nose up to return.
  r.f.s.pitch = .06f;
  // 失去光流时仍有短暂的惯性预测。用相同 IMU 输入作对照，只隔离无效观测的影响。
  FC missing = r.f;
  for (int i = 0; i < 800; i++) {
    r.f.predictImu(-.06f, 0, .9982f, 0, 0, 0, dt);
    missing.predictImu(-.06f, 0, .9982f, 0, 0, 0, dt);
    if (i < 100 && i % 10 == 9) r.f.updateFlow(800, 0, .01f, 0, 0, 0);
    CHECK(r.f.s.px == missing.s.px && r.f.s.vx == missing.s.vx);
  }
  const float x = missing.s.px;
  CHECK(r.f.flow_trust_ < .001f);
  CHECK(r.f.s.px == x);
  r.f.updateFlow(800, 0, .2f, 0, 0, 1);
  CHECK(r.f.s.px == x);
  r.f.updateFlow(0, 0, .01f, 0, 0, 1);
  CHECK(r.f.s.px == x);
  r.f.resetFlight();
  CHECK(r.f.s.px == 0 && r.f.s.vx == 0 && r.f.flow_trust_ == 0);
  CHECK(r.f.s.pitch > .04f);
}

void groundAndGyro() {
  FC f;
  f.s.pz = .01f;
  for (int i = 0; i < 50; ++i) f.updateFlow(20, -12, .01f, 0, 0, 1);
  CHECK(f.s.px == 0 && f.s.py == 0);
  f.s.pz = .15f;
  const float gyro = 2.0f * FC::THETAPIX / (FC::NPIX * .01f * FC::OMEGA_FACTOR);
  for (int i = 0; i < 10; ++i) {
    // Last sample is zero; the first half of this exposure contains all
    // rotation. Using only the last gyro would report a false translation.
    const float rate = i < 5 ? 2 * gyro : 0;
    f.predictImu(0, 0, 1, rate, rate, 0, dt);
  }
  f.updateFlow(2, -2, .01f, 0, 0, 1);
  CHECK(fabsf(f.s.px) < .00001f && fabsf(f.s.py) < .00001f);
}

void pilotAndYaw() {
  Rig r;
  r.hover();
  for (int i = 0; i < 100; ++i) {
    r.f.s.px += .002f;
    CHECK(!r.mix(1, 0, 0, -.06f));
  }
  CHECK(!r.mix(1));
  CHECK(fabsf(r.f.hold_x_ - .20f) < .0001f);
  CHECK(abs(r.pitch()) <= 4);  // Inner integral may retain a small trim.
  r.f.resetFlight();
  r.hover();
  for (int i = 0; i < 1000; i++) r.f.predictImu(0, 0, 1, 0, 0, -1.57079633f, dt);
  for (int i = 0; i < 400; i++) {
    r.f.predictImu(0, 0, 1, 0, 0, r.f.s.gz_bias, dt);
    if (i % 10 == 9) r.f.updateFlow(2, 0, .01f, 0, 0, 1);
  }
  CHECK(fabsf(r.f.s.px) < .001f && r.f.s.py > .07f);
  CHECK(!r.mix(1, 0, 0, 0, .05f));
  CHECK(r.pitch() > 0 && abs(r.roll()) <= 4);
}

void manualToHover() {
  Rig r;
  r.f.s.pz = .45f;
  r.f.s.px = 1.0f;
  r.f.updateTof(.45f);
  CHECK(!r.mix(0, 480));
  CHECK(!r.mix(1));
  CHECK(r.sum() == 4 * 480 && r.f.hold_x_ == 1.0f);
}

void touchdownNeedsNewFrames() {
  Rig r;
  r.hover();
  r.f.s.pz = .055f;
  r.f.tof_prev_z_ = .025f;
  CHECK(!r.mix(2));
  r.f.updateTof(.025f);
  // One near return, then no more physical measurements. The same return
  // must not confirm touchdown 120 ms later.
  for (int i = 0; i < 220; ++i) CHECK(!r.mix(2));
  CHECK(r.sum() > 4 * 350);
}

void lowQualityOutliers() {
  FC f;
  f.s.pz = .30f;
  for (int i = 0; i < 1000; i++) {
    f.predictImu(0, 0, 1, 0, 0, 0, dt);
    if (i % 10 == 9) f.updateFlow(32000, 32000, .01f, 0, 0, 1.0f / 120);
  }
  CHECK(hypotf(f.s.px, f.s.py) < .005f);
  CHECK(f.flow_trust_ < .001f);
}

void irregularExposures() {
  // 896 Hz IMU, 8/9/10-tick exposures. Verify displacement preservation at
  // the reported low-altitude flight height and at the legacy hold height.
  for (float h : {.155f, .50f}) {
    FC f;
    f.s.pz = h;
    for (int frame = 0; frame < 170; frame++) {
      int ticks = 8 + frame % 3;
      for (int i = 0; i < ticks; i++) f.predictImu(0, 0, 1, 0, 0, 0, 1.0f / 896.0f);
      f.updateFlow(0, frame < 100 ? -4 : 0, ticks / 896.0f, 0, 0, 1);
    }
    CHECK(fabsf(f.s.py + 400 * h * FC::THETAPIX / FC::NPIX) < .0001f);
    CHECK(f.s.px == 0 && f.flow_trust_ > .9f);
  }
}

void altitudeReference() {
  Rig r;
  const auto request = [&](float goal, float interval) {
    CHECK(!r.f.computeMixer(0, 0, 0, 0, 0, interval, r.m, 0, 0, 1, 0, 0, goal));
  };
  r.f.s.pz = .010f;
  // 从地面高度起步，逐步达到原有 45 cm 上限，不允许首帧跳到终点。
  for (int i = 0; i < 2000; ++i) {
    if (i % 20 == 0) r.f.updateTof(.010f);
    const float before = i ? r.f.alt_ref_m_ : .010f;
    request(1.50f, dt);
    CHECK(r.f.alt_ref_m_ >= before && r.f.alt_ref_m_ <= .45f);
    CHECK(r.f.alt_ref_m_ - before <= .38f * dt + 1e-7f);
  }
  CHECK(r.f.alt_ref_m_ == .45f);
  // Simulated airborne set-point changes applied at varying loop intervals.
  r.f.s.pz = .45f;
  for (float goal : {1.50f, .15f, .45f}) {
    for (int i = 0; i < 4800; ++i) {
      const float before = r.f.alt_ref_m_;
      const float interval = i % 2 ? .0011f : .0014f;
      r.f.s.pz = before;
      if (i % 16 == 0) r.f.updateTof(before);
      request(goal, interval);
      CHECK(fabsf(r.f.alt_ref_m_ - before) <= .38f * interval + .0000001f);
      CHECK(fabsf(r.f.alt_ref_m_ - goal) <= fabsf(before - goal));
    }
    CHECK(fabsf(r.f.alt_ref_m_ - goal) < .0001f);
  }
  r.f.resetFlight();
  CHECK(r.f.alt_ref_m_ == 0);
  r.f.s.pz = .01f;
  for (int i = 0; i < 1000; ++i) request(.15f, dt);
  CHECK(r.f.alt_ref_m_ == .15f);
}
}  // namespace

// Fixed 6-degree pitch and 4-degree bank, rotating around world vertical.
// Inverse Euler kinematics give nonzero body p and q even at fixed tilt.
void bankedTurn() {
  for (float speed : {-.4f, .4f}) {
    CfEkfController f;
    const float r = .06981317f, p = .10471976f;
    f.s.roll = r;
    f.s.pitch = p;
    f.s.pz = .45f;
    const float sr = sinf(r), cr = cosf(r), sp = sinf(p), cp = cosf(p);
    for (int i = 0; i < 2000; ++i) {
      f.predictImu(-sp, sr * cp, cr * cp, -sp * speed, sr * cp * speed, cr * cp * speed, .001f);
    }
    CHECK(fabsf(f.s.roll - r) < .003f);
    CHECK(fabsf(f.s.pitch - p) < .003f);
    CHECK(fabsf(f.s.yaw + 2 * speed) < .003f);
  }
}
// Test the real measured signs, including damping when no yaw is requested.
void installedYaw() {
  for (int sign : {-1, 1}) {
    Rig r;
    r.hover();
    auto diagonal = [&] { return -r.m[0] + r.m[1] + r.m[2] - r.m[3]; };
    r.f.s.gz_bias = .015f;
    CHECK(!r.f.computeMixer(0, 0, 0, 0, 0, dt, r.m, 0, 0, 1, 0, .015f + sign * .3f, .45f));
    CHECK(diagonal() * sign > 0);  // left-positive disturbance, right-positive counter torque
    CHECK(!r.f.computeMixer(0, 0, 0, 0, 0, dt, r.m, 0, 0, 1, sign * .4f, .015f + sign * .4f, .45f));
    CHECK(diagonal() * sign > 0);
    CHECK(!r.f.computeMixer(0, 0, 0, 0, 0, dt, r.m, 0, 0, 1, sign * .4f, .015f - sign * .4f, .45f));
    // 新指令先经过 80 ms 平滑。模拟跟随参考航向，稳态同速时不得再叠加反扭矩。
    CHECK(diagonal() * sign < 0);
    for (int i = 0; i < 800; ++i) {
      r.f.s.yaw = r.f.yaw_sp_;
      CHECK(!r.f.computeMixer(0, 0, 0, 0, 0, dt, r.m, 0, 0, 1, sign * .4f, .015f - sign * .4f, .45f));
    }
    CHECK(abs(diagonal()) <= 2);
  }
}
int main() {
  idleAndManual();
  landingFallback();
  landingMeasured();
  lostAndStuckRange();
  tofTiming();
  flowTravelAndLoss();
  groundAndGyro();
  pilotAndYaw();
  manualToHover();
  touchdownNeedsNewFrames();
  lowQualityOutliers();
  irregularExposures();
  altitudeReference();
  bankedTurn();
  installedYaw();
  puts("PASS: 15 synthetic controller suites (no hardware)");
}
