// The plant below uses pilot axes. Inject the actual PCB measurements:
// accel=(right,forward,Z), gyro=(-pitch rate,-roll rate,left yaw rate),
// PMW=(right,back). Recover body torques using the documented motor locations.
// Independent desk check: real controller and command guard, synthetic body and sensors.
// No external connections. A rate-response approximation does not determine prop polarity.
#include "../firmware/r7i_espidf/src/mounted_frame.h"
#include "../firmware/r7i_espidf/src/flight_guard.h"
#include <stdio.h>
#include <initializer_list>

namespace {
constexpr int hz = 896;
constexpr float dt = 1.f / hz;
constexpr float g = 9.81f;
struct Trial {
  float lift = -1, peak = 0, dx = 0, left = 0, right = 0, releaseSpeed = 0, finish = -1;
  bool ok = false;
};

Trial run(float hover, float lag, float power, int hzRange, bool dropout) {
  R7iMountedController f;
  flight::Guard guard;
  flight::LiftWatch watch;
  guard.boot = 120;
  flight::Health h{0, 0, 0, 0, 0, .01f, 3.75f, true};
  Trial t;
  if (!guard.arm(120, 1, 3000, h)) return t;
  f.s.pz = .01f;
  f.resetFlight();
  float x = 0, vx = 0, vy = 0, z = .01f, vz = 0;
  float roll = 0, pitch = 0, yaw = 0, gx = 0, gy = 0, gz = 0, drive = 0;
  float qs = 0, qt = 0, priorYaw = 0;
  int lastRange = 0, lastFlow = 0;
  for (int i = 1; i <= 24 * hz; i++) {
    const float sec = i * dt;
    const auto now = 3000u + uint32_t(sec * 1000);
    if (i == 1 || i * 50 / hz != (i - 1) * 50 / hz) {
      const int turn = (sec >= 6 && sec < 7) ? -400 : (sec >= 9 && sec < 10) ? 400 : 0;
      const int rollInput = (sec >= 3.8f && sec < 4.6f) ? 60 : 0;
      const int mode = sec < 14 ? 1 : 2;
      flight::Input in{0, rollInput, 0, mode, turn, 45, 1, 1u + uint32_t(i), 120};
      if (!guard.accept(in, now)) return t;
    }
    const float cy = cosf(yaw), sy = sinf(yaw), cr = cosf(roll), sr = sinf(roll), sp = sinf(pitch),
                cp = cosf(pitch);
    const float bx = vx * cy + vy * sy, by = -vx * sy + vy * cy;
    // Resolve thrust, drag and a floor reaction. Small-angle rate plant.
    const float thrust = g * powf(drive / hover, power);
    const float ax = -thrust * sp * cr - .4f * bx, ay = thrust * sr - .4f * by;
    const float az = thrust * cr * cp - g - .4f * vz;
    const float reaction = z <= .01001f && az < 0 ? 1.f : 1.f + az / g;
    f.predictImu(cp * sr * reaction - (sp * sr * ax + cr * ay) / g, -sp * reaction - cp * ax / g,
                 cp * cr * reaction - (sp * cr * ax - sr * ay) / g, -gy, -gx, gz, dt);
    if (i * hzRange / hz != (i - 1) * hzRange / hz) {
      f.updateTof(roundf(1000 * z / (cp * cr)) * .001f, (i - lastRange) * dt);
      watch.observe((uint32_t)(sec * 1e6f), z, f.s.pz);
      lastRange = i;
    }
    float scale = dt * CfEkfController::NPIX / CfEkfController::THETAPIX;
    qs += scale * (bx * cp * cr / fmaxf(.08f, z) + CfEkfController::OMEGA_FACTOR * gy);
    qt += scale * (by * cp * cr / fmaxf(.08f, z) - CfEkfController::OMEGA_FACTOR * gx);
    if (i * 100 / hz != (i - 1) * 100 / hz) {
      int a = (int)roundf(qs), b = (int)roundf(qt);
      bool useful = z >= .08f && (!dropout || i * 100 / hz % 4 != 0);
      f.observePmw(b, -a, (i - lastFlow) * dt, -gy, -gx, useful ? 120 : 0);
      qs -= a;
      qt -= b;
      lastFlow = i;
    }
    h.height = f.s.pz;
    h.roll = f.s.roll;
    h.pitch = f.s.pitch;
    h.tofAge = (uint32_t)((i - lastRange) * dt * 1000);
    h.flowAge = (uint32_t)((i - lastFlow) * dt * 1000);
    guard.check(now, h);
    if (!guard.armed) return t;
    const auto cmd = guard.cmd;
    int m[4] = {};
    const bool done = f.mixBody(0, -gy, -gx, dt, m, cmd.roll * .001f, 0, cmd.mode, cmd.yaw * .001f, gz, .45f);
    for (int u : m)
      if (u < 0 || u > 980 || (done && u)) return t;
    if (done) {
      t.finish = sec;
      t.ok = sec > 14 && z < .05f && t.lift > 0 && t.lift <= 3 && t.dx > .01f && t.left < -.05f &&
             t.right > .05f && t.releaseSpeed < .05f;
      return t;
    }
    if (t.lift < 0 && watch.lifted) t.lift = sec;
    if (i == hz * 6) priorYaw = yaw;
    if (i == hz * 8) {
      t.left = yaw - priorYaw;
      priorYaw = yaw;
    }
    if (i == hz * 11) t.right = yaw - priorYaw;
    if (i >= hz * 13 && i < hz * 14) t.releaseSpeed = fmaxf(t.releaseSpeed, hypotf(vx, vy));
    const float k = dt / (lag + dt);
    drive += k * (.25f * (m[0] + m[1] + m[2] + m[3]) - drive);
    gx += k * (.02f * (m[0] + m[2] - m[1] - m[3]) - gx);
    gy += k * (.02f * (m[0] + m[1] - m[2] - m[3]) - gy);
    gz += k * (.005f * (m[0] + m[3] - m[1] - m[2]) - gz);
    roll += gx * dt;
    pitch += gy * dt;
    // The simulated motor-to-IMU response is unchanged. Body Z is
    // left-positive, the heading used for the world transform is right-positive.
    yaw -= gz * dt;
    vx += (cy * ax - sy * ay) * dt;
    vy += (sy * ax + cy * ay) * dt;
    x += vy * dt;
    if (i == hz * 5) t.dx = x;
    vz += az * dt;
    z += vz * dt;
    if (z < .01f) {
      z = .01f;
      vz = 0;
    }
    t.peak = fmaxf(z, t.peak);
    if (!isfinite(z + x + vx + yaw + pitch + roll)) return t;
  }
  return t;
}
}  // namespace
int main() {
  int cases = 0, passes = 0;
  puts(
      "hover_pm,lag_ms,power,tof_hz,loss_pct,lift_s,peak_m,right_m,left_rad,right_rad,release_mps,stop_s,ok");
  for (int h : {430, 520, 620})
    for (int lag : {20, 50, 80})
      for (int p : {1, 2})
        for (int freq : {25, 50})
          for (bool loss : {false, true}) {
            const auto t = run(h, lag * .001f, p, freq, loss);
            printf("%d,%d,%d,%d,%d,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%d\n", h, lag, p, freq, loss ? 25 : 0,
                   t.lift, t.peak, t.dx, t.left, t.right, t.releaseSpeed, t.finish, int(t.ok));
            ++cases;
            passes += t.ok;
          }
  fprintf(stderr, "combined synthetic transitions: %d/%d passed\n", passes, cases);
  return passes == cases ? 0 : 1;
}
