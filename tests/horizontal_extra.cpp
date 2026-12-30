// The plant below uses pilot axes. Inject the actual PCB measurements:
// accel=(right,forward,Z), gyro=(-pitch rate,-roll rate,left yaw rate),
// PMW=(right,back). Recover body torques using the documented motor locations.
// Supplemental XY stress test. Build in tests/ against the production header.
// Each scenario spans 540 synthetic cases, sharing the original impulse,
// FOV, IMU and flow sample rates, duration and settling criteria.
// 0: heading -135/23 deg, lag 35/65/110 ms, single-axis & paired offsets.
// 1: gyro residual doubled, max 0.010 rad/s.
// 2: gyro residual ramps up over 5 seconds.
// 3: intermittent quality mode drops 34 of every 101 measurements.
// 4: signed accelerometer offsets and sine disturbance (+/-0.003g +/-0.002g).
// 5: opposing-axis gyro ripple at 31 Hz, 0.012 rad/s.
// 6: injected 0.08g lateral artifact for ~0.33 s.
// 7 and 8: fixed height of 155 mm and 850 mm respectively.
// Run the production observer + mixer against a synthetic XY plant.
// c++ -O1 -std=c++17 tests/horizontal_extra.cpp -o horizontal_extra
// CSV on stdout, summary on stderr. The body rate response, drag and the
// flow scale below are assumptions, not identified R7i performance.
#include "../firmware/r7i_espidf/src/mounted_frame.h"
#include <initializer_list>
#include <stdio.h>

namespace {
using FC = R7iMountedController;
constexpr int hz = 896;
constexpr float dt = 1.f / hz;
float height = .45f;
int scenario = 0;
constexpr float rad = 3.14159265f / 180.f;
constexpr int kick = 2 * hz;
constexpr int end = kick + 10 * hz;
constexpr int tail = end - hz;

struct Result {
  float peak = 0, cross = 0, final = 0, estimate_error = 0, peak_tilt = 0;
  float tail_sq = 0, min_trust = 1, settled = -1;
  int last_outside = kick - 1;
  bool aborted = false;
};

Result run(int lag_ms, int heading_deg, int axis, int drop, bool specific_force, float residual_gx,
           float residual_gy) {
  Result r;
  FC f;
  f.resetFlight();
  f.s.pz = height;
  const float yaw = heading_deg * rad;
  const float cy = cosf(yaw), sy = sinf(yaw);
  // Relative heading since arm. Simulate a 1 s turn before starting hover.
  // Yaw is then fixed externally, isolating the horizontal control loop.
  // Same physical pre-turn. Native Z is positive for a left turn.
  for (int i = 0; i < hz; ++i) f.predictImu(0, 0, 1, 0, 0, -yaw, dt);
  f.updateFlow(0, 0, 1, 0, 0, 0);  // discard pre-turn IMU integration
  const float ux = axis == 0 ? 1.f : axis == 1 ? 0.f : .8f;
  const float uy = axis == 0 ? 0.f : axis == 1 ? 1.f : -.6f;
  const float response = dt / (.001f * lag_ms + dt);
  float x = 0, y = 0, vx = 0, vy = 0;
  float roll = 0, pitch = 0, gx = 0, gy = 0;
  float counts_x = 0, counts_y = 0;
  int last_flow = 0, last_range = 0;
  for (int i = 1; i <= end; ++i) {
    if (i == kick) {
      // 0.20 m/s inertial velocity impulse, then hands off for 10 s.
      vx += .20f * ux;
      vy += .20f * uy;
    }
    const float bx = cy * vx + sy * vy;
    const float by = -sy * vx + cy * vy;
    const float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch);
    const float r33 = cr * cp;
    // Thrust balances gravity vertically. Resolve the horizontal component
    // in level heading axes and subtract linear drag.
    const float ax = -FC::G * sp / cp - .4f * bx;
    const float ay = FC::G * sr / r33 - .4f * by;
    // R = Ry(pitch) Rx(roll). Compare R^T g with the full R^T (g - a)
    // under the controller's positive-at-rest Z accelerometer convention.
    const float acc_x = -sp - (specific_force ? cp * ax / FC::G : 0.f);
    const float acc_y = cp * sr - (specific_force ? (sp * sr * ax + cr * ay) / FC::G : 0.f);
    const float acc_z = r33 - (specific_force ? (sp * cr * ax - sr * ay) / FC::G : 0.f);
    // A constant unmodelled offset appears after the heading pre-turn.
    // Only gyro observations contain the bias; the optical scene does not.
    float mag = scenario == 2 ? fminf(1.f, i * dt * .20f) : 1.f;
    float ax_noise = scenario == 4 ? .002f * sinf(2.f * i * dt) + .003f : 0,
          ay_noise = scenario == 4 ? -.002f * cosf(1.8f * i * dt) - .003f : 0;
    float step = scenario == 6 && i > kick + hz && i < kick + hz + 300 ? .08f : 0.f;
    float buzz = scenario == 5 ? .012f * sinf(i * dt * 2.f * 3.14159f * 31.f) : 0.f;
    const float measured_gx = gx + mag * residual_gx + buzz, measured_gy = gy + mag * residual_gy - buzz;
    f.predictImu(acc_y + ay_noise - step, acc_x + ax_noise + step, acc_z, -measured_gy, -measured_gx, 0, dt);
    if (i * 25 / hz != (i - 1) * 25 / hz) {
      f.updateTof(height / r33, (i - last_range) * dt);
      last_range = i;
    }
    // Quantize each exposure and keep sub-pixel residue. A dropped exposure
    // is lost physically, with no catch-up count in the following frame.
    const float scale = dt * FC::NPIX / FC::THETAPIX;
    counts_x += scale * (bx * r33 / height + FC::OMEGA_FACTOR * gy);
    counts_y += scale * (by * r33 / height - FC::OMEGA_FACTOR * gx);
    int frame = i * 100 / hz;
    if (frame != (i - 1) * 100 / hz) {
      int dx = (int)roundf(counts_x), dy = (int)roundf(counts_y);
      counts_x -= dx;
      counts_y -= dy;
      bool missing = drop == 2 && frame >= 200 && (frame - 200) % 100 < 12;
      if (!missing) {
        const bool zero_q = drop == 1 && (scenario == 3 ? (frame * 137 + 17) % 101 < 34 : frame % 4 == 0);
        f.observePmw(dy, -dx, (i - last_flow) * dt, -measured_gy, -measured_gx, zero_q ? 0 : 120);
        last_flow = i;
      }
    }
    int m[4] = {};
    if (f.mixBody(0, -measured_gy, -measured_gx, dt, m, 0, 0, 1, 0, 0, height)) {
      r.aborted = true;
      break;
    }
    // The production mixer supplies the actual differential commands.
    // Approximate each body rate as a first-order response to the matching
    // differential, 0.08 rad/s per permille. No simulated pilot corrections.
    const float u_roll = .25f * (m[0] + m[2] - m[1] - m[3]);
    const float u_pitch = .25f * (m[0] + m[1] - m[2] - m[3]);
    gx += response * (.08f * u_roll - gx);
    gy += response * (.08f * u_pitch - gy);
    roll += gx * dt;
    pitch += gy * dt;
    vx += (cy * ax - sy * ay) * dt;
    vy += (sy * ax + cy * ay) * dt;
    x += vx * dt;
    y += vy * dt;
    if (!isfinite(x + y + roll + pitch + f.s.px + f.s.py) || fabsf(roll) > 1.13f || fabsf(pitch) > 1.13f) {
      r.aborted = true;
      break;
    }
    if (i < kick) continue;
    r.final = hypotf(x, y);
    r.estimate_error = hypotf(f.bodyState().px - x, f.bodyState().py - y);
    r.peak = fmaxf(r.peak, r.final);
    r.cross = fmaxf(r.cross, fabsf(ux * y - uy * x));
    r.peak_tilt = fmaxf(r.peak_tilt, hypotf(roll, pitch) / rad);
    r.min_trust = fminf(r.min_trust, f.flow_trust_);
    if (i > tail) r.tail_sq += r.final * r.final;
    if (r.final > .05f || hypotf(vx, vy) > .05f) r.last_outside = i;
  }
  // Diagnostic only: first instant staying within 50 mm and below 50 mm/s
  // through the end of the run, observed for at least the last second.
  if (!r.aborted && r.last_outside <= tail) r.settled = (r.last_outside + 1 - kick) * dt;
  return r;
}
}  // namespace

int main() {
  int cases = 0, aborted = 0, settled = 0;
  float peak = 0, residual = 0;
  puts(
      "scenario,imu,lag_ms,yaw_deg,axis,loss,bias_gx_rps,bias_gy_rps,aborted,peak_m,cross_m,last_m,"
      "tail_rmse_m,est_error_m,peak_tilt_deg,min_trust,settle_s");
  constexpr float offsets[][2] = {
      {0, 0}, {.005f, .005f}, {-.005f, .005f}, {.005f, 0}, {0, -.005f},
  };
  for (const auto& bias : offsets) {
    int group_settled = 0;
    float group_peak = 0, group_final = 0;
    for (scenario = 0; scenario < 9; ++scenario) {
      height = scenario == 7 ? .155f : scenario == 8 ? .85f : .45f;
      float mul = scenario == 1 ? 2.f : 1.f;
      for (bool specific : {false, true})
        for (int lag : {35, 65, 110})
          for (int yaw : {-135, 23})
            for (int axis : {0, 1, 2})
              for (int loss : {0, 1, 2}) {
                Result r = run(lag, yaw, axis, loss, specific, mul * bias[0], mul * bias[1]);
                ++cases;
                aborted += r.aborted;
                settled += r.settled >= 0;
                group_settled += r.settled >= 0;
                group_peak = fmaxf(group_peak, r.peak);
                group_final = fmaxf(group_final, r.final);
                peak = fmaxf(peak, r.peak);
                residual = fmaxf(residual, r.final);
                printf("%d,%s,%d,%d,%s,%s,%.3f,%.3f,%d,", scenario, specific ? "specific" : "gravity", lag,
                       yaw,
                       axis == 0   ? "x"
                       : axis == 1 ? "y"
                                   : "xy",
                       loss == 0   ? "none"
                       : loss == 1 ? (scenario == 3 ? "q0_34of101" : "q0_25pct")
                                   : "gap120ms",
                       mul * bias[0], mul * bias[1], int(r.aborted));
                if (r.aborted)
                  puts(",,,,,,,");
                else
                  printf("%.6f,%.6f,%.6f,%.6f,%.6f,%.5f,%.4f,%.4f\n", r.peak, r.cross, r.final,
                         sqrtf(r.tail_sq / hz), r.estimate_error, r.peak_tilt, r.min_trust, r.settled);
              }
    }
    fprintf(stderr,
            "base gyro residual (%+.3f,%+.3f) rad/s: %d/972 settled, "
            "max peak %.4f m, max final %.4f m\n",
            bias[0], bias[1], group_settled, group_peak, group_final);
  }
  fprintf(stderr,
          "synthetic XY only: %d cases, %d aborted, %d settled, "
          "max peak %.4f m, max final %.4f m\n",
          cases, aborted, settled, peak, residual);
  return aborted ? 1 : 0;
}
