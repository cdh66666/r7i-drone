// Deterministic 1D sensitivity sweep, not an identified airframe model.
// Build from repo root: c++ -std=c++17 -O1 tests/vertical_extra.cpp -o vertical_extra
// Per-case CSV on stdout. Aggregate summary on stderr. No hardware I/O.
#ifndef R7I_CONTROLLER
#define R7I_CONTROLLER "../firmware/r7i_espidf/src/cf_ekf.h"
#endif
#include R7I_CONTROLLER
#include <initializer_list>
#include <stdio.h>

namespace {
constexpr int hz = 896;
constexpr float dt = 1.f / hz;
constexpr float target = .45f;
constexpr float floor_z = .010f;
constexpr int land_tick = 15 * hz;
constexpr int stop_tick = 26 * hz;
constexpr int no_lift_tick = 3 * hz;

struct Result {
  float lift = -1, peak = 0, min_late = 10, max_late = 0, rms = 0;
  float max_climb = 0, touchdown_v = 0, cut_z = -1, landing_time = -1;
  bool timeout = false, invalid = false;
};

int delay_ticks = 0;
float noise = 0, geBoost = 0, voltage = 3.7f, sag = 0.f;
Result run(float lag, float exponent, float hover, int rate) {
  CfEkfController c;
  c.s.vbat_filt = voltage;
  c.voltageFeedforward(0, voltage);
  float zlag[200] = {};
  Result result;
  int motors[4] = {};
  float z = floor_z, v = 0, a = 0, drive = 0;
  int prev_tof = 0, observations = 0;
  for (int i = 0; i <= stop_tick; ++i) {
    zlag[i % 200] = z;
    const float obs = i >= delay_ticks ? zlag[(i - delay_ticks) % 200] : floor_z;
    const float supply = voltage - sag * drive / hover;
    if (i % 90 == 0) c.voltageFeedforward(0, supply);
    c.predictImu(0, 0, 1 + a / 9.81f, 0, 0, 0, dt);
    // Round-to-nearest millimetre raw range, one conversion per physical
    // period. The sensor clock is independent of the IMU clock.
    if (i == 0 || (i * rate / hz) != ((i - 1) * rate / hz)) {
      c.updateTof(roundf(obs * 1000 + noise * (.60f * sinf(i * .03f) + .40f * sinf(i * .19f))) * .001f,
                  i ? (i - prev_tof) * dt : 1.f / rate);
      prev_tof = i;
    }
    if (i % 9 == 0) c.updateFlow(0, 0, 9 * dt, 0, 0, 1);
    if (result.lift < 0 && c.s.pz >= .08f) result.lift = i * dt;
    // The production guard enters landing here. Score the failed launch only.
    // Do not count an eventual liftoff after the three-second deadline.
    if (i > no_lift_tick && result.lift < 0) {
      result.timeout = true;
      break;
    }
    const bool done = c.computeMixer(0, 0, 0, 0, 0, dt, motors, 0, 0, i < land_tick ? 1 : 2, 0, 0, target);
    for (int m : motors)
      if (m < 0 || m > 980 || (done && m)) result.invalid = true;
    if (done) {
      result.cut_z = z;
      result.landing_time = (i - land_tick) * dt;
      break;
    }
    // Normalized collective at nominal voltage. The assumed hover value
    // absorbs mass, battery and prop differences; no inferred motor RPM.
    const float u = .25f * (motors[0] + motors[1] + motors[2] + motors[3]);
    drive += dt / (lag + dt) * (u - drive);
    a = 9.81f * (powf(drive * powf(supply / 3.7f, 1.15f) / hover, exponent) *
                     (1.0f + geBoost * expf(-(z - floor_z) / .08f)) -
                 1.f) -
        .4f * v;
    v += dt * a;
    z += dt * v;
    if (!isfinite(z) || !isfinite(c.s.pz) || !isfinite(c.s.vz)) {
      result.invalid = true;
      break;
    }
    if (z < floor_z) {
      if (result.lift >= 0 && result.touchdown_v == 0) result.touchdown_v = v;
      z = floor_z;
      v = 0;
    }
    if (i < land_tick) {
      result.peak = fmaxf(z, result.peak);
      result.max_climb = fmaxf(v, result.max_climb);
      if (i >= 10 * hz) {
        result.min_late = fminf(z, result.min_late);
        result.max_late = fmaxf(z, result.max_late);
        result.rms += (z - target) * (z - target);
        ++observations;
      }
    }
  }
  result.rms = observations ? sqrtf(result.rms / observations) : -1;
  return result;
}
}  // namespace

int main() {
  // ToF delay in ms, near-ground thrust gain, supply, load sag, noise in mm.
#ifdef R7I_LOW_VOLTAGE_STUDY
  // Sensitivity only. The model lacks measured cell impedance or an ESC brownout model.
  constexpr float trials[][5] = {{20, 0, 3.001f, .06f, 0}, {20, 0, 3.001f, .12f, 0}, {20, 0, 3.20f, .06f, 0},
                                 {20, 0, 3.20f, .12f, 0},  {20, 0, 3.41f, .06f, 0},  {20, 0, 3.41f, .12f, 0},
                                 {20, 0, 3.45f, .06f, 0},  {20, 0, 3.45f, .12f, 0}};
#else
  constexpr float trials[][5] = {
      {20, 0, 3.7f, 0, 0},        {40, 0, 3.7f, 0, 0},     {0, .08f, 3.7f, 0, 0},
      {20, .08f, 3.7f, 0, 0},     {40, .08f, 3.7f, 0, 0},  {20, .08f, 3.5f, .06f, 0},
      {20, .08f, 4.15f, .06f, 0}, {20, 0, 3.5f, .06f, 10}, {40, .08f, 3.5f, .12f, 0}};
#endif
  puts(
      "delay_ms,ground_gain,voltage,sag,noise_mm,lag_ms,power,hover_pm,tof_hz,timeout,lift_s,peak_m,climb_"
      "mps,late_min_m,late_max_m,late_rmse_m,touchdown_mps,cut_m,land_s");
  int failed = 0;
  for (const auto& trial : trials) {
    delay_ticks = (int)roundf(trial[0] * .001f * hz);
    geBoost = trial[1];
    voltage = trial[2];
    sag = trial[3];
    noise = trial[4];
    int cases = 0, timeouts = 0, bad = 0;
    float worst_peak = 0, worst_rms = 0, max_impact = 0;
    for (int ms : {20, 50, 80})
      for (float n : {1.f, 2.f})
        for (int eq : {430, 480, 520, 560, 600, 620})
          for (int tof : {25, 50}) {
            const auto r = run(ms * .001f, n, float(eq), tof);
            ++cases;
            timeouts += r.timeout;
            worst_peak = fmaxf(worst_peak, r.peak);
            worst_rms = fmaxf(worst_rms, r.rms);
            max_impact = fmaxf(max_impact, -r.touchdown_v);
            // Structural failures only. A timeout or overshoot is reported,
            // never interpreted as flight approval or masked by the aggregate.
            if (r.invalid || (!r.timeout && (r.landing_time <= 0 || r.rms < 0))) ++bad;
            printf("%.0f,%.2f,%.3f,%.2f,%.0f,", trial[0], geBoost, voltage, sag, noise);
            printf("%d,%.0f,%d,%d,%d,%.4f,%.5f,%.5f,", ms, n, eq, tof, int(r.timeout), r.lift, r.peak,
                   r.max_climb);
            if (r.timeout)
              puts(",,,,,");
            else
              printf("%.5f,%.5f,%.5f,%.5f,%.5f,%.4f\n", r.min_late, r.max_late, r.rms, r.touchdown_v, r.cut_z,
                     r.landing_time);
          }
    fprintf(stderr,
            "synthetic only: %d cases, %d no-lift, %d invalid, peak %.4fm, "
            "worst late RMSE %.4fm, max impact %.4fm/s\n",
            cases, timeouts, bad, worst_peak, worst_rms, max_impact);
    failed += bad + timeouts;
  }
  return failed ? 1 : 0;
}
