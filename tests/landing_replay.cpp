// Native, no devices. Run from the repository root, optionally passing the
// archived V2.4 CSV path. The replay holds the recorded trajectory fixed.
// It verifies the command transition and latch, not the resulting flight.
#include "../firmware/r7i_espidf/src/cf_ekf.h"
#include <initializer_list>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x)                                           \
  do {                                                     \
    if (!(x)) {                                            \
      fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); \
      exit(1);                                             \
    }                                                      \
  } while (0)

namespace {
constexpr float dt = .001f;
constexpr float rad = 3.14159265f / 180.0f;
struct Row {
  int ms, range_ms, mode, fault, range, seq, mean4, effective;
  float z, vb, roll, pitch, ax, ay, az;
};

int read(const char* path, Row* rows, int capacity) {
  FILE* file = fopen(path, "r");
  CHECK(file);
  char line[1024];
  CHECK(fgets(line, sizeof line, file));
  CHECK(strstr(line,
               "ms,dtUs,execUs,pxMm,pyMm,altEst,roll,pitch,vb,thr,yaw,flowSeq,tofSeq,"
               "fdx,fdy,fq,trustPct,eff,hov,arm,fault,boot,seq,axMg,ayMg,azMg,gxMdps,gyMdps,"
               "gzMdps,m0,m1,m2,m3,imuAge,flowAge,tofAge,rangeMm,altCm"));
  int n = 0;
  while (fgets(line, sizeof line, file)) {
    CHECK(n < capacity);
    double a[38];
    char* p = line;
    for (int i = 0; i < 38; ++i) {
      char* end = nullptr;
      a[i] = strtod(p, &end);
      CHECK(p != end && isfinite(a[i]) && (i == 37 || *end == ','));
      p = end + 1;
    }
    CHECK(a[21] == 1380305173 && (n == 0 || a[0] > rows[n - 1].ms));
    // V2.4 publishes body angles while IMU data remain in the PCB basis.
    rows[n++] = {int(a[0]),
                 int(a[0] - a[35]),
                 int(a[18]),
                 int(a[20]),
                 int(a[36]),
                 int(a[12]),
                 int(a[29] + a[30] + a[31] + a[32]),
                 int(a[17]),
                 float(a[5] * .001),
                 float(a[8] * .001),
                 float(-a[7] * rad),
                 float(-a[6] * rad),
                 float(a[23] * .001),
                 float(a[24] * .001),
                 float(a[25] * .001)};
  }
  fclose(file);
  return n;
}

int total(const int* m) { return m[0] + m[1] + m[2] + m[3]; }

void replay(const char* path) {
  Row rows[300];
  const int n = read(path, rows, 300);
  int k = 1;
  while (k < n && rows[k].mode != 2) ++k;
  CHECK(k < n && rows[k - 1].mode == 1 && rows[k].fault == 1);
  const Row& pre = rows[k - 1];
  const Row& entry = rows[k];
  CHECK(pre.seq == entry.seq && entry.z == pre.z && pre.effective == 560);
  CfEkfController f;
  int m[4] = {};
  int stamp = 0;
  for (int i = 0; i < k; ++i) {
    const Row& r = rows[i];
    if (i && r.seq == rows[i - 1].seq) continue;
    f.s.roll = r.roll;
    f.s.pitch = r.pitch;
    f.updateTof(r.range * .001f, i ? .001f * (r.range_ms - stamp) : .04f);
    stamp = r.range_ms;
  }
  CHECK(fabsf(f.s.pz - pre.z) < .003f);
  // The black box does not contain the integrator. Infer it at transfer
  // from logged effective throttle, goal and the reconstructed vertical PD.
  f.s.pz = pre.z;
  f.s.vbat_filt = pre.vb;
  f.voltageFeedforward(0, pre.vb);
  f.hover_prev_ = true;
  f.takeoff_ramp_ = 1;
  f.alt_ref_m_ = .45f;
  f.hover_thr_est_ = (pre.effective - 220.f * (.45f - pre.z)) / (1.f - .2f * f.s.vz);
  CHECK(!f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 1));
  const float before = total(m) * .25f;
  CHECK(fabsf(before - pre.mean4 * .25f) < 2.0f);
  int next_range = k;
  while (next_range < n && rows[next_range].seq == pre.seq) ++next_range;
  int next_imu = k, first_hit = 0, stop = 0, last[4] = {};
  float first = 0, max_after_hit = 0;
  for (int ms = entry.ms; ms <= rows[n - 1].ms; ms++) {
    if (next_range < n && ms >= rows[next_range].range_ms) {
      const Row& r = rows[next_range];
      f.updateTof(r.range * .001f, .001f * (r.range_ms - stamp));
      stamp = r.range_ms;
      do {
        ++next_range;
      } while (next_range < n && rows[next_range].seq == r.seq);
    }
    if (next_imu < n && ms >= rows[next_imu].ms) {
      const Row& r = rows[next_imu++];
      // Sparse 50 Hz samples cannot reconstruct the rate loop. Replay the
      // measured accelerations once and restore recorded attitude instead.
      f.predictImu(r.ax, r.ay, r.az, 0, 0, 0, dt);
      f.s.roll = r.roll;
      f.s.pitch = r.pitch;
      f.s.vbat_filt = r.vb;
      f.voltageFeedforward(0, r.vb);
      if (!first_hit && r.az > 1.6f && r.range <= 20) first_hit = r.ms;
    }
    memcpy(last, m, sizeof last);
    bool done = f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 2);
    float cmd = total(m) * .25f;
    if (ms == entry.ms) first = cmd;
    CHECK(cmd <= before + .01f);
    if (first_hit) {
      for (int j = 0; j < 4; j++) CHECK(m[j] <= last[j]);
      max_after_hit = fmaxf(max_after_hit, cmd);
    }
    if (done) {
      stop = ms;
      CHECK(!total(m));
      break;
    }
  }
  printf(
      "Fixed-input replay: original %.2f -> %.2f, candidate %.2f -> %.2f permille. "
      "First shock %d ms, candidate zero %d ms, after-shock max %.2f.\n",
      pre.mean4 * .25, entry.mean4 * .25, before, first, first_hit, stop, max_after_hit);
  CHECK(fabsf(before - first) <= 1.f);
  CHECK(first_hit == 1857474 && stop > first_hit && stop - first_hit <= 65);
  CHECK(stop < 1857555);  // first visible return to a higher range in this record
}

void negativeCases() {
  for (int kind : {0, 1, 2, 3}) {
    CfEkfController f;
    int m[4] = {};
    f.s.pz = .060f;
    for (int i = 0; i < 1200; ++i) {
      if (i % 40 == 0) f.updateTof(.060f, .040f);
      CHECK(!f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 1));
    }
    CHECK(!f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 2));
    for (int i = 0; i < 150; ++i) {
      // 0: close reading plus shock, with no second fresh observation.
      // 1: shock alone. 2: two near returns without impact.
      // 3: interrupted pair, separated by a normal-height measurement.
      if (i == 20) f.updateTof(kind == 1 ? .06f : .015f, .040f);
      if (i == 60 && kind >= 2) f.updateTof(kind == 2 ? .014f : .06f, .040f);
      if (i == 100 && kind == 3) f.updateTof(.014f, .040f);
      f.predictImu(0, 0, i == 25 && kind != 2 ? 2.1f : 1.f, 0, 0, 0, dt);
      CHECK(!f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 1));
      CHECK(f.land_active_);
    }
    CHECK(total(m) > 4 * 300);
  }
}

void transferAndLoss() {
  for (float v : {-.45f, -.1f, 0.f, .1f, .45f}) {
    CfEkfController f;
    int m[4] = {};
    f.s.pz = .138f;
    f.updateTof(.138f);
    f.s.vz = f.tof_vz_ = v;
    f.takeoff_ramp_ = 1;
    f.alt_ref_m_ = .45f;
    f.hover_prev_ = true;
    f.hover_thr_est_ = 492;
    CHECK(!f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 1));
    const int prior = total(m);
    CHECK(!f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 2));
    CHECK(total(m) <= prior && total(m) >= prior - 4);
    // Range failure has priority even during a transfer. Once falling back,
    // neither a later observation nor another hover packet may cancel it.
    f.invalidateTof();
    int prev = total(m);
    bool done = false;
    for (int j = 0; j <= 2000 && !done; j++) {
      if (j % 40 == 0) f.updateTof(.40f);
      done = f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 1);
      CHECK(total(m) <= prev);
      prev = total(m);
    }
    CHECK(done && !total(m));
  }
}

void reboundDoesNotRestoreDrive() {
  CfEkfController f;
  int m[4] = {};
  f.s.pz = .055f;
  f.updateTof(.055f);
  f.takeoff_ramp_ = 1;
  f.alt_ref_m_ = .45f;
  f.hover_prev_ = true;
  CHECK(!f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 1));
  // First near sample alone, followed by a second one 40 ms later.
  for (int i = 0; i <= 80; i++) {
    if (i == 40 || i == 80) f.updateTof(.014f, .040f);
    CHECK(!f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 2));
  }
  bool done = false;
  for (int j = 0; j < 65 && !done; j++) {
    int last[4];
    memcpy(last, m, sizeof m);
    f.predictImu(0, 0, j == 0 ? 2.1f : 1.f, 0, 0, 0, dt);
    if (j == 30) f.updateTof(.064f, .030f);
    float rate = j % 2 ? .9f : -.9f;
    done = f.computeMixer(0, 0, 750, rate, -rate, dt, m, .15f, -.12f, 1, .4f, .3f);
    for (int k = 0; k < 4; k++) CHECK(m[k] <= last[k]);
  }
  CHECK(done && !total(m));
}

// A synthetic interrupted launch with the same simple motor model used in
// vertical.cpp. The descent starts on the way up, not after 15 s of hover.
void interrupted() {
  int cases = 0;
  float max_step = 0, max_peak = 0, max_impact = 0, highest_cut = 0;
  for (float lag : {.020f, .050f, .080f})
    for (float power : {1.f, 2.f})
      for (float hover : {430.f, 480.f, 520.f, 560.f, 600.f, 620.f})
        for (int period : {20, 40}) {
          CfEkfController f;
          int m[4] = {};
          float z = .010f, v = 0, drive = 0, acceleration = 0, prior = 0;
          bool land = false, stopped = false, touched = false;
          for (int i = 0; i < 8000; ++i) {
            f.predictImu(0, 0, 1 + acceleration / 9.81f, 0, 0, 0, dt);
            if (i % period == 0) f.updateTof(roundf(z * 1000) * .001f, period * dt);
            const bool switch_now = !land && f.s.pz >= .138f;
            if (switch_now) land = true;
            bool done = f.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, land ? 2 : 1);
            const float out = .25f * total(m);
            if (switch_now) max_step = fmaxf(max_step, fabsf(out - prior));
            if (done) {
              stopped = true;
              CHECK(land && out == 0);
              highest_cut = fmaxf(highest_cut, z);
              break;
            }
            prior = out;
            drive += dt / (lag + dt) * (out - drive);
            acceleration = 9.81f * (powf(drive / hover, power) - 1) - .4f * v;
            v += acceleration * dt;
            z += v * dt;
            max_peak = fmaxf(max_peak, z);
            if (z < .01f) {
              if (land && !touched) {
                max_impact = fmaxf(max_impact, -v);
                touched = true;
              }
              z = .01f;
              v = 0;
            }
          }
          CHECK(stopped);
          ++cases;
        }
  printf(
      "Interrupted climb, %d synthetic cases: max entry change %.2f permille, "
      "max peak %.4f m, max impact %.4f m/s, highest cutoff %.4f m.\n",
      cases, max_step, max_peak, max_impact, highest_cut);
  // Regression against the same simplified test with cfa3b42 (0.2931 m,
  // 0.9592 m/s). These bounds are not physical acceptance criteria.
  CHECK(max_step <= 1.f && highest_cut < .05f && max_peak < .294f && max_impact < .96f);
}
}  // namespace

int main(int argc, char** argv) {
  replay(argc > 1 ? argv[1] : "docs/validation/flight-v24-155258/bb_1380305173_2_1904172.csv");
  negativeCases();
  transferAndLoss();
  reboundDoesNotRestoreDrive();
  interrupted();
  puts("PASS: recorded handover, terminal latch, false-contact checks and interrupted climbs.");
}
