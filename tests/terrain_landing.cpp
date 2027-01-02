// 离线验证台阶上方失压、降落换坐标和触地帧计数。
#include "../firmware/r7i_espidf/src/cf_ekf.h"
#include <cstdio>
#include <cstdlib>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "地形检查失败，第 %d 行\n", __LINE__); std::exit(1); } } while (0)

int main() {
  CfEkfController f;
  f.s.pz = .60f;
  int m[4]{};
  auto tick = [&](int mode, float az = 1.f) {
    f.predictImu(0, 0, az, 0, 0, 0, .001f);
    return f.computeMixer(0, 0, 0, 0, 0, .001f, m, 0, 0, mode, 0, 0, .60f);
  };
  for (int i = 0; i < 5000; ++i) {
    if (i % 63 == 0 && i < 4100) f.updateBaro(.58f, .063f);
    if (i % 40 == 0) f.updateTof(i < 4000 ? .60f : .20f, .04f);
    CHECK(!tick(1));
    if (i >= 4000) {
      CHECK(fabsf(f.s.pz-.60f) < .005f && fabsf(f.terrainM()-.40f) < .005f);
      CHECK(f.alt_ref_m_ <= .621f && f.alt_ref_m_ >= .60f);
    }
  }
  CHECK(f.alt_ref_m_ > .61f);
  f.updateBaro(NAN, .063f);
  f.updateBaro(.6f, 0.f);
  f.updateTof(.20f, .04f);
  CHECK(!tick(2));
  CHECK(f.land_active_ && f.terrainM() == 0.f && fabsf(f.s.pz-.20f) < .005f);
  CHECK(f.alt_ref_m_ <= .221f);
  bool stopped = false;
  for (int i = 1; i <= 2000 && !stopped; ++i) {
    if (i % 40 == 0) f.updateTof(fmaxf(.016f, .20f - i*.00022f), .04f);
    stopped = tick(2);
    if (stopped) CHECK(i > 800 && f.tof_prev_z_ < .021f);
  }
  CHECK(stopped && m[0]+m[1]+m[2]+m[3] == 0);
  f.resetFlight();
  CHECK(f.terrainM() == 0.f && !f.land_active_);
  std::puts("台阶上方气压失效、净空降落与停机检查通过");
}
