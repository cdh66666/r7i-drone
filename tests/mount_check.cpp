// No radio or actuators. Use the actual PMW, IMU and M1..4 paths.
// These test vectors are raw counter signs, not already-aligned velocities.
#include "../firmware/r7i_espidf/src/mounted_frame.h"
#include <stdio.h>
#include <stdlib.h>
#include <initializer_list>
#define CHECK(x)                                                         \
  do {                                                                   \
    if (!(x)) {                                                          \
      fprintf(stderr, "mount check failed line %d: %s\n", __LINE__, #x); \
      exit(1);                                                           \
    }                                                                    \
  } while (0)

struct Fixture {
  R7iMountedController f;
  int out[4] = {};
  float dt = .001f;
  int right() const { return out[0] + out[2] - out[1] - out[3]; }
  int noseUp() const { return out[0] + out[1] - out[2] - out[3]; }
  void step(int i, float height, int dx, int dy, int quality, float roll = 0, float pitch = 0) {
    f.predictImu(0, 0, 1, 0, 0, 0, dt);
    if (i % 40 == 0) f.updateTof(height, .04f);
    if (i % 10 == 9) f.observePmw(dx, dy, .01f, 0, 0, quality);
    CHECK(!f.mixBody(0, 0, 0, dt, out, roll, pitch, 1, 0, 0, .45f));
  }
  void warm(float height) {
    f.reset();
    f.s.pz = height;
    f.resetFlight();
    for (int i = 0; i < 1200; i++) step(i, height, 0, 0, height > .04f ? 130 : 0);
  }
};

int main() {
  for (int sign : {-1, 1}) {
    Fixture a, b;
    a.warm(.13f);
    b.warm(.13f);
    for (int i = 0; i < 230; i++) {
      a.step(i, .13f, sign * 12, 0, 145);
      b.step(i, .13f, 0, sign * 10, 145);
    }
    auto side = a.f.bodyState(), along = b.f.bodyState();
    CHECK(sign * side.py > .03f && fabsf(side.px) < .001f);
    CHECK(sign * along.px < -.025f && fabsf(along.py) < .001f);
    CHECK(sign * a.right() < 0 && abs(a.noseUp()) <= 2);
    CHECK(sign * b.noseUp() < 0 && abs(b.right()) <= 2);
    a.warm(.15f);
    b.warm(.15f);
    a.step(0, .15f, 0, 0, 160, sign * .060f, 0);
    b.step(0, .15f, 0, 0, 160, 0, sign * .060f);
    // 首毫秒检查连续目标方向，允许电机差分尚小于整数分辨率。
    CHECK(-a.f.target_native_pitch * sign > 0 && -b.f.target_native_roll * sign > 0);
    CHECK(a.right() * sign >= 0 && b.noseUp() * sign >= 0);
    for (int i = 1; i < 20; ++i) {
      a.step(i, .15f, 0, 0, 160, sign * .060f, 0);
      b.step(i, .15f, 0, 0, 160, 0, sign * .060f);
    }
    CHECK(a.right() * sign > 0 && abs(a.noseUp()) <= 2);
    CHECK(b.noseUp() * sign > 0 && abs(b.right()) <= 2);
    Fixture c;
    c.warm(.15f);
    for (int i = 0; i < 1000; i++) c.f.predictImu(0, 0, 1, 0, 0, -sign * 1.57079633f, .001f);
    c.f.updateFlow(0, 0, 1, 0, 0, 0);
    for (int i = 0; i < 300; i++) c.step(i, .15f, 0, -7, 150);
    const auto v = c.f.bodyState();
    CHECK(sign * v.py > .05f && fabsf(v.px) < .002f);
    CHECK(c.noseUp() > 0 && abs(c.right()) <= 2);
  }
  // Observed signature: left-forward travel before 40 mm. A bad frame or pad
  // reading alone must never give the outer loop directional authority.
  for (float h : {.008f, .014f, .030f, .040f, .13f}) {
    Fixture r;
    r.warm(h);
    for (int i = 0; i < 200; i++) r.step(i, h, -14, -4, 160);
    printf("z %.0f mm: right differential %d, nose-up differential %d\n", h * 1000, r.right(), r.noseUp());
    if (h <= .015f)
      CHECK(!r.right() && !r.noseUp());
    else
      CHECK(r.right() > 0 && r.noseUp() >= 0);
    if (h < .04f) CHECK(abs(r.right()) <= 24);
  }
  Fixture invalid;
  invalid.warm(.03f);
  for (int i = 0; i < 220; i++) invalid.step(i, .03f, -300, 0, 0);
  CHECK(!invalid.right() && !invalid.noseUp());
  // Brake a leftward raw frame without a spurious response to a pure rotation.
  R7iMountedController rot;
  rot.s.pz = .2f;
  const float rate = 2.0f * rot.THETAPIX / (rot.NPIX * .01f * rot.OMEGA_FACTOR);
  rot.observePmw(2, 2, .01f, rate, rate, 150);
  CHECK(hypotf(rot.s.vx, rot.s.vy) < .0001f);
  puts("PASS: raw board axes, pilot signs, 90 degree turns, early braking and rejection");
}
