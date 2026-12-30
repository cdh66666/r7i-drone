// Feed the station's actual datagrams through the firmware parser, session
// guard and mixer. This is an algebraic test, not a model of the airframe.
#include <stdio.h>
#include <string.h>

#include "../firmware/r7i_espidf/src/cf_ekf.h"
#include "../firmware/r7i_espidf/src/flight_guard.h"

#define CHECK(expr)                                                          \
  do {                                                                       \
    if (!(expr)) {                                                           \
      fprintf(stderr, "yaw case %s:%d failed: %s\n", name, __LINE__, #expr); \
      return 1;                                                              \
    }                                                                        \
  } while (0)

int main() {
  char name[64] = "init", wire[128] = {};
  int expected = 0, mode = 0, m[4] = {};
  flight::Health h{1, 8, 3, 0, 0, .01f, 3.74f, true};
  flight::Guard guard;
  guard.boot = 42;
  uint32_t ms = 3000;
  CHECK(guard.arm(42, 101, ms, h));
  CfEkfController controller;
  constexpr float dt = .001f;
  controller.s.pz = h.height = .45f;
  // Warm up a motionless hover fixture so the takeoff ramp is complete.
  for (int i = 0; i < 1200; ++i) {
    if (i % 20 == 0) controller.updateTof(.45f);
    if (i % 10 == 0) controller.updateFlow(0, 0, .01f, 0, 0, 1);
    controller.predictImu(0, 0, 1, 0, 0, 0, dt);
    CHECK(!controller.computeMixer(0, 0, 0, 0, 0, dt, m, 0, 0, 1));
  }
  int rows = 0, moving = 0;
  int orientation = 0;
  bool stopped = false;
  while (true) {
    int fields = scanf("%63s %d %d %127s", name, &expected, &mode, wire);
    if (fields == EOF) break;
    CHECK(fields == 4 && !stopped);
    ++rows;
    ms += 20;
    if (mode == 0) {
      CHECK(!strncmp(wire, "STOP=", 5));
      const auto seq = (uint32_t)strtoul(wire + 5, nullptr, 10);
      CHECK(seq > guard.seq);
      guard.stop(seq);
      CHECK(!guard.armed && !guard.cmd.yaw && !guard.cmd.mode && !guard.cmd.thrust);
      stopped = true;
      continue;
    }
    CHECK(!strncmp(wire, "THR=", 4));
    flight::Input in;
    CHECK(flight::decode(wire + 4, in));
    CHECK(guard.accept(in, ms));
    guard.check(ms, h);
    auto cmd = guard.cmd;
    CHECK(guard.armed && cmd.mode == mode);
    CHECK(cmd.roll == 0 && cmd.pitch == 0 && cmd.thrust == 0);
    CHECK((expected ? expected * cmd.yaw > 0 : cmd.yaw == 0));
    CHECK(!controller.computeMixer(0, 0, 0, 0, 0, dt, m, cmd.roll * .001f, cmd.pitch * .001f, cmd.mode,
                                   cmd.yaw * .001f, 0, cmd.cm * .01f));
    for (int demand : m) CHECK(demand >= 0 && demand <= 980);
    const int delta = m[0] - m[1] - m[2] + m[3];
    if (expected) {
      CHECK(m[0] == m[3] && m[1] == m[2] && delta != 0);
      // Either diagonal may correspond to a right turn. Do not infer actual
      // prop directions from simulated commands or assume a physical yaw sign.
      const int relative = expected * (delta > 0 ? 1 : -1);
      if (!orientation) orientation = relative;
      CHECK(relative == orientation);
      ++moving;
    }
    if (!strcmp(name, "q-tap") || !strcmp(name, "e-tap")) {
      printf("%s: command=%d mrad/s, m=[%d,%d,%d,%d], diagonal=%d\n", name, cmd.yaw, m[0], m[1], m[2], m[3],
             delta);
    }
  }
  CHECK(stopped && moving >= 2);
  printf("yaw chain passed: %d radio samples, %d signed differentials, final STOP\n", rows, moving);
}
