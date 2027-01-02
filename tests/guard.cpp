#include "../firmware/r7i_espidf/src/flight_guard.h"
#define CHECK(x)                                     \
  do {                                               \
    if (!(x)) {                                      \
      fprintf(stderr, "failed line %d\n", __LINE__); \
      return 1;                                      \
    }                                                \
  } while (0)
#include <stdio.h>
#include <initializer_list>
using namespace flight;
int main() {
  Health h = {1, 35, 12, 0, 0, 0.01f, 3.74f, true};
  for (int mv : {0, 2999, 3000, 3001, 3110, 3412, 3449, 3450, 4230, 4231}) {
    Health test = h;
    test.battery = mv / 1000.f;
    Guard isolated;
    isolated.boot = 5;
    CHECK(isolated.arm(5, 1, 3000, test) == (mv > 3000 && mv <= 4230));
    if (isolated.armed) {
      test.battery = 2.99f;
      isolated.check(3010, test);
      CHECK(isolated.armed);  // A preflight check must not act as a midair cut.
    }
  }
  LiftWatch lift;
  CHECK(lift.acceptRange(0.0f));
  lift.observe(1000, .3f, .09f);
  lift.observe(1000, .3f, .09f);
  CHECK(!lift.lifted);
  lift.observe(21000, .02f, .09f);
  lift.observe(41000, .1f, .08f);
  CHECK(!lift.lifted);
  lift.observe(241000, .11f, .09f);
  CHECK(!lift.lifted);
  lift.observe(261000, .12f, .1f);
  CHECK(lift.lifted && !lift.acceptRange(0.0f) && lift.acceptRange(.01f));
  Health elevated = h;
  elevated.height = .09f;
  CHECK(!elevated.ready());
  Guard g;
  g.boot = 900;
  Input a;
  const char* invalid[] = {"1",
                           "0,0,0,1,0,45,1,2",
                           "0,0,0,1,0,45,1,2,900x",
                           "0,0,0,1,0,45,1,2,2147483648",
                           "0,-151,0,1,0,45,1,2,900",
                           "0,0,0,1,0,45,1,2,0"};
  for (auto packet : invalid) CHECK(!decode(packet, a));
  CHECK(decode("0,-1000,1000,1,0,45,1,2,900", a, true));
  CHECK(!decode("0,-1001,0,1,0,45,1,2,900", a, true));
  CHECK(!decode("0,0,151,0,0,45,1,2,900", a, true));
  CHECK(!g.arm(899, 1, 4000, h));
  CHECK(!g.arm(900, 1, 1000, h));
  CHECK(g.arm(900, 1, 4000, h));
  CHECK(decode("0,0,0,2,0,45,1,2,900", a));
  CHECK(!g.accept(a, 4020) && !g.armed);
  CHECK(g.arm(900, 3, 4100, h));
  CHECK(!g.accept(a, 4110));
  CHECK(decode("0,60,-60,1,100,45,3,1,900", a));
  CHECK(g.accept(a, 4120));
  CHECK(!g.accept(a, 4130));
  a.frame++;
  a.mode = 0;
  CHECK(!g.accept(a, 4140));
  h.tofAge = 181;
  g.check(4150, h);
  CHECK(g.cmd.mode == 2 && g.fault == RANGE);
  a.frame++;
  a.mode = 1;
  CHECK(g.accept(a, 4160) && g.cmd.mode == 2);
  g.check(4690, h);
  CHECK(g.armed && g.fault == RANGE && g.cmd.yaw == 0 && g.cmd.mode == 2);
  g.check(15000, h);
  CHECK(!g.armed && g.fault == LINK && g.cmd.mode == 0);
  g.stop(6);
  h.tofAge = 30;
  CHECK(!g.arm(900, 5, 4800, h));
  CHECK(g.arm(900, 7, 4810, h));
  CHECK(g.cmd.mode == 0 && !g.cmd.thrust);
  h.imuAge = 30;
  g.check(4830, h);
  CHECK(!g.armed && g.fault == IMU);
  g.stop(9);
  h.imuAge = 1;
  CHECK(g.arm(900, 10, 19000, h));
  a.seq = 10;
  a.mode = 1;
  a.frame = 1;
  CHECK(g.accept(a, 19020));
  h.height = 0.45f;
  g.check(19521, h);
  CHECK(g.armed && g.cmd.mode == 2 && !g.cmd.pitch && g.fault == LINK);
  a.frame = 2;
  CHECK(!g.accept(a, 19522));
  g.stop(11);
  CHECK(!g.armed && !g.cmd.mode);
  h.height = 0.01f;
  CHECK(g.arm(900, 12, 20000, h));
  g.check(20501, h);
  CHECK(!g.armed);
  // 长返航时丢光流也必须降落，不能因命令年龄已超过普通模式上限而在空中立即切断。
  g.stop(14);
  CHECK(g.arm(900, 15, 22000, h));
  a.seq = 15;
  CHECK(g.accept(a, 22020));
  h.height = .45f;
  g.check(23000, h, true);
  CHECK(g.armed && g.cmd.mode == 1 && g.fault == LINK);
  h.flowAge = 351;
  g.check(36000, h, true);
  CHECK(g.armed && g.cmd.mode == 2 && g.fault == FLOW);
  a.frame++;
  CHECK(!g.accept(a, 36001));
  g.check(46001, h, true);
  CHECK(!g.armed);
  puts("PASS command framing, arm, idle landing, stale commands, loss, lockout");
}
