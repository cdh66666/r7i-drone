// 直接运行机端滤波代码，使用解析信号检查频响、亚采样延迟、复位和数值边界。
#include "../firmware/r7i_espidf/src/cf_ekf.h"
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr, "失败，行 %d，%s\n", __LINE__, #x); std::exit(1); } } while (0)

void frequency(int hz) {
  RateDerivative f;
  const float dt = 1.f / hz;
  constexpr double pi = 3.141592653589793;
  double in = 0, out = 0, cross = 0;
  for (int i = 0; i < hz * 2; ++i) {
    const double arg = 2 * pi * 60 * i / hz;
    const float sample = (float)sin(arg);
    float dx, dy;
    f.update(sample, -sample, dt, dx, dy);
    REQUIRE(dx == -dy && fabs(dx) < 400);
    if (i >= hz) {
      in += sample * sample;
      out += f.x.low * f.x.low;
      cross += sample * f.x.low;
    }
  }
  printf("%d Hz, 60 Hz 增益 %.6f, 同相分量 %.6f\n", hz, sqrt(out/in), cross/in);
  REQUIRE(fabs(sqrt(out/in) - sqrt(.5)) < .0001 && fabs(cross/in) < .0001);
}

int main() {
  for (int hz : {444, 528, 537, 698, 826, 850, 896, 1000}) frequency(hz);
  FlowGyroDelay delay;
  RateDerivative f;
  unsigned t = 0;
  float sumX = 0, sumY = 0;
  // 32 ms 处施加单位阶跃，延迟后的位移只从 50 ms 起累积。
  for (unsigned i = 0; i < 6000; ++i) {
    unsigned us = 500 + (i * 7919u % 2350u);
    if (t < 32000 && t + us > 32000) us = 32000 - t;
    const float rate = t >= 32000 ? 1.f : 0.f;
    float x = 0, y = 0;
    delay.integrate(rate, -2*rate, us, x, y);
    t += us;
    const unsigned end = t > 50000 ? t : 50000;
    const unsigned start = t - us > 50000 ? t - us : 50000;
    REQUIRE(fabs(x - (end - start) * 1e-6) < 1e-8 && y == -2*x);
    sumX += x;
    sumY += y;
    f.update(.75f, -1, us * 1e-6f, x, y);
    REQUIRE(x == 0 && y == 0);
  }
  REQUIRE(sumX > 5 && sumY == -2*sumX);
  delay.reset();
  float dx = 0, dy = 0;
  delay.integrate(0, 0, 1000, dx, dy);
  REQUIRE(dx == 0 && dy == 0);
  f.update(10, -10, .015f, dx, dy);
  REQUIRE(dx == 0 && dy == 0);
  float maxCos = 0, maxComp = 0;
  for (int i = 0; i <= 5000; ++i) {
    CfEkfController c;
    const float a = -1.15f + 2.3f * i / 5000;
    maxCos = fmaxf(maxCos, fabsf(c.tiltCos(a) - cosf(a)));
    const float v = c.s.vbat_filt = 2.65f + 1.70f * i / 5000;
    maxComp = fmaxf(maxComp, fabsf(c.voltageFeedforward(1, v) - powf(3.7f / v, 1.15f)));
  }
  printf("余弦最大绝对误差 %.8g，电压系数最大绝对误差 %.8g\n", maxCos, maxComp);
  REQUIRE(maxCos < .000002f && maxComp < .00002f);
  puts("通过 6000 个不等间隔积分窗口、停采恢复及 5001 点数值扫描");
}
