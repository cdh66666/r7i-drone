#pragma once
#include <stdint.h>

// 双线性变换的二阶 Butterworth。保存低通输出及归一化斜率，改变步长时
// 仍是同一个连续状态，避免在直接型差分方程里切换系数造成瞬态。
struct RateDerivative {
  struct Axis {
    float previous = 0, low = 0, slope = 0;
    float step(float rate, float g, float inv, float scale) {
      const float sum = (2.0f * slope + g * (rate + previous - 2.0f * low)) * inv;
      previous = rate;
      slope = sum - slope;
      low += g * sum;
      return sum * scale;
    }
  } x, y;
  bool primed = false;

  void update(float gx, float gy, float dt, float& dx, float& dy) {
    // 超过正常采样窗口时重建初值，绝不对停采前后的角速度差直接求导。
    if (!primed || !(dt > 0 && dt <= .004f)) {
      x = {gx, gx, 0};
      y = {gy, gy, 0};
      primed = true;
      dx = dy = 0;
      return;
    }
    // 对 60 Hz 预畸变。u <= 0.754，tan(u) 的有理近似，两轴共享。
    const float u = (3.14159265f * 60.0f) * dt, u2 = u * u;
    const float g = u * (105.0f - 10.0f * u2) / (105.0f + u2 * (u2 - 45.0f));
    const float inv = 1.0f / (1.0f + g * (1.41421356f + g));
    const float scale = g / dt;
    dx = x.step(gx, g, inv, scale);
    dy = y.step(gy, g, inv, scale);
  }
};

// 把每段实测角速度按持续时间排队。头部可拆分，保证消费的积分窗口
// 仅比当前窗口落后指定时长，跨过多个采样点也不会丢掉剩余角位移。
class FlowGyroDelay {
  struct Sample { float x, y; uint32_t us; };
  static constexpr unsigned capacity = 40;  // 500 us 最短正常间隔，含两个边界
  unsigned delayUs;
  Sample queue_[capacity]{};
  unsigned head_ = 0, count_ = 0, pending_ = 0;

 public:
  explicit FlowGyroDelay(unsigned us = 18000) : delayUs(us > 18000 ? 18000 : us) {}
  void reset() { head_ = count_ = pending_ = 0; }
  void integrate(float x, float y, uint32_t us, float& ix, float& iy) {
    if (!us) return;
    if (count_ == capacity || us >= delayUs) reset();
    queue_[(head_ + count_) % capacity] = {x, y, us};
    ++count_;
    unsigned consume = pending_ + us > delayUs ? pending_ + us - delayUs : 0;
    pending_ += us - consume;
    // 刚重置时，尚无历史的部分按当时的实际采样积分，不补零。
    float sx = x * (us - consume), sy = y * (us - consume);
    while (consume) {
      Sample& v = queue_[head_];
      const unsigned n = consume < v.us ? consume : v.us;
      sx += v.x * n;
      sy += v.y * n;
      consume -= n;
      v.us -= n;
      if (!v.us) {
        head_ = (head_ + 1) % capacity;
        --count_;
      }
    }
    ix += sx * 1e-6f;
    iy += sy * 1e-6f;
  }
};
