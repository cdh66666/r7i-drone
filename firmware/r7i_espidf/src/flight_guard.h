#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <errno.h>
#include <math.h>

namespace flight {
// Pre-arm only. Match the station's whole-millivolt telemetry resolution.
constexpr int kStartAboveMv = 3000;
constexpr int kStartMaxMv = 4230;
inline int milliVolts(float volts) {
  return isfinite(volts) && volts > 0 && volts < 10.0f ? (int)lrintf(volts * 1000.0f) : 0;
}

enum Fault { NONE, LINK, TILT, IMU, RANGE, DRIVE, INVALID_STATE, FLOW };
struct Health {
  uint32_t imuAge = UINT32_MAX, tofAge = UINT32_MAX, flowAge = UINT32_MAX;
  float roll = 0, pitch = 0, height = 0, battery = 0;
  bool drive = false;
  bool ready() const {
    const int mv = milliVolts(battery);
    return drive && imuAge <= 15 && tofAge <= 150 && flowAge <= 120 && fabsf(roll) < 0.2617994f &&
           fabsf(pitch) < 0.2617994f && height >= 0 && height < 0.060f && mv > kStartAboveMv &&
           mv <= kStartMaxMv;
  }
};

// An aircraft already 8 cm above the ground must not satisfy takeoff
// detection simply by arming. Count fresh exposures, never control ticks.
struct LiftWatch {
  bool lifted = false, previous = false;
  uint32_t lastUs = 0;
  void observe(uint32_t us, float raw, float estimated) {
    if (lifted || us == lastUs) return;
    const bool high = raw >= 0.08f && estimated >= 0.08f;
    if (previous && high && us - lastUs <= 85000) lifted = true;
    previous = high;
    lastUs = us;
  }
  bool acceptRange(float raw) const { return raw > 0 || (!lifted && raw == 0); }
};

struct Input {
  int thrust = 0, roll = 0, pitch = 0, mode = 0, yaw = 0, cm = 45;
  uint32_t seq = 0, frame = 0, boot = 0;
};

// THR=v,r,p,h,y,cm,armSeq,frame,boot. No missing/defaulted fields.
inline bool decode(const char* p, Input& out, bool coordinates = false) {
  const long lo[] = {0, -1000, -1000, 0, -800, 15, 1, 1, 1};
  const long hi[] = {750, 1000, 1000, 2, 800, 150, 2147483647, 2147483647, 2147483647};
  long a[9];
  for (int i = 0; i < 9; ++i) {
    if ((*p < '0' || *p > '9') && *p != '-') return false;
    char* e = nullptr;
    errno = 0;
    a[i] = strtol(p, &e, 10);
    if (errno || e == p || a[i] < lo[i] || a[i] > hi[i] || *e != (i == 8 ? '\0' : ',')) return false;
    p = e + 1;
  }
  // 仅路线 A 的悬停帧允许 ±1000 的坐标；手飞倾角按原 ±150 mrad 边界拒绝越界输入。
  if (!(coordinates && a[3] == 1) && (labs(a[1]) > 150 || labs(a[2]) > 150)) return false;
  out = {(int)a[0], (int)a[1],      (int)a[2],      (int)a[3],     (int)a[4],
         (int)a[5], (uint32_t)a[6], (uint32_t)a[7], (uint32_t)a[8]};
  return true;
}

// All accesses on the ESP are serialized by a short portMUX. Never perform I/O under it.
struct Guard {
  Input cmd{};
  bool armed = false;
  uint32_t boot = 0, seq = 0, last = 0;
  Fault fault = NONE;
  bool returning = false;
  uint32_t returnDescent = 0;

  void stop(uint32_t requested = 0, Fault why = NONE) {
    if (requested > seq)
      seq = requested;
    else if (!requested || armed)
      ++seq;
    armed = false;
    returning = false;
    returnDescent = 0;
    cmd = Input{};
    last = 0;
    fault = why;
  }
  bool arm(uint32_t nonce, uint32_t id, uint32_t now, const Health& h) {
    if (armed || !boot || nonce != boot || now < 2000 || id <= seq || id > 2147483647 || fault != NONE ||
        !h.ready())
      return false;
    cmd = Input{};
    last = now;
    seq = id;
    armed = true;
    return true;
  }
  bool accept(const Input& in, uint32_t now) {
    if (!armed || in.boot != boot || in.seq != seq || in.frame <= cmd.frame || (int32_t)(now - last) > 500)
      return false;
    if (in.mode && in.thrust) return false;
    if (cmd.mode == 2) {  // normal heartbeats cannot cancel a forced descent
      last = now;
      cmd.frame = in.frame;
      return true;
    }
    if (cmd.mode == 1 && !in.mode) return false;
    if (!cmd.mode && cmd.thrust && in.mode == 1) return false;
    if (in.mode == 2 && !cmd.mode && !cmd.thrust) {
      stop();
      return false;
    }
    cmd = in;
    last = now;
    if (cmd.mode == 2) cmd.roll = cmd.pitch = cmd.yaw = 0;
    return true;
  }
  void check(uint32_t now, const Health& h, bool onboardAutonomous = false) {
    if (!armed) return;
    if (!h.drive) return stop(0, DRIVE);
    if (h.imuAge > 15) return stop(0, IMU);
    if (!isfinite(h.roll + h.pitch + h.height)) return stop(0, INVALID_STATE);
    if (fabsf(h.roll) > 1.13f || fabsf(h.pitch) > 1.13f) return stop(0, TILT);
    // Silence is not an explicit STOP. The link cannot restart travel after
    // expiry. Only an already airborne hover may enter a bounded descent.
    int32_t age = (int32_t)(now - last);
    if (age > 500) {
      // #049 只有已离地、测距和光流仍新鲜时才允许断链返航。
      // 返航占用的时间不能吃掉降落窗口，也不能刷新无线时间戳让旧指令重新生效。
      if (onboardAutonomous && cmd.mode == 1 && h.height >= 0.08f && age <= 60000 &&
          h.tofAge <= 550 && h.flowAge <= 350) {
        returning = true;
        if (fault == NONE) fault = LINK;
        cmd.roll = cmd.pitch = cmd.yaw = 0;
        return;
      }
      if (returning) {
        if (!returnDescent) returnDescent = now;
        if (now - returnDescent > 10000) return stop(0, LINK);
      } else if (!cmd.mode || (cmd.mode == 1 && h.height < 0.08f) || age > 10500) {
        return stop(0, LINK);
      }
      if (cmd.mode == 1 && (h.tofAge > 550 || h.flowAge > 350)) fault = h.tofAge > 550 ? RANGE : FLOW;
      if (fault == NONE) fault = LINK;
      cmd.mode = 2;
      cmd.roll = cmd.pitch = cmd.yaw = 0;
    }
    if (cmd.mode == 1 && (h.tofAge > 550 || h.flowAge > 350)) {
      fault = h.tofAge > 550 ? RANGE : FLOW;
      cmd.mode = 2;
      cmd.roll = cmd.pitch = cmd.yaw = 0;
    }
  }
};
}  // namespace flight
