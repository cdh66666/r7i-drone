"use strict";
// Body yaw in degrees. The command to the controller is in milliradians per second.
class TurnInput {
  constructor() {
    this.clear();
  }
  static wrap(deg) {
    return ((((deg + 180) % 360) + 360) % 360) - 180;
  }
  clear(message = "") {
    this.downAt = null;
    this.dir = 0;
    this.target = null;
    this.start = NaN;
    this.rate = 0;
    this.message = message;
  }
  press(direction, yaw, now) {
    this.clear();
    if (!Number.isFinite(yaw)) return;
    this.dir = direction;
    this.start = yaw;
    this.downAt = now;
  }
  release(direction, now) {
    if (this.dir !== direction || this.downAt === null) return;
    if (now - this.downAt >= 180) return this.clear();
    // A short tap survives the gap between radio frames. No queued taps.
    this.target = this.start + 10 * direction;
  }
  tick(yaw, now, enabled) {
    if (!enabled || !Number.isFinite(yaw)) {
      this.clear();
      return 0;
    }
    if (!this.dir) return 0;
    const age = now - this.downAt;
    const progress = TurnInput.wrap(yaw - this.start) * this.dir;
    if (age < 0 || (this.target !== null && age >= 1200)) {
      this.clear("点转超时，已归中");
      return 0;
    }
    if ((age < 1300 && progress < -3) || (age > 500 && age < 1300 && progress < 1)) {
      this.clear("航向响应异常，已归中");
      return 0;
    }
    if (this.target === null) return (this.rate = 400 * this.dir);
    const left = 10 - progress;
    if (left <= 0.8) {
      this.clear();
      return 0;
    }
    return (this.rate = this.dir * Math.round(Math.max(75, Math.min(400, 80 * left))));
  }
}
if (typeof module !== "undefined") module.exports = TurnInput;
