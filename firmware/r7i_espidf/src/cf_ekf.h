#pragma once
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize("O2")
#endif
#include <math.h>
#include <stdint.h>

// Complementary IMU/flow observer and cascaded controller for R7i.
// - Outlier/quality weighting within valid measurement windows.
// - Physical PMW3901 model: Npix=30, thetapix=4.2 deg, omegaFactor=1.25 (Crazyflie mm_flow.c)
// - Continuous battery voltage feedforward: thr *= (3.7 / vbat)^1.15
struct CfState {
  float px = 0, py = 0, pz = 0;        // Local horizontal basis. Published X forward, Y right, Z up (m)
  float vx = 0, vy = 0, vz = 0;        // Velocity (m/s)
  float roll = 0, pitch = 0, yaw = 0;  // Attitude (rad)
  float gx_bias = 0, gy_bias = 0, gz_bias = 0;  // Online 3-axis gyro bias (rad/s)
  float dob_r = 0, dob_p = 0;                   // Disturbance observer trim (rad)
  float vbat_filt = 3.7f;                       // Filtered battery voltage (V)
};

class CfEkfController {
 public:
  enum class HorizontalBasis { ForwardRight, RightForward };
  explicit CfEkfController(HorizontalBasis basis = HorizontalBasis::ForwardRight) : basis_(basis) {}
  // Crazyflie FlowDeck v2 physical constants (mm_flow.c)
  static constexpr float NPIX = 30.0f;
  static constexpr float THETAPIX = 4.2f * 3.14159265f / 180.0f;  // 0.07330 rad
  static constexpr float OMEGA_FACTOR = 1.25f;
  static constexpr float G = 9.81f;

  // V5.1-iot (回归 V4.9-rock 0.19° 黄金纯悬停刚度 + 无停顿电梯起步 + 机载 TinyJEPA v2 建图与无撞返航)
  float kp_pos = 2.25f;
  float ki_pos = 0.0f;
  float kp_vel = 13.8f * (3.14159265f / 180.0f);
  float ki_vel = 3.2f * (3.14159265f / 180.0f);
  float kp_att = 7.8f;
  float kp_att_p = 8.0f;
  float kp_rate = 0.42f, ki_rate = 0.16f, kd_rate = 0.0160f;

  CfState s;

  // The mounted IMU's internal Z is left-positive (hand test, 2026-12-30).
  // Navigation, pilot input and published heading use clockwise/right positive.
  static constexpr float yawRight(float nativeRate) { return -nativeRate; }

  void reset() { *this = CfEkfController{basis_}; }

  // Only the flight task owns this state. Capture a new local frame on an arm
  // transition without discarding the calibrated attitude or current range.
  void resetFlight() {
    resetIntegrators();
    s.px = s.py = s.vx = s.vy = 0.0f;
    heading_x_ = 1.0f;
    heading_y_ = 0.0f;
    gyro_x_ = gyro_y_ = gyro_time_ = 0.0f;
    for (int i = 0; i < 16; ++i) gx_hist_[i] = gy_hist_[i] = 0.0f;
    g_hist_idx_ = 0;
    az_bias_ = 0.0f;
    flow_trust_ = flow_target_ = 0.0f;
    flow_age_ = 1.0f;
    pending_x_ = pending_y_ = 0.0f;
    s.vz = tof_vz_ = 0.0f;
    trim_gx_ = trim_gy_ = 0.0f;
  }

  static inline float fast_atan2f(float y, float x) {
    // Fast continuous polynomial atan2f (~0.005 rad max error, zero Flash libm call!)
    float ax = fabsf(x), ay = fabsf(y);
    float mn = ax < ay ? ax : ay;
    float mx = ax > ay ? ax : ay;
    if (mx < 1e-6f) return 0.0f;
    float a = mn / mx;
    float s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159274f - r;
    return (y < 0.0f) ? -r : r;
  }

  static inline float fast_sinf(float x) {
    // Valid for tilt angles [-pi/2, pi/2], 3-cycle Taylor polynomial
    float x2 = x * x;
    return x * (1.0f - x2 * (0.16666667f - x2 * 0.00833333f));
  }

  // DRDY-paced IMU prediction on Core 1.
  void predictImu(float ax_g, float ay_g, float az_g, float gx_rps, float gy_rps, float gz_rps, float dt) {
    // An impact is only corroborating evidence. Never remove power on an
    // accelerometer spike or a single close range sample alone.
    if (land_closed_ && tof_age_ <= .085f && tof_prev_z_ > 0 && tof_prev_z_ <= .020f &&
        s.pz <= .065f && az_g >= 1.6f)
      contact_impulse_s_ = .060f;
    // Continuous 3-axis online gyro bias adaptation (zero hard switches! smooth stillness weight w_still in
    // (0,1])
    float g_norm2 = gx_rps * gx_rps + gy_rps * gy_rps + gz_rps * gz_rps;
    float a_norm = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
    float a_dev = a_norm - 1.0f;
    float w_still = 1.0f / (1.0f + g_norm2 * 400.0f + a_dev * a_dev * 400.0f);
    const float w_air = clampf((s.pz - 0.03f) / 0.08f, 0.0f, 1.0f);
    // #023 静止/纯悬停在线微调偏航陀螺零偏，防止长距离探索 1 分钟后 2D 地图旋转歪斜
    float k_bias = 1.2f * w_still * dt * (1.0f - w_air);
    s.gx_bias += k_bias * (gx_rps - s.gx_bias);
    s.gy_bias += k_bias * (gy_rps - s.gy_bias);
    float k_gz_air = (w_air > 0.5f && fabsf(gz_rps - s.gz_bias) < 0.035f) ? (0.04f * dt) : 0.0f;
    s.gz_bias += (k_bias + k_gz_air) * (gz_rps - s.gz_bias);

    // Complementary attitude + online slow gyro bias tracking
    float gx = gx_rps - s.gx_bias + trim_gx_;
    float gy = gy_rps - s.gy_bias + trim_gy_;
    float gz = gz_rps - s.gz_bias;
    // Body p/q/r are not Euler rates during a turn. Convert only for
    // attitude/heading; keep the actual body rates for flow and rate control.
    const float sr = fast_sinf(clampf(s.roll, -1.35f, 1.35f));
    const float sp = fast_sinf(clampf(s.pitch, -1.35f, 1.35f));
    const float cr = sqrtf(fmaxf(0.04f, 1.0f - sr * sr));
    const float cp = sqrtf(fmaxf(0.04f, 1.0f - sp * sp));
    const float yaw_dot = (sr * gy + cr * gz) / cp;
    s.roll += (gx + sp * yaw_dot) * dt;
    s.pitch += (gy * cr - gz * sr) * dt;
    s.yaw += yawRight(yaw_dot) * dt;

    // Integrate the same bias-corrected yaw as the attitude state. The
    // small-angle rotation is renormalized every IMU tick (no sin/cos here).
    // Swapping the two horizontal axes reverses the sign of planar rotation.
    const float turn = (basis_ == HorizontalBasis::RightForward ? yaw_dot : yawRight(yaw_dot)) * dt;
    const float c = 1.0f - 0.5f * turn * turn;
    const float sn = turn * (1.0f - turn * turn / 6.0f);
    const float hx = c * heading_x_ - sn * heading_y_;
    const float hy = sn * heading_x_ + c * heading_y_;
    const float inv = 1.5f - 0.5f * (hx * hx + hy * hy);
    heading_x_ = hx * inv;
    heading_y_ = hy * inv;
    // #024 按真实 dt 动态对齐 18 ms 陀螺延迟队列（兼容 IMU 采样率轻微波动）
    const float delay_steps = clampf(0.018f / fmaxf(dt, 0.0008f), 1.0f, 15.0f);
    const int d0 = (int)delay_steps;
    const float frac = delay_steps - (float)d0;
    const int i0 = (g_hist_idx_ - d0) & 15;
    const int i1 = (i0 - 1) & 15;
    const float gx_del = gx_hist_[i0] * (1.0f - frac) + gx_hist_[i1] * frac;
    const float gy_del = gy_hist_[i0] * (1.0f - frac) + gy_hist_[i1] * frac;
    gx_hist_[g_hist_idx_] = gx;
    gy_hist_[g_hist_idx_] = gy;
    g_hist_idx_ = (g_hist_idx_ + 1) & 15;
    gyro_x_ += gx_del * dt;
    gyro_y_ += gy_del * dt;
    gyro_time_ += dt;
    flow_age_ = fminf(flow_age_ + dt, 1.0f);
    // Fade stale evidence over the historical 65 ms frame-age limit.
    const float fresh = clampf((0.065f - flow_age_) / 0.045f, 0.0f, 1.0f);
    flow_trust_ += dt / (0.065f + dt) * (fresh * flow_target_ - flow_trust_);

    // Exact rigid-body IMU lever-arm compensation from KiCad PCB (r = [-5.75, +2.00, 0] mm)
    // a_cg = a_imu - (w x (w x r) + alpha x r) / G
    constexpr float RX = -0.00575f, RY = 0.00200f;
    float inv_dt = 1.0f / fmaxf(dt, 0.0005f);
    alpha_x_ += 0.15f * ((gx - prev_g_x_) * inv_dt - alpha_x_);
    alpha_y_ += 0.15f * ((gy - prev_g_y_) * inv_dt - alpha_y_);
    alpha_z_ += 0.15f * ((gz - prev_g_z_) * inv_dt - alpha_z_);
    prev_g_x_ = gx;
    prev_g_y_ = gy;
    prev_g_z_ = gz;
    // w x r = (-gz*RY, gz*RX, gx*RY - gy*RX)
    float wxr_x = -gz * RY, wxr_y = gz * RX, wxr_z = gx * RY - gy * RX;
    // w x (w x r) + alpha x r
    float corr_x = (gy * wxr_z - gz * wxr_y - alpha_z_ * RY) * (1.0f / G);
    float corr_y = (gz * wxr_x - gx * wxr_z + alpha_z_ * RX) * (1.0f / G);
    float corr_z = (gx * wxr_y - gy * wxr_x + alpha_x_ * RY - alpha_y_ * RX) * (1.0f / G);
    float ax_cg = ax_g - corr_x;
    float ay_cg = ay_g - corr_y;
    float az_cg = az_g - corr_z;

    float acc_r = fast_atan2f(ay_cg, az_cg);
    float acc_p = fast_atan2f(-ax_cg, sqrtf(ay_cg * ay_cg + az_cg * az_cg));
    // Accelerometers measure specific force. With sustained thrust their
    // horizontal components are not a reliable gravity vector. Blend the
    // ground rate into a bounded in-air correction, 0.24 to 0.60 per second.
    const float deviation = fmaxf(0.0f, fabsf(a_dev) - 0.02f) / 0.06f;
    const float squared = deviation * deviation;
    const float confidence = 1.0f / (1.0f + squared * squared);
    float er = acc_r - s.roll;
    float ep = acc_p - s.pitch;
    // For small angles g * inclination mismatch approximates the lateral
    // acceleration unexplained by the gyro. Use v12's 0.4 m/s^2 scale.
    constexpr float inv_scale = G / 0.40f;
    const float a2 = (er * er + ep * ep) * (inv_scale * inv_scale);
    const float quiet = 1.0f / (1.0f + a2 * a2);
    const float rate = 0.240f + 0.360f * quiet;
    const float alpha_att = dt * ((1.0f - w_air) * 3.584f + w_air * rate) * confidence;
    s.roll += alpha_att * er;
    s.pitch += alpha_att * ep;
    // #016 修复持续悬停比力漂移：空中适度降低 Mahony 零偏积分增益，防止 CG 偏心倾角被误学成陀螺零偏导致 10 秒后慢漂
    constexpr float max_trim = 0.02094395f;  // 1.2 deg/s
    float ki = (0.045f + 0.065f * quiet) * dt * confidence * w_air;
    float decay = 1.0f - (1.0f - w_air) * dt * 4.0f;
    trim_gx_ = clampf(trim_gx_ * decay + ki * clampf(er, -0.5236f, 0.5236f), -max_trim, max_trim);
    trim_gy_ = clampf(trim_gy_ * decay + ki * clampf(ep, -0.5236f, 0.5236f), -max_trim, max_trim);

    // World-frame horizontal acceleration prediction (tilt projection)
    // Continuous altitude weight w_air in [0, 1] (no hard switch!): smoothly damps ground drift when pz ~ 0
    // Native control axes. The mounting transform is in mounted_frame.h.
    float ax_b = -G * fast_sinf(s.pitch) * w_air;
    float ay_b = G * fast_sinf(s.roll) * w_air;
    float ax_w = heading_x_ * ax_b - heading_y_ * ay_b;
    float ay_w = heading_y_ * ax_b + heading_x_ * ay_b;
    float damp = 1.0f - (1.0f - w_air) * 4.0f * dt;
    const float vel_damp = 1.0f - (1.0f - w_air * flow_trust_) * 4.0f * dt;
    s.vx = (s.vx + ax_w * dt) * vel_damp;
    s.vy = (s.vy + ay_w * dt) * vel_damp;
    // ToF + 890Hz 垂直加速度计 az 互补预测（消除纯 ToF 差分 80ms 滞后）
    const float az_net = (az_cg * cr * cp - 1.0f - az_bias_) * G;
    if (tof_initialized_) {
      s.vz = clampf((s.vz + az_net * dt * w_air) * (1.0f - (1.0f - w_air) * 6.0f * dt), -3.0f, 3.0f);
      s.pz = clampf(s.pz + s.vz * dt * w_air, 0.0f, 4.0f);
    }
    // 890Hz 零滞后互补位置预测：用 IMU 预测速度实时推进 s.px/s.py（有光流信任时），彻底消除 35ms pending 队列滞后
    const float w_nav = w_air * flow_trust_;
    s.px = (s.px + s.vx * dt * w_nav) * damp;
    s.py = (s.py + s.vy * dt * w_nav) * damp;
  }

  // #022 陀螺仪温度漂移在线补偿（以开机温度为基准，温和修正温升引起的零偏漂移）
  void updateImuTemp(float temp_c) {
    if (!isfinite(temp_c) || temp_c < -10.0f || temp_c > 95.0f) return;
    if (!imu_temp_init_) {
      imu_temp_ref_ = temp_c;
      imu_temp_init_ = true;
      return;
    }
    const float dT = clampf(temp_c - imu_temp_ref_, -30.0f, 40.0f);
    // QMI8658A 典型零偏温漂 ~0.015 deg/s/°C = 0.00026 rad/s/°C
    temp_gz_comp_ = clampf(dT * 0.00022f, -0.012f, 0.012f);
  }

  // Crazyflie mm_flow.c physical optical flow update (continuous Huber weight)
  void updateFlow(int16_t dpixel_x, int16_t dpixel_y, float dt_flow, float gx_rps, float gy_rps,
                  float quality_0_1) {
    // One gyro window per exposure, including rejected frames. For a partial
    // first window use the supplied rate, still in rad/s (not v12's deg/s).
    const bool aligned = gyro_time_ > 0.0f && fabsf(gyro_time_ - dt_flow) <= 0.006f;
    const float gx = aligned ? gyro_x_ / gyro_time_ : gx_rps - s.gx_bias + trim_gx_;
    const float gy = aligned ? gyro_y_ / gyro_time_ : gy_rps - s.gy_bias + trim_gy_;
    gyro_x_ = gyro_y_ = gyro_time_ = 0.0f;
    if (!(dt_flow > 0.001f && dt_flow <= 0.065f && s.pz > 0.015f)) {
      flow_target_ = 0.0f;
      return;
    }
    // No correction and no refresh on zero quality. The age fade in
    // predictImu retires the last valid frame without a one-frame notch.
    if (!(quality_0_1 > 0.0f)) return;
    if (flow_age_ > 0.065f) pending_x_ = pending_y_ = 0.0f;
    flow_age_ = 0.0f;
    float r33 = cosf(s.roll) * cosf(s.pitch);
    if (r33 < 0.25f) r33 = 0.25f;
    // Do not multiply a near-pad count by an assumed 80 mm of clearance.
    float z_eff = fmaxf(s.pz, 0.025f);
    const float liftConfidence = clampf((s.pz - 0.015f) / 0.025f, 0.0f, 1.0f);

    float scale = (dt_flow * NPIX) / THETAPIX;
    // ESP-IDF mapping: pitch+ (nose up) shifts floor like +vx, roll+ like -vy.
    const float bx = ((float)dpixel_x / scale - OMEGA_FACTOR * gy) * z_eff / r33;
    const float by = ((float)dpixel_y / scale + OMEGA_FACTOR * gx) * z_eff / r33;
    const float vx = heading_x_ * bx - heading_y_ * by;
    const float vy = heading_y_ * bx + heading_x_ * by;
    float dvx = vx - s.vx;
    float dvy = vy - s.vy;

    // #018 低纹理地面降级保护：当 fq < 35 (q_w < 0.29) 时平滑收紧光流信任度，飞过白瓷砖/暗垫时用 IMU 惯性柔和滑行不乱甩
    float q_w = clampf(quality_0_1, 0.0f, 1.0f);
    float q_tex = clampf((q_w - 0.15f) / 0.22f, 0.0f, 1.0f);
    float q_soft = q_tex * (q_w * q_w) / (q_w * q_w + 0.04f);
    float norm = sqrtf(dvx * dvx + dvy * dvy) * scale * r33 / z_eff;
    float huber = 1.0f / (1.0f + norm / 12.0f);
    float k_gain = 0.24f * q_soft * huber * liftConfidence;
    flow_target_ = q_soft * huber * liftConfidence;
    s.vx += k_gain * dvx;
    s.vy += k_gain * dvy;

    // sensor11.h Flow11: the unreported displacement remains in the filter.
    // Keep accepted travel in metres; quality controls feedback authority.
    // Bound isolated spikes to the legacy 1 m/s navigation envelope. Below
    // v12's quality 25, smoothly reduce the allowable speed to zero. This
    // keeps near-zero quality outliers from building a hidden position jump.
    const float q = fminf(1.0f, q_w * (120.0f / 25.0f));
    const float limit = q * q * (3.0f - 2.0f * q);
    const float speed = sqrtf(vx * vx + vy * vy);
    const float travel = dt_flow * fminf(1.0f, limit / fmaxf(1.0e-6f, speed));
    // 光流绝对位移锚定：维护无漂移光流累积位置 pending_x_/y_，并以高带宽平滑拉回 890Hz 预测位置，兼得零滞后与无漂移！
    pending_x_ += vx * travel * liftConfidence;
    pending_y_ += vy * travel * liftConfidence;
    const float k_anchor = dt_flow / (0.045f + dt_flow);
    s.px += k_anchor * (pending_x_ - s.px);
    s.py += k_anchor * (pending_y_ - s.py);
  }

  // Front-camera VIO disabled from pulling downward-flow px/py to prevent cross-sensor conflict during hover
  void updateVio(float vis_dx_px, float vis_dy_px, float vis_conf_pct) {
    (void)vis_dx_px;
    (void)vis_dy_px;
    (void)vis_conf_pct;
  }

  // Crazyflie zranger2.c ToF update with R33 tilt projection
  void updateTof(float range_m, float dt_s = 0.020f) {
    if (!(range_m >= 0.0f && range_m <= 4.0f && dt_s > 0.0f && isfinite(dt_s))) return;
    float r33 = fmaxf(0.3f, cosf(s.roll) * cosf(s.pitch));
    float z_meas = range_m * r33;
    if (!tof_initialized_ || dt_s > 0.25f) {
      tof_prev_z_ = z_meas;
      tof_vz_ = 0.0f;
      tof_initialized_ = true;
    }
    tof_age_ = 0.0f;
    const float elapsed = fminf(dt_s, 0.10f);
    const float previous_z = tof_prev_z_;
    float raw_vz = (z_meas - tof_prev_z_) / dt_s;
    tof_prev_z_ = z_meas;
    // #019 + #020 跨桌/跨椅地面台阶突变抑制：当 ToF 瞬间跳变 > 14cm 但 IMU 垂直加速度平稳时，
    // 判定为下方出现桌子/箱子台阶而非机身掉高，平滑降权避免猛掉高或猛冲天花板！
    float err = z_meas - s.pz;
    const bool terrain_step = (s.pz > 0.20f) && (fabsf(err) > 0.14f) && (fabsf(raw_vz) > 1.8f);
    if (!terrain_step) {
      tof_vz_ += elapsed / (0.045f + elapsed) * (clampf(raw_vz, -3.0f, 3.0f) - tof_vz_);
    }
    float huber = terrain_step ? 0.08f : (1.0f / (1.0f + fabsf(err) / 0.25f));
    s.pz += elapsed / (0.045f + elapsed) * huber * err;
    s.vz += 0.35f * huber * (tof_vz_ - s.vz) + 1.8f * elapsed * huber * err;
    if (!terrain_step) az_bias_ = clampf(az_bias_ - 0.12f * elapsed * huber * err, -0.15f, 0.15f);
    // Touchdown must be observed across distinct fresh range exposures.
    // A single near-floor return held for many controller ticks is insufficient.
    if (land_closed_) {
      // Count distinct sensor exposures, not controller iterations. The
      // first close reading must be collected after entering descent.
      const bool close = z_meas > 0.0f && z_meas <= .020f && s.pz <= .065f;
      close_pair_ = close && close_prev_ && dt_s >= .008f && dt_s <= .085f;
      close_prev_ = close;
      const bool near = previous_z > 0.0f && previous_z <= 0.045f && z_meas > 0.0f && z_meas <= 0.045f &&
                        s.pz <= 0.09f && fabsf(tof_vz_) <= 0.2f && dt_s <= 0.085f;
      land_touch_s_ = near ? land_touch_s_ + dt_s : 0.0f;
    }
  }

  // Recompute feedforward on a new ADC frame only.
  float vbat_comp_ = 1.0f;
  float voltageFeedforward(float base_thr_pm, float vbat_v) {
    s.vbat_filt += 0.02f * (vbat_v - s.vbat_filt);
    float v_clamped = fmaxf(2.65f, fminf(4.35f, s.vbat_filt));
    vbat_comp_ = powf(3.7f / v_clamped, 1.15f);
    // #003 电压自适应内环 PID 增益调度：补偿低压电机响应变慢，保持 4.2V~3.4V 一致阻尼
    rate_vcomp_ = powf(3.7f / v_clamped, 0.55f);
    return base_thr_pm * vbat_comp_;
  }

  static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

  void invalidateTof() {
    tof_initialized_ = false;
    tof_age_ = 1.0f;
    s.vz = tof_vz_ = 0.0f;
    // Once the measured descent loses its reference it cannot resume on
    // delayed packets or on a newly acquired (possibly different) surface.
    if (land_active_ && land_closed_) beginRampDown(2.0f);
  }

  void resetIntegrators() {
    target_native_roll = target_native_pitch = 0;
    ivx_ = 0.0f;
    ivy_ = 0.0f;
    ipx_ = 0.0f;
    ipy_ = 0.0f;
    ir_ = 0.0f;
    ip_ = 0.0f;
    prev_gx_ = 0.0f;
    prev_gy_ = 0.0f;
    prev_sp_r_ = 0.0f;
    prev_sp_p_ = 0.0f;
    d_sp_r_ = d_sp_p_ = 0.0f;
    sp_px_f_ = sp_py_f_ = v_sp_x_ = v_sp_y_ = a_sp_x_ = a_sp_y_ = 0.0f;
    sp_init_ = false;
    taiji_t_ = 0.0f;
    zen_tx_ = zen_ty_ = 0.0f;
    bx1_ = bx2_ = by1_ = by2_ = 0.0f;
    px1_ = px2_ = py1_ = py2_ = 0.0f;
    last_uR_ = last_uP_ = uR_lag_ = uP_lag_ = 0.0f;
    cmd_vf_f_ = cmd_vr_f_ = 0.0f;
    hover_thr_est_ = saved_hover_thr_;
    takeoff_ramp_ = 0.0f;
    alt_ref_m_ = pad_frac_ = pad_level_ = 0.0f;
    last_eff_thr_ = last_collective_ = 0.0f;
    land_active_ = false;
    land_closed_ = false;
    contact_runout_ = close_pair_ = close_prev_ = false;
    contact_impulse_s_ = land_entry_delta_ = land_entry_climb_ = 0.0f;
    for (int& value : last_motor_) value = 0;
    land_start_thr_ = land_t_ = land_touch_s_ = 0.0f;
    land_start_z_ = 0.0f;
    ramp_duration_ = 2.0f;
    yaw_sp_ = s.yaw;
    hover_prev_ = false;
    hold_x_ = hold_y_ = 0.0f;
  }

  float flow_trust_ = 0.0f;
  float hold_x_ = 0.0f, hold_y_ = 0.0f;
  float hover_thr_est_ = 430.0f;
  float saved_hover_thr_ = 430.0f;  // #059 NVS 持久化学习悬停油门基准
  float takeoff_ramp_ = 0.0f;
  float pad_frac_ = 0.0f;
  float pad_level_ = 0.0f;
  float alt_ref_m_ = 0.0f;
  float target_native_roll = 0, target_native_pitch = 0;
  float prev_sp_r_ = 0.0f, prev_sp_p_ = 0.0f;
  float last_eff_thr_ = 0.0f;
  bool land_active_ = false;
  float land_start_thr_ = 0.0f;
  float land_t_ = 0.0f;
  float yaw_sp_ = 0.0f;
  bool hover_prev_ = false;
  float tof_vz_ = 0.0f;
  float tof_prev_z_ = 0.0f;
  bool tof_initialized_ = false;

  // Mode 0 manual, 1 hover (sp_px/py are offsets from the captured hold),
  // 2 latched descent. traj_mode=1 runs onboard 250Hz analytic Taiji (zero Wi-Fi step jitter!).
  bool computeMixer(float sp_px, float sp_py, float base_thr_pm, float gx_rps, float gy_rps, float dt,
                    int out[4], float cmd_roll_rad = 0.0f, float cmd_pitch_rad = 0.0f, int hover_mode = 0,
                    float cmd_yaw_rps = 0.0f, float gz_rps = 0.0f, float alt_sp_m = 0.45f, int traj_mode = 0,
                    float ext_ff_vx = 0.0f, float ext_ff_vy = 0.0f, float ext_ff_ax = 0.0f, float ext_ff_ay = 0.0f) {
    for (int i = 0; i < 4; ++i) out[i] = 0;
    if (!(dt > 0.0f && dt <= 0.02f) || !isfinite(s.roll) || !isfinite(s.pitch) || !isfinite(s.yaw) ||
        !isfinite(s.pz) || !isfinite(gx_rps) || !isfinite(gy_rps) || !isfinite(gz_rps) || !isfinite(s.px) ||
        !isfinite(s.py) || !isfinite(s.vx) || !isfinite(s.vy) || !isfinite(s.vz))
      return true;
    tof_age_ += dt;
    if (tof_age_ > 0.25f && tof_initialized_) invalidateTof();
    if (hover_mode == 2 && !land_active_) {
      land_active_ = true;
      land_start_z_ = clampf(s.pz, 0.0f, 1.5f);
      land_start_thr_ = last_collective_;
      land_closed_ = hover_prev_ && takeoff_ramp_ >= 1.0f && tof_initialized_ && land_start_z_ > 0.045f;
      land_t_ = land_touch_s_ = 0.0f;
      if (land_closed_) {
        // Mid-climb the altitude P term can still support a substantial
        // fraction of the weight. Removing it in one tick caused a 68/1000
        // step on the 138 mm V2.4 log. Recover only the near-steady portion
        // above one descent-rate damping allowance, never the full demand.
        const float prior = land_start_thr_ / vbat_comp_;
        const float vz = clampf(tof_vz_, -2.0f, 2.0f);
        const float kd0 = clampf(.20f * hover_thr_est_, 90.0f, 120.0f);
        const float error = clampf(alt_ref_m_ - s.pz, 0.0f, .60f);
        const float proportional = 220.0f * error;
        const float missing = clampf(prior - hover_thr_est_ + kd0 * vz, 0.0f, proportional);
        const float moving = vz / (.5f * descent_rate_);
        const float airborne = clampf((s.pz - .080f) / .030f, 0.0f, 1.0f);
        const float restore = airborne * fmaxf(0.0f, missing - kd0 * descent_rate_) / (1.0f + moving * moving);
        hover_thr_est_ = fminf(680.0f, hover_thr_est_ + restore);
        const float kd1 = clampf(.20f * hover_thr_est_, 90.0f, 120.0f);
        // Use the same 15–65 mm tracking blend as the climb controller.
        // Near the target the original transition is already within the
        // measurement noise band; do not carry quantisation into descent.
        const float tracking = clampf((error - .015f) / .050f, 0.0f, 1.0f);
        land_entry_delta_ = tracking * (prior - (hover_thr_est_ - kd1 * vz));
        land_entry_climb_ = tracking * clampf(vz, 0.0f, .60f);
      } else {
        beginRampDown(2.0f);
      }
    }
    const bool use_pos_hold = land_active_ ? land_closed_ : hover_mode == 1;
    float eff_thr_pm = base_thr_pm;
    // Near a higher equilibrium command, the same increment produces less
    // acceleration. Schedule damping for ascent and measured descent alike.
    const float kd = clampf(0.20f * hover_thr_est_, 90.0f, 120.0f);
    if (land_active_) {
      // No stick or mode packet can cancel landing. Independent STOP and
      // disarm are handled before this call by the flight task.
      cmd_roll_rad = cmd_pitch_rad = cmd_yaw_rps = 0.0f;
      if (!(last_collective_ > 0.0f)) return true;
      land_t_ += dt;
      if (land_closed_) {
        // Legacy v12.19 used a 220 mm/s descent reference. Keep the current
        // altitude gains, continue damping lateral motion and bound authority.
        // A climb interrupted before settling still carries upward momentum.
        // Brake against the entry height before advancing the downward
        // reference. This never raises the target or extends the time limit.
        constexpr float braking_accel = 1.0f;  // m/s^2, reference scheduling only
        const float brake_time = land_entry_climb_ / braking_accel;
        const float descent_s = fmaxf(0.0f, land_t_ - brake_time);
        // #062 着陆区悬崖/桌沿突变保护：若下降时测距瞬间剧烈跳变，短暂暂停参考下降 0.25s 稳定机身
        const float flare = (s.pz < 0.12f && alt_ref_m_ > 0.01f) ? 0.55f : 1.0f;
        const float cliff_hold = (fabsf(tof_vz_) > 1.2f && s.pz > 0.12f) ? 0.25f : 1.0f;
        alt_ref_m_ = fmaxf(0.0f, alt_ref_m_ - descent_rate_ * flare * cliff_hold * dt);
        if (descent_s <= 0.0f) alt_ref_m_ = land_start_z_;
        const float err = clampf(alt_ref_m_ - s.pz, -0.6f, 0.0f);
        // 参考高度归零后若受地面效应气垫托浮在 9.5 cm 内，果断加速减推压穿气垫贴地，根治快落地时浮空侧飘
        const bool in_cushion = (alt_ref_m_ <= 0.005f && s.pz <= 0.095f);
        const float cushion_gain = in_cushion ? 520.0f : 110.0f;
        const float cushion_push = in_cushion ? -45.0f : 0.0f;
        hover_thr_est_ = clampf(hover_thr_est_ + (cushion_gain * err + cushion_push) * dt, 260.0f, 680.0f);
        // Transfer over at most two range-filter time constants. Release
        // the residual sooner when rising fast, with the same speed scale as
        // the trim correction above. Never exceed the last applied collective.
        const float fade = (1.0f + land_entry_climb_ / (.5f * descent_rate_)) / .120f;
        const float handover = clampf(1.0f - (land_t_ - dt) * fade, 0.0f, 1.0f);
        const float vz = clampf(tof_vz_, -2.0f, 2.0f);
        const float climbing = clampf(land_entry_climb_ / descent_rate_, 0.0f, 1.0f);
        const float brake = climbing * (1.0f - handover) * fmaxf(0.0f, vz);
        const float descent = hover_thr_est_ + 220.0f * err - kd * (vz + brake);
        eff_thr_pm = clampf(descent + handover * land_entry_delta_, 0.0f,
                            fminf(820.0f, land_start_thr_ / vbat_comp_));
        const bool contact = close_pair_ && tof_age_ <= .085f && contact_impulse_s_ > 0.0f;
        contact_impulse_s_ = fmaxf(0.0f, contact_impulse_s_ - dt);
        if (contact || land_touch_s_ >= 0.12f) {
          contact_runout_ = true;
          beginRampDown(contact ? .060f : .150f);
        } else if (land_t_ >= land_start_z_ / descent_rate_ + 1.0f)
          beginRampDown(2.0f);
      }
      if (!land_closed_) {
        // Ramp the *previous compensated command*, never a nominal hover
        // value. A voltage change must not increase the fallback collective.
        const float scale = clampf(1.0f - land_t_ / ramp_duration_, 0.0f, 1.0f);
        eff_thr_pm = land_start_thr_ * scale / vbat_comp_;
        if (eff_thr_pm * vbat_comp_ < 1.0f) {
          last_eff_thr_ = last_collective_ = 0.0f;
          return true;
        }
      }
    } else if (use_pos_hold) {
      const bool airborne_handover =
          !hover_prev_ && last_eff_thr_ > 0.0f && s.pz >= 0.11f && tof_initialized_;
      const float requested = clampf(alt_sp_m, 0.15f, 1.50f);
      // Preserve the handoff's 45 cm launch demand. Taller targets cannot
      // accumulate on the pad, and pilot changes in either direction use
      // the 380 mm/s reference limit of r7i_flight_cam.ino v12.19.
      const float goal = fminf(requested, 0.45f + fmaxf(0.0f, s.pz - 0.11f));
      if (!hover_prev_) {
        hold_x_ = s.px;
        hold_y_ = s.py;
        ivx_ = ivy_ = 0.0f;
        alt_ref_m_ = airborne_handover ? s.pz : fminf(goal, 0.45f);
      } else {
        const float max_step = 0.38f * dt;
        alt_ref_m_ += clampf(goal - alt_ref_m_, -max_step, max_step);
      }
      const float vz = clampf(tof_vz_, -2.0f, 2.0f);
      const float alt_err = clampf(alt_ref_m_ - s.pz, -0.6f, 0.6f);
      // Start the ground ramp below the expected lift threshold and
      // search for lift at a bounded rate independent of commanded height.
      // For a lower requested height, keep a 7 cm braking reserve and
      // lower the approach-speed limit over a one-second horizon.
      const float climb_limit = clampf(alt_ref_m_ - 0.07f, 0.08f, 0.38f);
      const float excess = clampf(vz - climb_limit, 0.0f, 0.60f);
      const float alt_pd = 220.0f * alt_err - kd * (vz + excess);
      const float i_err = alt_err - fminf(fmaxf(0.0f, alt_err), 0.50f * excess);
      // At a short target, place a share of the initial demand outside
      // the persistent trim, then release it with measured rise.
      const float pad_assist = 145.0f * fmaxf(0.45f - alt_ref_m_, 0.0f);
      // 满电（vbat_comp_ < 1.0）时按倒数补回起飞初始推力与爬坡速度，避免满电起飞反而比半电慢吞吞贴地滑行
      const float full_bat_boost = (vbat_comp_ < 1.0f) ? (1.0f / fmaxf(0.80f, vbat_comp_)) : 1.0f;
      if (!hover_prev_) {
        pad_level_ = clampf(s.pz, 0.010f, 0.060f);
        pad_frac_ = airborne_handover ? 0.0f : clampf((0.10f - s.pz) / 0.04f, 0.0f, 1.0f);
        // V4.9-rock 干脆电梯起步：初值更贴近真实悬停油门，消除离地 12cm 处因 alt_pd 速度阻尼掉油门导致的 1 秒停顿与侧飘
        const float pad_est = clampf(575.0f * full_bat_boost - 120.0f * alt_err - pad_assist, 420.0f, 610.0f);
        hover_thr_est_ += pad_frac_ * (pad_est - hover_thr_est_);
      }
      if (airborne_handover) {
        // Catch an airborne manual handover without repeating ground spool-up.
        takeoff_ramp_ = 1.0f;
        hover_thr_est_ = clampf(last_eff_thr_ - alt_pd, 260.0f, 680.0f);
      }
      // #060 倾斜地面起飞自适应保护：若起飞瞬间机身歪斜 > 3.5°，短暂放缓爬坡先拉平再离地
      const float tilt_now = fmaxf(fabsf(s.roll), fabsf(s.pitch));
      const float level_scale = (pad_frac_ > 0.5f && tilt_now > 0.06f) ? 0.55f : 1.0f;
      takeoff_ramp_ = clampf(takeoff_ramp_ + dt * (3.2f * full_bat_boost * level_scale), 0.0f, 1.0f);
      // Leave the pad search once per launch. Never reapply the higher
      // search rate because of a low reading during an established hover.
      const float rise = clampf((s.pz - pad_level_ - 0.004f) / 0.03f, 0.0f, 1.0f);
      pad_frac_ = fminf(pad_frac_, 1.0f - rise);
      const float speed = clampf(1.0f - fmaxf(vz - 0.03f, 0.0f) / 0.2f, 0.0f, 1.0f);
      // Only unwind for a real upward trend. At rest the original
      // integral still removes the steady altitude error.
      const float tracking = clampf((alt_err - 0.015f) / 0.050f, 0.0f, 1.0f);
      const float trend = clampf(vz - 0.05f, 0.0f, 1.0f);
      // 单段一气呵成垂直起飞：将助推平滑延续至距目标 3cm 内（alt_err > 0.03m），彻底消除 38cm->45cm 两段式慢爬
      const float stall_w = clampf((alt_err - 0.03f) / 0.10f, 0.0f, 1.0f) *
                            clampf((0.18f - vz) / 0.18f, 0.0f, 1.0f) * (1.0f - pad_frac_);
      const float air_rate = 110.0f * (1.0f + 2.4f * stall_w) * (i_err - 0.75f * tracking * trend);
      const float i_rate = air_rate + pad_frac_ * speed * (240.0f - air_rate);
      hover_thr_est_ = clampf(hover_thr_est_ + i_rate * dt * takeoff_ramp_, 260.0f, 680.0f);
      const float feedback = alt_pd + pad_frac_ * pad_assist;
      const float ceiling = 820.0f - 150.0f * pad_frac_;
      // Limit pad search and freeze the integral at this ceiling.
      hover_thr_est_ = fminf(hover_thr_est_, fmaxf(260.0f, ceiling - feedback));
      eff_thr_pm = clampf((hover_thr_est_ + feedback) * takeoff_ramp_, 0.0f, ceiling);
    } else {
      takeoff_ramp_ = 0.0f;
      alt_ref_m_ = pad_frac_ = pad_level_ = 0.0f;
    }
    last_eff_thr_ = eff_thr_pm;

    // Continuous authority weight (0..1) smoothly ramps attitude & integral authority with throttle (Rule #9:
    // no hard jump!)
    float auth = clampf((eff_thr_pm - 40.0f) / 180.0f, 0.0f, 1.0f);

    // Continuous altitude weight w_pos in [0, 1] (Rule #9): 离地 3-8 cm 迅速满额锁定起飞原点，根治起步侧飘
    const float air = clampf((s.pz - .030f) / .050f, 0, 1);
    const float near = clampf((s.pz - .015f) / .010f, 0, 1);
    // Near the pad, use light velocity braking only. The trust term fades
    // stale frames. Never let the near-field path learn a position trim.
    float w_pos = (air + 0.32f * near * (1.0f - air)) * flow_trust_;
    float pos_r = 0.0f, pos_p = 0.0f;
    if (use_pos_hold) {
      // Follow the pilot while translating. Releasing the stick brakes at
      // the newly captured point, rather than flying back to the arm origin.
      const float stick2 = cmd_roll_rad * cmd_roll_rad + cmd_pitch_rad * cmd_pitch_rad;
      const float pilot = stick2 / (stick2 + 0.001f * 0.001f);
      // 离地 <4.5cm 脚架擦地阶段平滑重置锚点，避免擦地微滑变成离地瞬间的弹弓回扯
      const float slip_reset = (s.pz < 0.045f) ? 1.0f : pilot;
      hold_x_ += slip_reset * (s.px - hold_x_);
      hold_y_ += slip_reset * (s.py - hold_y_);
      // 大疆电影级 140ms 平移斜坡 + 温柔速度映射（5.2）：起步加速与松杆刹停均如滑轨般顺滑，彻底消除动起来时猛点头甩尾
      const float a_cmd = dt / (0.140f + dt);
      cmd_vf_f_ += a_cmd * (-cmd_pitch_rad * 5.2f - cmd_vf_f_);
      cmd_vr_f_ += a_cmd * (cmd_roll_rad * 5.2f - cmd_vr_f_);
      const float cmd_vf = cmd_vf_f_;
      const float cmd_vr = cmd_vr_f_;
      const float cmd_vx = heading_x_ * cmd_vf - heading_y_ * cmd_vr;
      const float cmd_vy = heading_y_ * cmd_vf + heading_x_ * cmd_vr;
      // V4.4-butter: 彻底根治对 20Hz Wi-Fi 台阶求二阶微分导致的“一晃一晃”！
      // - traj_mode==1：板载 250Hz 零噪声解析太极发生器（一溜烟 13.5s 丝滑画完 50cm 外圆 + 阴阳 S 曲线 + 平滑归巢！）
      // - traj_mode==0：外部坐标/JEPA/大模型模式，只做柔顺一阶滤波，零二阶微分脉冲！
      float ref_px = sp_px, ref_py = sp_py;
      float ff_vx = 0.0f, ff_vy = 0.0f, ff_ax = 0.0f, ff_ay = 0.0f;
      if (traj_mode == 1 && air > 0.9f) {
        taiji_t_ += dt;
        constexpr float R = 0.25f, HR = 0.125f, PI = 3.14159265f;
        // V4.6-cinema 电影级平滑一镜到底（全程 C1/C2 零速度跳变，倾角柔和 <=2.5°，线条笔直如尺！）：
        // 辅助函数：从 a 缓启缓停到 b（cos 平滑，起止速度严格为 0，绝不踹飞机！）
        auto ease = [](float t, float dur, float a, float b, float& p, float& v, float& acc) {
          float u = clampf(t / dur, 0.0f, 1.0f);
          float w = PI / dur;
          float c = cosf(PI * u), s = sinf(PI * u);
          float d = b - a;
          p = a + 0.5f * d * (1.0f - c);
          v = 0.5f * d * w * s;
          acc = 0.5f * d * w * w * c;
        };
        // 时间轴：
        // 0.0-3.2s: 单独定高悬停 32cm
        // 3.2-7.8s: 丝滑笔直前后 (0 -> +18cm [1.4s] -> -18cm [2.0s] -> 0 [1.2s])
        // 7.8-12.4s: 丝滑笔直左右 (0 -> +18cm [1.4s] -> -18cm [2.0s] -> 0 [1.2s])
        // 12.4-16.4s: 原地电梯式上下升降 (32 -> 52 -> 32cm，水平严格锁死 0,0)
        // 16.4-18.0s: 平滑入轨 (0 -> +25cm)
        // 18.0-24.2s: 6.2s 一溜烟 360° 太极外圆
        // 24.2-28.8s: 4.6s 一溜烟阴阳 S 曲线
        // 28.8-30.4s: 平滑归巢 (0,-25cm -> 0,0)
        float tx = 0.0f, ty = 0.0f, tvx = 0.0f, tvy = 0.0f, tax = 0.0f, tay = 0.0f;
        const float tt = taiji_t_;
        if (tt < 3.2f) {
          // 单独精准悬停
        } else if (tt < 4.6f) {
          ease(tt - 3.2f, 1.4f, 0.0f, 0.18f, ty, tvy, tay);
        } else if (tt < 6.6f) {
          ease(tt - 4.6f, 2.0f, 0.18f, -0.18f, ty, tvy, tay);
        } else if (tt < 7.8f) {
          ease(tt - 6.6f, 1.2f, -0.18f, 0.0f, ty, tvy, tay);
        } else if (tt < 9.2f) {
          ease(tt - 7.8f, 1.4f, 0.0f, 0.18f, tx, tvx, tax);
        } else if (tt < 11.2f) {
          ease(tt - 9.2f, 2.0f, 0.18f, -0.18f, tx, tvx, tax);
        } else if (tt < 12.4f) {
          ease(tt - 11.2f, 1.2f, -0.18f, 0.0f, tx, tvx, tax);
        } else if (tt < 16.4f) {
          // 电梯式上下升降：水平严格锁死 (0, 0)
        } else if (tt < 18.0f) {
          ease(tt - 16.4f, 1.6f, 0.0f, R, ty, tvy, tay);
        } else if (tt < 24.2f) {
          constexpr float T_C = 6.2f, w = 2.0f * PI / T_C;
          float th = w * (tt - 18.0f);
          float s_th = sinf(th), c_th = cosf(th);
          tx = R * s_th; ty = R * c_th;
          tvx = R * w * c_th; tvy = -R * w * s_th;
          tax = -R * w * w * s_th; tay = -R * w * w * c_th;
        } else if (tt < 28.8f) {
          constexpr float T_S = 4.6f, w = 2.0f * PI / T_S;
          float ts = tt - 24.2f;
          if (ts < T_S * 0.5f) {
            float ph = w * ts;
            float sp = sinf(ph), cp = cosf(ph);
            tx = HR * sp; ty = HR + HR * cp;
            tvx = HR * w * cp; tvy = -HR * w * sp;
            tax = -HR * w * w * sp; tay = -HR * w * w * cp;
          } else {
            float ph = w * (ts - T_S * 0.5f);
            float sp = sinf(ph), cp = cosf(ph);
            tx = -HR * sp; ty = -HR + HR * cp;
            tvx = -HR * w * cp; tvy = -HR * w * sp;
            tax = HR * w * w * sp; tay = -HR * w * w * cp;
          }
        } else if (tt < 30.4f) {
          ease(tt - 28.8f, 1.6f, -R, 0.0f, ty, tvy, tay);
        }
        // 严格以 (0,0) 为绝对圆心
        hold_x_ = 0.0f;
        hold_y_ = 0.0f;
        ref_px = ty; ref_py = tx;
        ff_vx = tvy; ff_vy = tvx;
        ff_ax = tay; ff_ay = tax;
        sp_px_f_ = ref_px; sp_py_f_ = ref_py;
      } else {
        taiji_t_ = 0.0f;
    zen_tx_ = zen_ty_ = 0.0f;
        if (!sp_init_) {
          sp_px_f_ = sp_px; sp_py_f_ = sp_py;
          sp_init_ = true;
        }
        const float a_sp = dt / (0.065f + dt);
        sp_px_f_ += a_sp * (sp_px - sp_px_f_);
        sp_py_f_ += a_sp * (sp_py - sp_py_f_);
        // #001 传入速度前馈 + 加速度前馈，消除启停点头与刹车翘尾
        ff_vx = ext_ff_vx;
        ff_vy = ext_ff_vy;
        ff_ax = ext_ff_ax;
        ff_ay = ext_ff_ay;
      }

      // #004 悬停与轨迹模式平滑增益插值（0.25s 柔顺过渡，消除模式切换刚度跳变）
      const float tb_tgt = (traj_mode == 1) ? 1.0f : 0.0f;
      traj_blend_ += clampf(tb_tgt - traj_blend_, -4.0f * dt, 4.0f * dt);
      const float ex_raw = hold_x_ + sp_px_f_ - s.px;
      const float ey_raw = hold_y_ + sp_py_f_ - s.py;
      const float kp_p_eff = kp_pos + traj_blend_ * (2.65f - kp_pos);
      const float kp_v_eff = kp_vel + traj_blend_ * (15.5f * 0.01745329f - kp_vel);
      float sp_vx = clampf(clampf(kp_p_eff * air * ex_raw, -0.85f, 0.85f) + 1.05f * ff_vx * air + cmd_vx, -0.95f, 0.95f);
      float sp_vy = clampf(clampf(kp_p_eff * air * ey_raw, -0.85f, 0.85f) + 1.05f * ff_vy * air + cmd_vy, -0.95f, 0.95f);
      // #007 轻度 10ms 速度反馈低通（降低运动微抖且不引发马桶圈）+ #010 外环积分抗饱和
      const float a_vf = dt / (0.010f + dt);
      vx_f_ += a_vf * (s.vx - vx_f_);
      vy_f_ += a_vf * (s.vy - vy_f_);
      float evx = sp_vx - vx_f_;
      float evy = sp_vy - vy_f_;
      float w_i = auth * w_pos * air;
      const float maxTilt = .060f + .100f * air;
      const bool sat_x = fabsf(kp_v_eff * evx + ivx_) > maxTilt;
      const bool sat_y = fabsf(kp_v_eff * evy + ivy_) > maxTilt;
      if (!sat_x || (evx * ivx_ < 0.0f)) {
        ivx_ = clampf(ivx_ * (1.0f - (1.0f - w_i) * 4.0f * dt) + ki_vel * evx * dt * w_i, -0.14f, 0.14f);
      }
      if (!sat_y || (evy * ivy_ < 0.0f)) {
        ivy_ = clampf(ivy_ * (1.0f - (1.0f - w_i) * 4.0f * dt) + ki_vel * evy * dt * w_i, -0.14f, 0.14f);
      }
      // #063 长悬停下洗乱流自适应阻尼（悬停 > 5s 且位置误差小时轻度平滑外环噪声）
      if (traj_mode == 0 && fabsf(sp_vx) < 0.02f && fabsf(sp_vy) < 0.02f && air > 0.8f) {
        hover_calm_s_ = fminf(hover_calm_s_ + dt, 10.0f);
      } else {
        hover_calm_s_ = fmaxf(hover_calm_s_ - 3.0f * dt, 0.0f);
      }
      const float calm_scale = 1.0f - 0.10f * clampf((hover_calm_s_ - 5.0f) / 3.0f, 0.0f, 1.0f);
      const float tilt_x = (kp_v_eff * calm_scale) * evx + ivx_ + 1.05f * (ff_ax / G) * air;
      const float tilt_y = (kp_v_eff * calm_scale) * evy + ivy_ + 1.05f * (ff_ay / G) * air;
      const float forward = heading_x_ * tilt_x + heading_y_ * tilt_y;
      const float right = -heading_y_ * tilt_x + heading_x_ * tilt_y;
      // #011 轻量扰动观测器（DOB）：在空中稳定悬停时缓慢学习并抵消恒定重心偏心或空调侧风
      if (air > 0.8f && w_pos > 0.8f && fabsf(evx) < 0.15f && fabsf(evy) < 0.15f) {
        const float dob_k = 0.08f * dt;
        s.dob_p = clampf(s.dob_p + dob_k * (-forward - s.dob_p), -0.055f, 0.055f);
        s.dob_r = clampf(s.dob_r + dob_k * (right - s.dob_r), -0.055f, 0.055f);
      }
      pos_p = clampf((-forward + 0.35f * s.dob_p) * w_pos, -maxTilt, maxTilt);
      pos_r = clampf((right + 0.35f * s.dob_r) * w_pos, -maxTilt, maxTilt);
    } else {
      ivx_ *= (1.0f - 4.0f * dt);
      ivy_ *= (1.0f - 4.0f * dt);
      cmd_vf_f_ = cmd_vr_f_ = 0.0f;
    }

    const float direct_stick = use_pos_hold ? (1.0f - w_pos) : 1.0f;
    float sp_pitch_raw = clampf(pos_p + direct_stick * cmd_pitch_rad, -0.35f, 0.35f);
    float sp_roll_raw = clampf(pos_r + direct_stick * cmd_roll_rad, -0.35f, 0.35f);
    // #002 外环目标倾角速率限幅（<= 48°/s = 0.84 rad/s），彻底杜绝任何阶跃指令引起的车身抽搐
    const float max_d_tilt = (traj_mode == 1 ? 1.80f : 0.84f) * dt;
    sp_roll_slew_ += clampf(sp_roll_raw - sp_roll_slew_, -max_d_tilt, max_d_tilt);
    sp_pitch_slew_ += clampf(sp_pitch_raw - sp_pitch_slew_, -max_d_tilt, max_d_tilt);
    float sp_roll = sp_roll_slew_;
    float sp_pitch = sp_pitch_slew_;

    target_native_roll = sp_roll;
    target_native_pitch = sp_pitch;
    // 纯悬停时关闭目标角速度微分前馈（零噪声放大，极致雕塑静音！）；仅在高速轨迹模式下启用柔化前馈
    const float a_ff = dt / (0.045f + dt);
    d_sp_r_ += a_ff * (clampf((sp_roll - prev_sp_r_) / fmaxf(dt, 0.0005f), -3.0f, 3.0f) - d_sp_r_);
    d_sp_p_ += a_ff * (clampf((sp_pitch - prev_sp_p_) / fmaxf(dt, 0.0005f), -3.0f, 3.0f) - d_sp_p_);
    prev_sp_r_ = sp_roll;
    prev_sp_p_ = sp_pitch;
    const float ff_att_w = 0.22f * traj_blend_;
    const float kp_ar = kp_att + traj_blend_ * (8.8f - kp_att);
    const float kp_ap = kp_att_p + traj_blend_ * (9.0f - kp_att_p);
    float sp_gr = kp_ar * (sp_roll - s.roll) + ff_att_w * d_sp_r_;
    float sp_gp = kp_ap * (sp_pitch - s.pitch) + ff_att_w * d_sp_p_;

    // V3.5-final 黄金中心点 Smith 电机滞后内模预估器 (tau = 32 ms, k = 1.0)：兼顾高重心倒立摆刚度与 7-9Hz 彻底静音
    const float gx_raw = gx_rps - s.gx_bias + trim_gx_;
    const float gy_raw = gy_rps - s.gy_bias + trim_gy_;
    constexpr float SMITH_K_RAD = 1.0f * (3.14159265f / 180.0f);
    const float er_true = sp_gr - gx_raw;
    const float ep_true = sp_gp - gy_raw;
    const float er = er_true - SMITH_K_RAD * (last_uR_ - uR_lag_) * auth;
    const float ep = ep_true - SMITH_K_RAD * (last_uP_ - uP_lag_) * auth;
    // Smoothly bleed integrators at low throttle and ramp in continuously with auth.
    // 仅在彻底贴地未离地（pad_frac_ > 0.72）时锁内环积分，离地 1.5cm 立即平顺接管消除偏心扯歪
    const float ground_lock = clampf((pad_frac_ - 0.72f) / 0.28f, 0.0f, 1.0f);
    const float auth_i = auth * (1.0f - ground_lock);
    float bleed = 1.0f - (1.0f - auth_i) * 6.0f * dt;
    if (bleed < 0.0f) bleed = 0.0f;
    ir_ = clampf(ir_ * bleed + ki_rate * er_true * dt * 57.2958f * auth_i, -120.0f, 120.0f);
    ip_ = clampf(ip_ * bleed + ki_rate * ep_true * dt * 57.2958f * auth_i, -120.0f, 120.0f);

    // #009 210 Hz 二阶陷波滤波器（Notch Filter @ 896 Hz，抑制螺旋桨 1 倍频共振）+ 60 Hz Butterworth LPF
    constexpr float NB0 = 0.8920f, NB1 = -0.1753f, NB2 = 0.8920f, NA1 = -0.1753f, NA2 = 0.7840f;
    float gx_n = NB0 * gx_raw + NB1 * nx1_ + NB2 * nx2_ - NA1 * ny1_ - NA2 * ny2_;
    nx2_ = nx1_; nx1_ = gx_raw; ny2_ = ny1_; ny1_ = gx_n;
    float gy_n = NB0 * gy_raw + NB1 * mx1_ + NB2 * mx2_ - NA1 * my1_ - NA2 * my2_;
    mx2_ = mx1_; mx1_ = gy_raw; my2_ = my1_; my1_ = gy_n;

    constexpr float B0 = 0.03479f, B1 = 0.06957f, B2 = 0.03479f;
    constexpr float A1 = -1.40751f, A2 = 0.54666f;
    float gr_f = B0 * gx_n + B1 * bx1_ + B2 * bx2_ - A1 * by1_ - A2 * by2_;
    bx2_ = bx1_;
    bx1_ = gx_n;
    by2_ = by1_;
    by1_ = gr_f;
    float gp_f = B0 * gy_n + B1 * px1_ + B2 * px2_ - A1 * py1_ - A2 * py2_;
    px2_ = px1_;
    px1_ = gy_n;
    py2_ = py1_;
    py1_ = gp_f;

    float dr = (gr_f - prev_gx_) / dt;
    float dp = (gp_f - prev_gy_) / dt;
    prev_gx_ = gr_f;
    prev_gy_ = gp_f;

    // #003 电压自适应内环增益调度 + #008 Roll/Pitch 非对称 D 项阻尼（匹配高重心 21700 Ixx << Iyy）
    const float kp_r_v = kp_rate * rate_vcomp_;
    const float kd_r_v = kd_rate * rate_vcomp_ * 1.04f;
    const float kd_p_v = kd_rate * rate_vcomp_ * 0.94f;
    float uR = (kp_r_v * er * 57.2958f + ir_ - kd_r_v * dr * 57.2958f) * auth;
    float uP = (kp_r_v * ep * 57.2958f + ip_ - kd_p_v * dp * 57.2958f) * auth;
    // #013 Smith 预估器电机滞后随电压自适应（低压响应略慢）
    const float smith_tau = clampf(0.030f + 0.012f * (vbat_comp_ - 1.0f), 0.024f, 0.044f);
    const float a_lag = dt / (smith_tau + dt);
    uR_lag_ += a_lag * (uR - uR_lag_);
    uP_lag_ += a_lag * (uP - uP_lag_);
    last_uR_ = uR;
    last_uP_ = uP;
    if (use_pos_hold) {
      if (!hover_prev_ || fabsf(cmd_yaw_rps) > 0.02f) yaw_sp_ = s.yaw;
      hover_prev_ = true;
    } else {
      hover_prev_ = false;
      yaw_sp_ = s.yaw;
    }
    float yaw_err = yaw_sp_ - s.yaw;
    while (yaw_err > 3.14159265f) yaw_err -= 6.28318531f;
    while (yaw_err < -3.14159265f) yaw_err += 6.28318531f;
    float yaw_rate_cmd = cmd_yaw_rps;
    if (use_pos_hold && fabsf(cmd_yaw_rps) <= 0.02f) yaw_rate_cmd = clampf(3.0f * yaw_err, -1.8f, 1.8f);
    // #005 偏航-横滚/俯仰反扭矩解耦 + #006 AirMode 饱和优先级（姿态优先，先压偏航余量防低电翻机！）
    const float att_dem = fabsf(uR) + fabsf(uP);
    const float yaw_cap = clampf(115.0f - 0.35f * fmaxf(0.0f, att_dem - 80.0f), 35.0f, 115.0f);
    float uY =
        clampf(1.6f * (yaw_rate_cmd - yawRight(gz_rps - s.gz_bias - temp_gz_comp_)) * 57.2958f * auth, -yaw_cap, yaw_cap);

    // #012 前倾推力余弦补偿：加速前飞倾斜时不掉高
    const float tilt_cos = fmaxf(0.85f, cosf(s.roll) * cosf(s.pitch));
    float thr = (eff_thr_pm / tilt_cos) * vbat_comp_;
    if (!isfinite(thr) || !isfinite(uR) || !isfinite(uP) || !isfinite(uY)) return true;
    // #006 AirMode：若叠加偏航后任一电机将超 980 或低于 40，优先缩放 uY 保姿态稳定！
    const float headroom = fminf(980.0f - thr, thr - 40.0f);
    if (!land_active_ && headroom > 20.0f && (att_dem + fabsf(uY)) > headroom) {
      float avail_y = fmaxf(0.0f, headroom - att_dem);
      if (fabsf(uY) > avail_y) uY = (uY > 0.0f ? avail_y : -avail_y);
    }
    // Mathematically solved from Flight 1 (M1>>M4 => -R,-P) & Flight 2 (M2>>M3 => -R,+P):
    // The right-positive diagonal matches the archived v12 mixer. Reversing
    // feedback and allocation together preserves zero-command yaw damping.
    // M1=IO7(-R,-P,-Y), M2=IO6(-R,+P,+Y), M3=IO5(+R,-P,+Y), M4=IO4(+R,+P,-Y)
    float delta[4] = {-uR - uP - uY, -uR + uP + uY, uR - uP + uY, uR + uP - uY};
    // A negative motor command clamped independently adds unintended
    // collective during ramp-down. Retain the differential signs and ratios
    // but fit them to the available lower headroom on landing.
    float scale = 1.0f;
    if (land_active_) {
      const float low = fminf(fminf(delta[0], delta[1]), fminf(delta[2], delta[3]));
      if (low < -thr) scale = thr / -low;
    }
    int total = 0;
    for (int i = 0; i < 4; ++i) {
      out[i] = (int)clampf(thr + scale * delta[i], 0.0f, 980.0f);
      // After corroborated contact, do not turn a rebound or a gyro D spike
      // into new thrust on any motor. Airborne fallback retains attitude PID.
      if (contact_runout_) out[i] = (int)fminf(thr, (float)last_motor_[i]);
      last_motor_[i] = out[i];
      total += out[i];
    }
    last_collective_ = 0.25f * total;
    return false;
  }

 private:
  HorizontalBasis basis_;
  float trim_gx_ = 0, trim_gy_ = 0;
  void beginRampDown(float duration) {
    land_closed_ = false;
    alt_ref_m_ = pad_frac_ = pad_level_ = 0.0f;
    land_start_thr_ = last_collective_;
    land_t_ = 0.0f;
    ramp_duration_ = duration;
  }
  float land_start_z_ = 0.0f, land_touch_s_ = 0.0f, ramp_duration_ = 2.0f;
  float last_collective_ = 0.0f;
  static constexpr float descent_rate_ = .22f;
  int last_motor_[4] = {};
  float land_entry_delta_ = 0.0f, land_entry_climb_ = 0.0f, contact_impulse_s_ = 0.0f;
  bool contact_runout_ = false, close_pair_ = false, close_prev_ = false;
  bool land_closed_ = false;
  float tof_age_ = 1.0f;
  float heading_x_ = 1.0f, heading_y_ = 0.0f;
  float flow_age_ = 1.0f, flow_target_ = 0.0f;
  float pending_x_ = 0.0f, pending_y_ = 0.0f;
  float gyro_x_ = 0.0f, gyro_y_ = 0.0f, gyro_time_ = 0.0f;
  float gx_hist_[16] = {}, gy_hist_[16] = {};
  uint8_t g_hist_idx_ = 0;
  float az_bias_ = 0.0f;
  float d_sp_r_ = 0.0f, d_sp_p_ = 0.0f;
  float sp_px_f_ = 0.0f, sp_py_f_ = 0.0f, v_sp_x_ = 0.0f, v_sp_y_ = 0.0f, a_sp_x_ = 0.0f, a_sp_y_ = 0.0f;
  float taiji_t_ = 0.0f;
  float zen_tx_ = 0.0f, zen_ty_ = 0.0f;
  bool sp_init_ = false;
  float ivx_ = 0, ivy_ = 0, ipx_ = 0, ipy_ = 0, ir_ = 0, ip_ = 0;
  float prev_gx_ = 0, prev_gy_ = 0;
  float prev_g_x_ = 0, prev_g_y_ = 0, prev_g_z_ = 0;
  float alpha_x_ = 0, alpha_y_ = 0, alpha_z_ = 0;
  float bx1_ = 0, bx2_ = 0, by1_ = 0, by2_ = 0;
  float px1_ = 0, px2_ = 0, py1_ = 0, py2_ = 0;
  float last_uR_ = 0, last_uP_ = 0, uR_lag_ = 0, uP_lag_ = 0;
  float cmd_vf_f_ = 0, cmd_vr_f_ = 0;
  float rate_vcomp_ = 1.0f;
  float traj_blend_ = 0.0f;
  float sp_roll_slew_ = 0.0f, sp_pitch_slew_ = 0.0f;
  float vx_f_ = 0.0f, vy_f_ = 0.0f;
  float nx1_ = 0, nx2_ = 0, ny1_ = 0, ny2_ = 0;
  float mx1_ = 0, mx2_ = 0, my1_ = 0, my2_ = 0;
  float hover_calm_s_ = 0.0f;
  float imu_temp_ref_ = 25.0f, temp_gz_comp_ = 0.0f;
  bool imu_temp_init_ = false;
};
