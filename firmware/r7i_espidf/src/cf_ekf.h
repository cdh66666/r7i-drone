#pragma once
#include <math.h>
#include <stdint.h>
#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define R7I_HOT IRAM_ATTR
#pragma GCC push_options
#pragma GCC optimize("O2")
#else
#define R7I_HOT
#endif
#include "control_filters.h"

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
  explicit CfEkfController(HorizontalBasis basis = HorizontalBasis::ForwardRight)
      : basis_(basis), gyro_delay_(basis == HorizontalBasis::RightForward ? 5000 : 18000) {}
  // Crazyflie FlowDeck v2 physical constants (mm_flow.c)
  static constexpr float NPIX = 30.0f;
  static constexpr float THETAPIX = 4.2f * 3.14159265f / 180.0f;  // 0.07330 rad
  static constexpr float OMEGA_FACTOR = 1.25f;
  static constexpr float G = 9.81f;

  // V8.0：降低姿态环交越频率，配合两级内模约束中频回授。
  float kp_pos = 1.95f;
  float ki_pos = 0.0f;
  float kp_vel = 11.5f * (3.14159265f / 180.0f);
  float ki_vel = 3.2f * (3.14159265f / 180.0f);
  float kp_att = 5.9f;
  float kp_att_p = 5.9f;
  float kp_rate = 0.85f, ki_rate = 0.74f, kd_rate = 0.0178f;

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
    gyro_delay_.reset();
    s.dob_r = s.dob_p = 0;
    terrain_z_ = clearance_lift_ = 0.f;
    baro_age_ = 1.f;
    baro_ready_ = slope_active_ = false;
    slope_f_ = flat_time_ = 0;
    baro_pad_ = clampf(s.pz, .01f, .06f);
    predicted_z_ = false;
    az_bias_ = ground_bias_;
    flow_trust_ = flow_target_ = 0.0f;
    flow_age_ = 1.0f;
    pending_x_ = pending_y_ = 0.0f;
    s.vz = tof_vz_ = 0.0f;
    trim_gx_ = trim_gy_ = 0.0f;
  }

  static inline float R7I_HOT fast_atan2f(float y, float x) {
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

  // 飞行保护角以内用偶次多项式，超范围保留完整三角函数。
  static inline float tiltCos(float angle) {
    if (fabsf(angle) > 1.15f) return cosf(angle);
    const float u = angle * angle;
    return 1.0f + u * (-.5f + u * (1.f/24.f + u * (-1.f/720.f + u/40320.f)));
  }

  float correctedYawRate(float gz) const { return yawRight(gz - s.gz_bias - temp_gz_comp_); }

  // 积分器对长间隔限幅，光流相位和 D 项使用相邻有效样本的真实间隔。
  void sampleInterval(uint32_t us) {
    sample_us_ = us;
    if (!us || us > 4000) derivative_.primed = false;
  }

  void R7I_HOT predictImu(float ax_g, float ay_g, float az_g, float gx_rps, float gy_rps, float gz_rps, float dt) {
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
    float k_gz_air = (w_air > 0.5f && fabsf(correctedYawRate(gz_rps)) < 0.035f) ? (0.04f * dt) : 0.0f;
    s.gz_bias += (k_bias + k_gz_air) * (gz_rps - s.gz_bias - temp_gz_comp_);

    // Complementary attitude + online slow gyro bias tracking
    float gx = gx_rps - s.gx_bias + trim_gx_;
    float gy = gy_rps - s.gy_bias + trim_gy_;
    float gz = gz_rps - s.gz_bias - temp_gz_comp_;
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
    const uint32_t us = sample_us_ ? sample_us_ : (uint32_t)(dt * 1e6f + .5f);
    gyro_delay_.integrate(gx, gy, us, gyro_x_, gyro_y_);
    gyro_time_ += us * 1e-6f;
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

    const float a_trim = dt / (.18f + dt);
    quiet_r_ += a_trim * (clampf(ay_cg, -.12f, .12f) - quiet_r_);
    quiet_p_ += a_trim * (clampf(-ax_cg, -.12f, .12f) - quiet_p_);
    // 大于静止噪声的竖轴偏置也会改变重力方向和姿态可信度，连续淡入校正。
    const float z_offset = az_bias_ * clampf((fabsf(az_bias_) - .025f) * 25.f, 0.f, 1.f);
    const float gravity_z = az_cg - z_offset;
    float acc_r = fast_atan2f(ay_cg, gravity_z);
    float acc_p = fast_atan2f(-ax_cg, sqrtf(ay_cg * ay_cg + gravity_z * gravity_z));
    // Accelerometers measure specific force. With sustained thrust their
    // horizontal components are not a reliable gravity vector. Blend the
    // ground rate into a bounded in-air correction, 0.24 to 0.60 per second.
    const float deviation = fmaxf(0.0f, fabsf(a_dev - z_offset) - 0.02f) / 0.06f;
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
    // 平移时比力含机动分量，降低重力校正与零偏学习权重。
    const float attitude_trust = confidence * (1.f - .85f * fminf(1.f, manual_ * 2.f));
    const float alpha_att = dt * ((1.0f - w_air) * 3.584f + w_air * rate) * attitude_trust;
    s.roll += alpha_att * er;
    s.pitch += alpha_att * ep;
    // #016 修复持续悬停比力漂移：空中适度降低 Mahony 零偏积分增益，防止 CG 偏心倾角被误学成陀螺零偏导致 10 秒后慢漂
    constexpr float max_trim = 0.02094395f;  // 1.2 deg/s
    float ki = (0.045f + 0.065f * quiet) * dt * attitude_trust * w_air;
    float decay = 1.0f - (1.0f - w_air) * dt * 4.0f;
    trim_gx_ = clampf(trim_gx_ * decay + ki * clampf(er, -0.5236f, 0.5236f), -max_trim, max_trim);
    trim_gy_ = clampf(trim_gy_ * decay + ki * clampf(ep, -0.5236f, 0.5236f), -max_trim, max_trim);

    // World-frame horizontal acceleration prediction (tilt projection)
    // Continuous altitude weight w_air in [0, 1] (no hard switch!): smoothly damps ground drift when pz ~ 0
    // Native control axes. The mounting transform is in mounted_frame.h.
    float ax_b = -G * fast_sinf(s.pitch - s.dob_p) * w_air;
    float ay_b = G * fast_sinf(s.roll - s.dob_r) * w_air;
    float ax_w = heading_x_ * ax_b - heading_y_ * ay_b;
    float ay_w = heading_y_ * ax_b + heading_x_ * ay_b;
    float damp = 1.0f - (1.0f - w_air) * 4.0f * dt;
    const float vel_damp = 1.0f - (1.0f - w_air * flow_trust_) * 4.0f * dt;
    s.vx = (s.vx + ax_w * dt) * vel_damp;
    s.vy = (s.vy + ay_w * dt) * vel_damp;
    // ToF + 890Hz 垂直加速度计 az 互补预测（消除纯 ToF 差分 80ms 滞后）
    // 三轴比力完整投影到世界竖直轴，避免急加减速时横向分量伪装成坡面。
    const float vertical = (az_cg * cr + ay_cg * sr) * cp - ax_cg * sp - 1.f;
    if (s.pz < .06f && last_eff_thr_ == 0 && fabsf(vertical) < .15f)
      ground_bias_ += dt / (.20f + dt) * (vertical - ground_bias_);
    const float az_net = (vertical - az_bias_) * G;
    baro_age_ = fminf(1.f, baro_age_ + dt);
    if (baro_ready_ && baro_age_ < .22f) {
      baro_v_ = clampf(baro_v_ + az_net * dt, -2.f, 2.f);
      baro_z_ += baro_v_ * dt;
    }
    if (tof_initialized_) {
      predicted_z_ = true;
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
  void R7I_HOT updateFlow(int16_t dpixel_x, int16_t dpixel_y, float dt_flow, float gx_rps, float gy_rps,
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
    if (flow_age_ > 0.065f) {
      // 重获光流时从当前坐标续算，不能把积分位置清零后将飞行器拉回原点。
      pending_x_ = s.px;
      pending_y_ = s.py;
    }
    flow_age_ = 0.0f;
    float r33 = tiltCos(s.roll) * tiltCos(s.pitch);
    if (r33 < 0.25f) r33 = 0.25f;
    // Do not multiply a near-pad count by an assumed 80 mm of clearance.
    // 光流像素对应的尺度取决于脚下净空。
    float z_eff = fmaxf(s.pz - terrain_z_, 0.025f);
    const float liftConfidence = clampf((s.pz - 0.015f) / 0.025f, 0.0f, 1.0f);

    float scale = (dt_flow * NPIX) / THETAPIX;
    // ESP-IDF mapping: pitch+ (nose up) shifts floor like +vx, roll+ like -vy.
    // 实装板的横向旋转光流按黑匣子估计值略收缩，通用坐标保留原标定。
    const float factor_x = basis_ == HorizontalBasis::RightForward ? 1.48f : OMEGA_FACTOR;
    const float bx = ((float)dpixel_x / scale - factor_x * gy) * z_eff / r33;
    const float by = ((float)dpixel_y / scale + OMEGA_FACTOR * gx) * z_eff / r33;
    const float vx = heading_x_ * bx - heading_y_ * by;
    const float vy = heading_y_ * bx + heading_x_ * by;
    float dvx = vx - s.vx;
    float dvy = vy - s.vy;

    // 恢复 V5.1 黄金连续质量权重：灰地毯 fq=20..35 不误降权，保持坚如磐石的水平锁点！
    float q_w = clampf(quality_0_1, 0.0f, 1.0f);
    float q_soft = (q_w * q_w) / (q_w * q_w + 0.04f);
    float norm = sqrtf(dvx * dvx + dvy * dvy) * scale * r33 / z_eff;
    float huber = 1.0f / (1.0f + norm / 12.0f);
    // 锁点时降低整数像素对速度的扰动，位置锚仍使用每帧的实际位移。
    float k_gain = (.12f + .10f * manual_) * q_soft * huber * liftConfidence;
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

  float terrainM() const { return terrain_z_; }

  // 独立气压与惯性观测器。地面气压零点与测距光心间留有安装偏距。
  void updateBaro(float baro_alt_m, float dt_s) {
    if (!isfinite(baro_alt_m) || fabsf(baro_alt_m) > 4.f || !(dt_s > 0 && dt_s <= 1.f)) return;
    if (!hover_prev_ || land_active_ || s.pz < .23f || baro_age_ >= .22f) {
      baro_ready_ = false;
    }
    baro_age_ = 0.f;
    if (!baro_ready_) {
      baro_z_ = s.pz;
      baro_v_ = s.vz;
      baro_ready_ = hover_prev_ && !land_active_ && s.pz > .26f && flat_time_ > 2.5f;
      return;
    }
    const float e = clampf(baro_alt_m + baro_pad_ - baro_z_, -.15f, .15f) * fminf(dt_s, .1f);
    baro_z_ += .26f * e;
    baro_v_ += .25f * e;
    if (slope_active_) {
      // 若独立气压和惯导持续分离，加快速度校正。单个毛刺不足以切换增益。
      baro_error_ += (e - baro_error_ * fminf(dt_s, .1f)) * 2.f;
      if (fabsf(baro_error_) > .11f) {
        baro_v_ += 2.f * e;
        baro_z_ += 1.4f * e;
        az_bias_ = clampf(az_bias_ - .08f * e, -.15f, .15f);
      }
      // 坡面上给独立速度观测器加入弱阻尼，抑制持续的加计残差。
      baro_v_ *= 1.f - .1f * dt_s;
    }
  }

  // 测距先沿竖直方向投影，再区分地形与机身的位移。
  void R7I_HOT updateTof(float range_m, float dt_s = 0.020f) {
    if (!(range_m >= 0.0f && range_m <= 4.0f && dt_s > 0.0f && isfinite(dt_s))) return;
    float r33 = fmaxf(0.3f, tiltCos(s.roll) * tiltCos(s.pitch));
    float z_meas = range_m * r33;
    const bool restart = !tof_initialized_ || dt_s > 0.25f;
    if (restart) {
      tof_prev_z_ = z_meas;
      tof_vz_ = 0.0f;
      tof_initialized_ = true;
    }
    tof_age_ = 0.0f;
    const float elapsed = fminf(dt_s, 0.10f);
    const float previous_z = tof_prev_z_;
    float raw_vz = (z_meas - tof_prev_z_) / dt_s;
    tof_prev_z_ = z_meas;
    const bool flying = !land_active_ && s.pz > .20f && hover_prev_;
    const bool anchored = flying && baro_ready_ && baro_age_ < .22f;
    float err = z_meas + terrain_z_ - s.pz;
    const bool terrain_step = flying && fabsf(err) > .10f &&
                              (restart || fabsf(raw_vz - s.vz) > 1.5f);
    if (terrain_step) {
      // 两侧边沿都更新持久偏置，下一帧零差分也不会把台阶送进高度环。
      terrain_z_ = clampf(s.pz - z_meas, -1.5f, 1.5f);
      if (fabsf(terrain_z_) < .040f) terrain_z_ = 0;
      tof_vz_ = s.vz;
      slope_active_ = false;
      slope_f_ = 0;
      baro_z_ = s.pz;
      baro_v_ = s.vz;
      err = 0;
    }
    if (anchored && !terrain_step && !restart) {
      // 独立积分速度与测距位移不符时，连续估计坡面；平地重新捕获测距锚。
      const float slope = z_meas - previous_z - baro_v_ * dt_s;
      const float ground = baro_z_ - z_meas - terrain_z_;
      slope_f_ += elapsed / (.12f + elapsed) * (slope / dt_s - slope_f_);
      if (!slope_active_ && fabsf(slope_f_) > .064f && fabsf(ground) > .013f &&
          (s.vx*s.vx+s.vy*s.vy > .0064f || fabsf(ground) > .04f) && fabsf(s.vz) < .35f) {
        // 按测距周期和独立速度的回拉比例补偿坡面判定前混入的测距变化。
        baro_z_ = s.pz - elapsed * slope_f_;
        baro_v_ -= .12f * slope_f_;
        slope_active_ = true;
        baro_error_ = flat_time_ = 0;
      }
      if (slope_active_) {
        const float correction = clampf(baro_z_ - s.pz, -.08f, .08f);
        s.pz += elapsed * 2.5f * correction;
        s.vz += elapsed * (9.f * (baro_v_ - s.vz) + correction);
        tof_vz_ = s.vz;
        terrain_z_ = clampf(s.pz - z_meas, -1.5f, 1.5f);
        flat_time_ = fabsf(slope_f_) < .035f ? flat_time_ + elapsed : 0.f;
        if (flat_time_ > .32f || (flat_time_ > 0 && fabsf(terrain_z_) < .04f)) {
          if (fabsf(terrain_z_) < .04f) terrain_z_ = 0;
          slope_active_ = false;
        }
        predicted_z_ = false;
        return;
      }
      // 平地抑制惯性漂移，移动时保留独立的速度证据。
      baro_v_ += elapsed * 3.f * (s.vz - baro_v_);
      baro_z_ += elapsed * 1.6f * (s.pz - baro_z_);
    } else {
      slope_active_ = false;
      slope_f_ = 0;
    }
    if (!terrain_step) {
      tof_vz_ += elapsed / (0.045f + elapsed) * (clampf(raw_vz, -3.0f, 3.0f) - tof_vz_);
    }
    float huber = terrain_step ? 0.f : (anchored ? .24f : 1.f) * (1.0f / (1.0f + fabsf(err) / 0.25f));
    // 平地且测距连续时按预测与测量速度的创新跟踪空中振动引起的慢偏置。
    // 预热时快速收敛，气压锚就绪后减小增益，避免追逐测距量化噪声。
    if (flying && !restart && !terrain_step && predicted_z_ && fabsf(s.vz) < .20f) {
      flat_time_ = fminf(3.f, flat_time_ + elapsed);
      az_bias_ = clampf(az_bias_ + (anchored ? .0025f : .042f) * clampf(s.vz - tof_vz_, -.15f, .15f), -.15f, .15f);
    } else flat_time_ = 0;
    s.pz += elapsed / (0.045f + elapsed) * huber * err;
    s.vz += 0.35f * huber * (tof_vz_ - s.vz) + 1.8f * elapsed * huber * err;
    // 两帧测距间没有惯性预测时，距离残差含有整段正常位移，不能再积分一次。
    if (restart) s.vz = 0.0f;
    else if (!predicted_z_ && !terrain_step) s.vz = tof_vz_;
    predicted_z_ = false;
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

  // ADC 每 100 ms 更新，按真实时间跟随负载压降。保留 3.7 V 基准、限幅与指数。
  float vbat_comp_ = 1.0f;
  float R7I_HOT voltageFeedforward(float base_thr_pm, float vbat_v, float elapsed = .1f) {
    if (!isfinite(vbat_v) || vbat_v <= 0) return base_thr_pm * vbat_comp_;
    elapsed = clampf(elapsed, .001f, .25f);
    s.vbat_filt += elapsed / (.70f + elapsed) * (vbat_v - s.vbat_filt);
    const float x = 3.7f / clampf(s.vbat_filt, 2.65f, 4.35f) - 1.f;
    // 在固定电压区间展开 (1+x)^1.15，避免一次低频采样引入 Flash powf 峰值。
    vbat_comp_ = 1.f + x * (1.15f + x * (.08625f + x * (-.0244375f + x * (.01130234f - x * .00644234f))));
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

  void R7I_HOT resetIntegrators() {
    target_native_roll = target_native_pitch = 0;
    ivx_ = 0.0f;
    ivy_ = 0.0f;
    ipx_ = 0.0f;
    ipy_ = 0.0f;
    ir_ = 0.0f;
    ip_ = 0.0f;
    derivative_.primed = false;
    launch_blend_ = 1.0f;
    traj_blend_ = 0.0f;
    prev_sp_r_ = 0.0f;
    prev_sp_p_ = 0.0f;
    d_sp_r_ = d_sp_p_ = 0.0f;
    sp_px_f_ = sp_py_f_ = v_sp_x_ = v_sp_y_ = a_sp_x_ = a_sp_y_ = 0.0f;
    sp_init_ = absolute_target_ = false;
    taiji_t_ = 0.0f;
    zen_tx_ = zen_ty_ = 0.0f;
    last_uR_ = last_uP_ = uR_lag_ = uP_lag_ = 0.0f;
    damp_x_ = damp_y_ = 0;
    cmd_vf_f_ = cmd_vr_f_ = yaw_cmd_f_ = yaw_entry_ = 0.0f;
    turning_ = false;
    manual_ = cmd_af_ = cmd_ar_ = fast_ = 0;
    pilot_prev_ = false;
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

  // 切换绝对坐标导航和手飞时，清掉上一种坐标基准下的移动目标，保留内环配平。
  void changeReference(bool absolute) {
    manual_ = cmd_af_ = cmd_ar_ = fast_ = 0;
    pilot_prev_ = false;
    damp_x_ = s.vx;
    damp_y_ = s.vy;
    hold_x_ = absolute ? 0.f : s.px;
    hold_y_ = absolute ? 0.f : s.py;
    sp_px_f_ = absolute ? s.px : 0.f;
    sp_py_f_ = absolute ? s.py : 0.f;
    cmd_vf_f_ = cmd_vr_f_ = yaw_cmd_f_ = 0.f;
    turning_ = false;
    yaw_sp_ = s.yaw;
    sp_init_ = true;
    absolute_target_ = absolute;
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
  bool R7I_HOT computeMixer(float sp_px, float sp_py, float base_thr_pm, float gx_rps, float gy_rps, float dt,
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
      // 下降改用原始净空坐标，同时平移参考，保持入口误差和推力连续。
      if (terrain_z_ != 0.f && tof_initialized_) {
        alt_ref_m_ = fmaxf(0.f, alt_ref_m_ + tof_prev_z_ - s.pz);
        s.pz = tof_prev_z_;
        terrain_z_ = 0;
      }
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
        const float vz = clampf(s.vz, -2.0f, 2.0f);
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
        constexpr float braking_accel = 2.0f;  // m/s^2, reference scheduling only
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
        const float vz = clampf(s.vz, -2.0f, 2.0f);
        const float climbing = clampf(land_entry_climb_ / descent_rate_, 0.0f, 1.0f);
        const float brake = climbing * (1.0f - handover) * clampf(2.8f * vz, 0.f, 1.6f);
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
      // 室内深灰地毯 VL53L1X 可靠包络上限设为 1.20 m（保留协议 150 兼容）
      const float requested = clampf(alt_sp_m, 0.15f, 1.20f);
      // Preserve the handoff's 45 cm launch demand. Taller targets cannot
      // accumulate on the pad, and pilot changes in either direction use
      // the 380 mm/s reference limit of r7i_flight_cam.ino v12.19.
      const bool low = tof_age_ < .10f && tof_prev_z_ < .22f && terrain_z_ > .03f && s.pz > .23f;
      const float lift = low ? clampf(.22f - tof_prev_z_, 0.f, .020f) : 0.f;
      clearance_lift_ += clampf(lift - clearance_lift_, -.06f*dt, .05f*dt);
      const float goal = fminf(fminf(requested + clearance_lift_, 1.20f), 0.45f + fmaxf(0.0f, s.pz - 0.11f));
      if (!hover_prev_) {
        hold_x_ = absolute_target_ ? 0.f : s.px;
        hold_y_ = absolute_target_ ? 0.f : s.py;
        ivx_ = ivy_ = 0.0f;
        launch_blend_ = s.pz < .08f ? 0.0f : 1.0f;
        // 从当前实测高度起步，用受限参考速度爬升。
        alt_ref_m_ = clampf(s.pz, 0.0f, 1.50f);
      } else {
        const float max_step = 0.26f * dt;
        if (takeoff_ramp_ >= 0.45f || airborne_handover) {
          alt_ref_m_ += clampf(goal - alt_ref_m_, -0.34f * dt, max_step);
        }
        // 高空测距边缘软回落：短时丢帧时柔和带回可靠测距区，避免硬摔
        if (tof_age_ > 0.12f && s.pz > 0.90f) {
          alt_ref_m_ = fmaxf(0.85f, alt_ref_m_ - 0.22f * dt);
        }
      }
      // 贴地时预测器衰减加速度积分，从测距速度平滑过渡到融合速度。
      const float w = clampf((s.pz - .04f) / .07f, 0.f, 1.f);
      const float vz = clampf(tof_vz_ + w * (s.vz - tof_vz_), -2.0f, 2.0f);
      const float alt_err = clampf(alt_ref_m_ - s.pz, -0.6f, 0.6f);
      const float climb_limit = clampf(alt_ref_m_ - 0.07f, 0.08f, 0.38f);
      const float excess = clampf(vz - climb_limit, 0.0f, 0.60f);
      // 晚离地时高度参考已走远，限住追赶速度。离地过渡结束前淡出，不改变巡航阻尼。
      const float catch_up = clampf((s.pz - .14f) * 20.f, 0.f, 1.f) *
                             clampf((1.f - launch_blend_) * 4.f, 0.f, 1.f) *
                             clampf((alt_ref_m_ - .28f) * 10.f, 0.f, 1.f) *
                             clampf((alt_err - .015f) * 10.f, 0.f, 1.f);
      const float alt_pd = 220.0f * alt_err - kd * (vz + excess) - 160.f * catch_up * clampf(vz - .22f, 0.f, .55f);
      const float i_err = alt_err - fminf(fmaxf(0.0f, alt_err), 0.50f * excess);
      const float full_bat_boost = (vbat_comp_ < 1.0f) ? (1.0f / fmaxf(0.80f, vbat_comp_)) : 1.0f;
      if (!hover_prev_) {
        pad_level_ = clampf(s.pz, 0.010f, 0.060f);
        pad_frac_ = airborne_handover ? 0.0f : clampf((0.08f - s.pz) / 0.04f, 0.0f, 1.0f);
        // 换电、换载荷后保守采纳历史值，电压修正留给最终输出。
        const float pad_est = 408.0f + 0.85f * (clampf(saved_hover_thr_, 430.0f, 650.0f) - 430.0f);
        hover_thr_est_ += pad_frac_ * (pad_est - hover_thr_est_);
      }
      if (airborne_handover) {
        takeoff_ramp_ = 1.0f;
        hover_thr_est_ = clampf(last_eff_thr_ - alt_pd, 260.0f, 680.0f);
      }
      const float tilt_now = fmaxf(fabsf(s.roll), fabsf(s.pitch));
      const float level_scale = (pad_frac_ > 0.5f && tilt_now > 0.06f) ? 0.55f : 1.0f;
      takeoff_ramp_ = clampf(takeoff_ramp_ + dt * (4.2f * full_bat_boost * level_scale), 0.0f, 1.0f);
      const float rise = clampf((s.pz - pad_level_ - 0.004f) / 0.025f, 0.0f, 1.0f);
      pad_frac_ = fminf(pad_frac_, 1.0f - rise);
      const float speed = clampf(1.0f - fmaxf(vz - 0.03f, 0.0f) / 0.2f, 0.0f, 1.0f);
      const float tracking = clampf((alt_err - 0.015f) / 0.050f, 0.0f, 1.0f);
      const float trend = clampf(vz - 0.10f, 0.0f, 1.0f);
      // 离地后的上升惯性会暴露搜推过量，超过爬升参考时及时卸掉积分。
      const float unload = clampf((s.pz - alt_ref_m_ + .02f) * 12.f, 0.f, 1.f);
      const float air_rate = 125.0f * (i_err - (2.2f * tracking + 5.1f * unload) * trend);
      // 轻载时慢搜，重载且仍未离地才提速。检测到上升后停止搜索，避免悬停再次叠加。
      const float search = 76.0f + 2.0f * clampf(hover_thr_est_ - 445.0f, 0.0f, 150.0f);
      const float i_rate = air_rate + pad_frac_ * speed * (search - air_rate);
      hover_thr_est_ = clampf(hover_thr_est_ + i_rate * dt * takeoff_ramp_, 260.0f, 680.0f);
      // 低目标的额外起步推力仅在地面提供，随离地渐退，不写入悬停积分。
      const float feedback = alt_pd + 140.0f * fmaxf(0.32f - requested, 0.0f) * pad_frac_;
      const float ceiling = 820.0f - 120.0f * pad_frac_;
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

    // 近地先接入速度阻尼，位置权重由本次离地进度单独控制。
    const float air = clampf((s.pz - .030f) / .050f, 0, 1);
    const float near = clampf((s.pz - .015f) / .010f, 0, 1);
    // Near the pad, use light velocity braking only. The trust term fades
    // stale frames. Never let the near-field path learn a position trim.
    float w_pos = (air + 0.32f * near * (1.0f - air)) * flow_trust_;
    float pos_r = 0.0f, pos_p = 0.0f;
    if (use_pos_hold) {
      if (s.pz >= .055f && !land_active_) launch_blend_ = clampf(launch_blend_ + dt / .50f, 0, 1);
      const float lock = launch_blend_ * launch_blend_ * (3.f - 2.f * launch_blend_);
      const bool pilot = cmd_roll_rad != 0 || cmd_pitch_rad != 0;
      if (!pilot && pilot_prev_ && !land_active_ && !absolute_target_) {
        // 静止短按不保留虚假的倾角与速度指令。
        if (s.vx*s.vx+s.vy*s.vy < .0004f && gx_rps*gx_rps+gy_rps*gy_rps < .001f) {
          cmd_vf_f_ = cmd_vr_f_ = cmd_af_ = cmd_ar_ = 0;
          prev_sp_r_ = s.dob_r;
          prev_sp_p_ = s.dob_p;
          d_sp_r_ = d_sp_p_ = 0;
          last_uR_ = uR_lag_ = ir_;
          last_uP_ = uP_lag_ = ip_;
        }
      }
      pilot_prev_ = pilot;
      manual_ += clampf((pilot ? 1.f : 0.f) - manual_, -dt * .65f, dt * 9.f);
      const float amp = cmd_roll_rad*cmd_roll_rad + cmd_pitch_rad*cmd_pitch_rad;
      fast_ += clampf(clampf((amp - .010f) * 90.f, 0.f, 1.f) - fast_, -dt, dt * 8.f);
      // 制动时先减速再锁点，随手飞权重连续减小锚点跟随量。
      const float braking = clampf((manual_ - .16f)*3.f, 0.f, 1.f);
      const float follow = (pilot || launch_blend_ == 0) ? 1.f :
                           fmaxf((1.f - lock) * dt / (.065f + dt), braking * dt / (.012f + dt));
      if (!absolute_target_) {
        hold_x_ += follow * (s.px - hold_x_);
        hold_y_ += follow * (s.py - hold_y_);
      }
      // 速度指令与加速度前馈分别平滑，不向角速率环注入按键脉冲。
      const float dvf = -cmd_pitch_rad * 5.95f - cmd_vf_f_;
      const float dvr = cmd_roll_rad * 5.95f - cmd_vr_f_;
      const float a_cmd = dt / (.14f + dt);
      cmd_vf_f_ += a_cmd * dvf;
      cmd_vr_f_ += a_cmd * dvr;
      const float a_acc = dt / (.060f + dt);
      cmd_af_ += a_acc * (clampf(dvf / .14f, -1.25f, 1.25f) - cmd_af_);
      cmd_ar_ += a_acc * (clampf(dvr / .14f, -1.25f, 1.25f) - cmd_ar_);
      if (land_active_) cmd_vf_f_ = cmd_vr_f_ = cmd_af_ = cmd_ar_ = 0;
      const float cmd_af = cmd_af_, cmd_ar = cmd_ar_;
      const float cmd_vf = cmd_vf_f_;
      const float cmd_vr = cmd_vr_f_;
      const float cmd_vx = heading_x_ * cmd_vf - heading_y_ * cmd_vr;
      const float cmd_vy = heading_y_ * cmd_vf + heading_x_ * cmd_vr;
      const float cmd_ax = heading_x_ * cmd_af - heading_y_ * cmd_ar;
      const float cmd_ay = heading_y_ * cmd_af + heading_x_ * cmd_ar;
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
        auto ease = [=](float t, float dur, float a, float b, float& p, float& v, float& acc) {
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
      const float ex_raw = absolute_target_ ? sp_px_f_ - s.px : lock * (hold_x_ - s.px) + sp_px_f_;
      const float ey_raw = absolute_target_ ? sp_py_f_ - s.py : lock * (hold_y_ - s.py) + sp_py_f_;
      const float kp_p_eff = kp_pos + traj_blend_ * (2.65f - kp_pos);
      // 高空光流噪声放大时柔和衰减速度外环增益，防高空 1–2 Hz 钟摆振荡
      const float alt_damp = 1.0f - 0.20f * clampf((s.pz - 0.65f) / 0.55f, 0.0f, 1.0f);
      const float kp_v_eff = (kp_vel + traj_blend_ * (15.5f * 0.01745329f - kp_vel)) * alt_damp;
      float sp_vx = clampf(clampf(kp_p_eff * air * ex_raw, -0.85f, 0.85f) + 1.05f * ff_vx * air + cmd_vx, -0.95f, 0.95f);
      float sp_vy = clampf(clampf(kp_p_eff * air * ey_raw, -0.85f, 0.85f) + 1.05f * ff_vy * air + cmd_vy, -0.95f, 0.95f);
      // #007 轻度 10ms 速度反馈低通（降低运动微抖且不引发马桶圈）+ #010 外环积分抗饱和
      // V6.6-robust 零相位滞后速度反馈（直接用 EKF 融合速度 s.vx/s.vy，最大化相位裕度与抗干扰鲁棒性！）
      float evx = sp_vx - s.vx;
      float evy = sp_vy - s.vy;
      float w_i = auth * w_pos * air * lock * (1.f - fminf(1.f, 2.f * manual_));
      const float maxTilt = .075f + air * lock * (.023f + .046f * fast_);
      // 小误差降低光流噪声回授，强风、手飞与制动恢复速度阻尼。沿用原倾角限幅。
      const float e2 = evx*evx + evy*evy;
      const float calm = (1.f - manual_) * (1.f - traj_blend_) * air * lock;
      // 阵风判定使用已滤波的运动量，避免将单帧光流噪声放大。起飞阶段保留原权限。
      const float gust = clampf((s.pz - .30f) * 10.f, 0.f, 1.f) *
                         clampf((damp_x_*damp_x_ + damp_y_*damp_y_ - .004f) * 50.f, 0.f, 1.f);
      const float boost = manual_ + calm * gust;
      const float vel_k = kp_v_eff * (1.f - .86f * calm / (1.f + 50.f * e2)) + (.122f - 0.125f / (1.f + 90.f * e2)) * boost;
      // 小速度时仍需制动阻尼。只对速度低通，避免把锁点位置噪声引入慢速回摆。
      const float smooth = dt / (.080f + dt);
      damp_x_ += smooth * (s.vx - damp_x_);
      damp_y_ += smooth * (s.vy - damp_y_);
      const float damping = .105f * calm * (1.f - gust);
      const float sat_ff_x = (1.05f * ff_ax + .32f * cmd_ax + .54f * cmd_vx) * air / G - damping * damp_x_;
      const float sat_ff_y = (1.05f * ff_ay + .32f * cmd_ay + .54f * cmd_vy) * air / G - damping * damp_y_;
      const bool sat_x = fabsf(vel_k * evx + ivx_ + sat_ff_x) > maxTilt;
      const bool sat_y = fabsf(vel_k * evy + ivy_ + sat_ff_y) > maxTilt;
      if (!sat_x || (evx * ivx_ < 0.0f)) {
        ivx_ = clampf(ivx_ * (1.0f - (1.0f - w_i) * 4.0f * dt) + ki_vel * evx * dt * w_i, -0.14f, 0.14f);
      }
      if (!sat_y || (evy * ivy_ < 0.0f)) {
        ivy_ = clampf(ivy_ * (1.0f - (1.0f - w_i) * 4.0f * dt) + ki_vel * evy * dt * w_i, -0.14f, 0.14f);
      }
      const float tilt_x = vel_k * evx + ivx_ + sat_ff_x;
      const float tilt_y = vel_k * evy + ivy_ + sat_ff_y;
      const float forward = heading_x_ * tilt_x + heading_y_ * tilt_y;
      const float right = -heading_y_ * tilt_x + heading_x_ * tilt_y;
      // 仅在可信静悬时移交世界积分，正交变换后从原积分中扣除实际接收量。
      // 低速比力提供配平的独立观测。转向、平移与下降阶段冻结。
      if (w_i > .75f && manual_ < .01f && !pilot && !land_active_ && !absolute_target_ &&
          !traj_mode && fabsf(gz_rps) < .10f && fabsf(s.vz) < .12f && s.vx*s.vx+s.vy*s.vy < .01f) {
        const float ir = heading_x_ * ivy_ - heading_y_ * ivx_;
        const float ip = -heading_x_ * ivx_ - heading_y_ * ivy_;
        const float cap = .07853982f;
        const float dr = clampf(s.dob_r + dt * ir, -cap, cap) - s.dob_r;
        const float dp = clampf(s.dob_p + dt * ip, -cap, cap) - s.dob_p;
        ivx_ += heading_x_ * dp + heading_y_ * dr;
        ivy_ += heading_y_ * dp - heading_x_ * dr;
        s.dob_r = clampf(s.dob_r + dr + .85f * dt * (quiet_r_ - s.dob_r), -cap, cap);
        s.dob_p = clampf(s.dob_p + dp + .85f * dt * (quiet_p_ - s.dob_p), -cap, cap);
      }
      pos_p = -forward * w_pos;
      pos_r = right * w_pos;
    } else {
      ivx_ *= (1.0f - 4.0f * dt);
      ivy_ *= (1.0f - 4.0f * dt);
      cmd_vf_f_ = cmd_vr_f_ = cmd_af_ = cmd_ar_ = fast_ = 0.f;
      pilot_prev_ = false;
      manual_ = 0;
      damp_x_ = damp_y_ = 0.f;
    }

    const float direct_stick = use_pos_hold ? air * (1.0f - w_pos) : 1.0f;
    // 光流权重不足时的直接倾角通道也走同一条输入斜坡，避免按键边沿穿透。
    const float stick_p = use_pos_hold ? -cmd_vf_f_ / 5.95f : cmd_pitch_rad;
    const float stick_r = use_pos_hold ? cmd_vr_f_ / 5.95f : cmd_roll_rad;
    // 每轴在机体配平两侧留出等量机动空间，直通与光流通道共用包络。
    const float tr = use_pos_hold ? air * s.dob_r : 0.f;
    const float tp = use_pos_hold ? air * s.dob_p : 0.f;
    const float limit = use_pos_hold ? .098f + .046f * fast_ : .35f;
    const float lim_p = fminf(limit, .14f + .05f * fast_ - fabsf(tp));
    const float lim_r = fminf(limit, .14f + .05f * fast_ - fabsf(tr));
    float sp_pitch = tp + clampf(pos_p + direct_stick * stick_p, -lim_p, lim_p);
    float sp_roll = tr + clampf(pos_r + direct_stick * stick_r, -lim_r, lim_r);
    target_native_roll = sp_roll;
    target_native_pitch = sp_pitch;
    const float a_ff = dt / (0.035f + dt);
    d_sp_r_ += a_ff * (clampf((sp_roll - prev_sp_r_) / fmaxf(dt, 0.0005f), -3.0f, 3.0f) - d_sp_r_);
    d_sp_p_ += a_ff * (clampf((sp_pitch - prev_sp_p_) / fmaxf(dt, 0.0005f), -3.0f, 3.0f) - d_sp_p_);
    prev_sp_r_ = sp_roll;
    prev_sp_p_ = sp_pitch;
    const float ff_att_w = .10f + .12f * traj_blend_ + .15f * manual_;
    float sp_gr = kp_att * (sp_roll - s.roll) + ff_att_w * d_sp_r_ + s.pitch * yaw_cmd_f_;
    float sp_gp = kp_att_p * (sp_pitch - s.pitch) + ff_att_w * d_sp_p_ - s.roll * yaw_cmd_f_;

    // 两级低通之差估计执行器尚未释放的中频速率，直流配平仍由真实角速率误差积分。
    const float gx_raw = gx_rps - s.gx_bias + trim_gx_;
    const float gy_raw = gy_rps - s.gy_bias + trim_gy_;
    constexpr float SMITH_K_RAD = 3.4f * (3.14159265f / 180.0f);
    const float er_true = sp_gr - gx_raw;
    const float ep_true = sp_gp - gy_raw;
    const float er = er_true - SMITH_K_RAD * (last_uR_ - uR_lag_) * auth;
    const float ep = ep_true - SMITH_K_RAD * (last_uP_ - uP_lag_) * auth;
    // Smoothly bleed integrators at low throttle and ramp in continuously with auth.
    // 仅在彻底贴地未离地（pad_frac_ > 0.72）时锁内环积分，离地前高推力段提前释放部分积分抵消静态偏心
    float ground_lock = clampf((pad_frac_ - 0.72f) / 0.28f, 0.0f, 1.0f);
    ground_lock *= 1.0f - 0.65f * clampf((eff_thr_pm - 480.0f) / 100.0f, 0.0f, 1.0f);
    const float auth_i = auth * (1.0f - ground_lock);
    float bleed = 1.0f - (1.0f - auth_i) * 6.0f * dt;
    if (bleed < 0.0f) bleed = 0.0f;
    // 大幅手飞过渡期间不把尚未跟上的前馈学成永久配平。
    const float trim = ki_rate * dt * 57.2958f * auth_i;
    ir_ = clampf(ir_ * bleed + trim * er_true * (1.f - manual_ * clampf(fabsf(er_true)*3.f, 0.f, 1.f)), -120.0f, 120.0f);
    ip_ = clampf(ip_ * bleed + trim * ep_true * (1.f - manual_ * clampf(fabsf(ep_true)*3.f, 0.f, 1.f)), -120.0f, 120.0f);

    float dr, dp;
    derivative_.update(gx_raw, gy_raw, sample_us_ ? sample_us_ * 1e-6f : dt, dr, dp);

    // 以实际步长更新，混控单位为千分值。
    float uR = (kp_rate * er * 57.2958f + ir_ - kd_rate * dr * 57.2958f) * auth;
    float uP = (kp_rate * ep * 57.2958f + ip_ - kd_rate * dp * 57.2958f) * auth;
    const float a_motor = dt / (.055f + dt), a_lag = dt / (.064f + dt);
    last_uR_ += a_motor * (uR - last_uR_);
    last_uP_ += a_motor * (uP - last_uP_);
    uR_lag_ += a_lag * (last_uR_ - uR_lag_);
    uP_lag_ += a_lag * (last_uP_ - uP_lag_);
    // 偏航起步 80 ms，松键后以 45 ms 时间常数减速。
    const float a_yc = dt / ((cmd_yaw_rps == 0 ? .045f : .080f) + dt);
    yaw_cmd_f_ += a_yc * (cmd_yaw_rps - yaw_cmd_f_);
    // 连续积分平滑角速率，转弯时保留克服恒定反扭矩所需的航向误差。
    // 限制积分超前量，避免卡滞后松键仍长时间追转。降落时取消残余转向。
    if (!use_pos_hold || !hover_prev_ || (land_active_ && land_t_ <= dt)) yaw_sp_ = s.yaw;
    const bool turn = use_pos_hold && !land_active_ && cmd_yaw_rps != 0;
    if (turn && !turning_) yaw_entry_ = clampf(yaw_sp_ - s.yaw, -.12f, .12f);
    if (!turn && turning_ && use_pos_hold && !land_active_) {
      // 松键后以当前航向重新锁定，并继承转向前的配平；已停转时不追逐积累的欠转量。
      yaw_sp_ = s.yaw + yaw_entry_;
      const float actual = correctedYawRate(gz_rps);
      yaw_cmd_f_ = clampf(yaw_cmd_f_, fminf(0.f, actual), fmaxf(0.f, actual));
    }
    turning_ = turn;
    if (land_active_) yaw_cmd_f_ = 0;
    hover_prev_ = use_pos_hold;
    const float heading_error = use_pos_hold ?
        clampf((yaw_sp_ - s.yaw) + yaw_cmd_f_ * dt, -.12f, .12f) : 0;
    yaw_sp_ = s.yaw + heading_error;
    const float yaw_rate_cmd = yaw_cmd_f_ + 3.0f * heading_error;
    // #005 偏航-横滚/俯仰反扭矩解耦 + #006 AirMode 饱和优先级（姿态优先，先压偏航余量防低电翻机！）
    const float att_dem = fabsf(uR) + fabsf(uP);
    const float yaw_cap = clampf(115.0f - 0.35f * fmaxf(0.0f, att_dem - 80.0f), 35.0f, 115.0f);
    float uY =
        clampf(1.6f * (yaw_rate_cmd - correctedYawRate(gz_rps)) * 57.2958f * auth, -yaw_cap, yaw_cap);

    // #012 前倾推力余弦补偿：加速前飞倾斜时不掉高
    const float tilt_cos = fmaxf(0.85f, tiltCos(s.roll) * tiltCos(s.pitch));
    float thr = (eff_thr_pm / tilt_cos) * vbat_comp_;
    if (!isfinite(thr) || !isfinite(uR) || !isfinite(uP) || !isfinite(uY)) return true;
    // #006 AirMode：若叠加偏航后任一电机将超 980 或低于 40，优先缩放 uY 保姿态稳定！
    // 降落入口保存的是已补偿的实际均值，避免再次倾斜补偿突破上限。
    if (land_active_) thr = fminf(thr, land_start_thr_);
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
  FlowGyroDelay gyro_delay_;
  uint32_t sample_us_ = 0;
  bool predicted_z_ = false;
  float az_bias_ = 0.0f, ground_bias_ = 0, flat_time_ = 0;
  float terrain_z_ = 0, clearance_lift_ = 0, slope_f_ = 0;
  float baro_z_ = 0, baro_v_ = 0, baro_error_ = 0, baro_pad_ = .02f, baro_age_ = 1;
  bool baro_ready_ = false, slope_active_ = false;
  float d_sp_r_ = 0.0f, d_sp_p_ = 0.0f;
  float sp_px_f_ = 0.0f, sp_py_f_ = 0.0f, v_sp_x_ = 0.0f, v_sp_y_ = 0.0f, a_sp_x_ = 0.0f, a_sp_y_ = 0.0f;
  float taiji_t_ = 0.0f;
  float zen_tx_ = 0.0f, zen_ty_ = 0.0f;
  bool sp_init_ = false, absolute_target_ = false;
  float ivx_ = 0, ivy_ = 0, ipx_ = 0, ipy_ = 0, ir_ = 0, ip_ = 0;
  RateDerivative derivative_;
  float launch_blend_ = 1.0f;
  float prev_g_x_ = 0, prev_g_y_ = 0, prev_g_z_ = 0;
  float alpha_x_ = 0, alpha_y_ = 0, alpha_z_ = 0;
  float last_uR_ = 0, last_uP_ = 0, uR_lag_ = 0, uP_lag_ = 0;
  float cmd_vf_f_ = 0, cmd_vr_f_ = 0;
  float traj_blend_ = 0.0f;
  float manual_ = 0, fast_ = 0;
  float cmd_af_ = 0, cmd_ar_ = 0, quiet_r_ = 0, quiet_p_ = 0;
  bool pilot_prev_ = false;
  float damp_x_ = 0, damp_y_ = 0;
  float imu_temp_ref_ = 25.0f, temp_gz_comp_ = 0.0f;
  bool imu_temp_init_ = false;
  float yaw_cmd_f_ = 0.0f, yaw_entry_ = 0.0f;
  bool turning_ = false;
};

#if defined(ESP_PLATFORM)
#pragma GCC pop_options
#endif
#undef R7I_HOT
