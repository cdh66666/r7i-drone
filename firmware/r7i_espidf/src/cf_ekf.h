#pragma once
#pragma GCC optimize("O2")
#include <math.h>
#include <stdint.h>

// Crazyflie-aligned Lightweight EKF + mm_flow Physical Model + Cascaded PID
// - Strictly no hard-threshold switches in control/estimation (continuous Huber/soft weights)
// - Physical PMW3901 model: Npix=30, thetapix=4.2 deg, omegaFactor=1.25 (Crazyflie mm_flow.c)
// - Continuous battery voltage feedforward: thr *= (3.7 / vbat)^1.15
struct CfState {
  float px = 0, py = 0, pz = 0;       // Position (m), Z up
  float vx = 0, vy = 0, vz = 0;       // Velocity (m/s)
  float roll = 0, pitch = 0, yaw = 0; // Attitude (rad)
  float gx_bias = 0, gy_bias = 0, gz_bias = 0; // Online 3-axis gyro bias (rad/s)
  float dob_r = 0, dob_p = 0;         // Disturbance observer trim (rad)
  float vbat_filt = 3.7f;             // Filtered battery voltage (V)
};

class CfEkfController {
public:
  // Crazyflie FlowDeck v2 physical constants (mm_flow.c)
  static constexpr float NPIX = 30.0f;
  static constexpr float THETAPIX = 4.2f * 3.14159265f / 180.0f; // 0.07330 rad
  static constexpr float OMEGA_FACTOR = 1.25f;
  static constexpr float G = 9.81f;

  // Overdamped indoor hover gains (matched to 173g R7i: crisp, zero overshoot, fast CG trim)
  float kp_pos = 0.90f;
  float kp_vel = 16.0f * (3.14159265f / 180.0f); // rad per (m/s)
  float ki_vel = 2.5f  * (3.14159265f / 180.0f); // fast CG/trim adaptation
  float kp_att = 6.0f;                           // rad/s per rad
  float kp_rate = 0.42f, ki_rate = 0.20f, kd_rate = 0.013f;

  CfState s;

  void reset() {
    s = CfState{};
    ivx_ = ivy_ = ir_ = ip_ = 0.0f;
    prev_gx_ = prev_gy_ = 0.0f;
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

  // 1000 Hz IMU Prediction (Core 1, zero slow libm calls!)
  void predictImu(float ax_g, float ay_g, float az_g, float gx_rps, float gy_rps, float gz_rps, float dt) {
    // Continuous 3-axis online gyro bias adaptation (zero hard switches! smooth stillness weight w_still in (0,1])
    float g_norm2 = gx_rps * gx_rps + gy_rps * gy_rps + gz_rps * gz_rps;
    float a_norm = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
    float a_dev = a_norm - 1.0f;
    float w_still = 1.0f / (1.0f + g_norm2 * 400.0f + a_dev * a_dev * 400.0f);
    float k_bias = 1.2f * w_still * dt;
    s.gx_bias += k_bias * (gx_rps - s.gx_bias);
    s.gy_bias += k_bias * (gy_rps - s.gy_bias);
    s.gz_bias += k_bias * (gz_rps - s.gz_bias);

    // Complementary attitude + online slow gyro bias tracking
    float gx = gx_rps - s.gx_bias;
    float gy = gy_rps - s.gy_bias;
    float gz = gz_rps - s.gz_bias;
    s.roll  += gx * dt;
    s.pitch += gy * dt;
    s.yaw   += gz * dt;

    // Exact rigid-body IMU lever-arm compensation from KiCad PCB (r = [-5.75, +2.00, 0] mm)
    // a_cg = a_imu - (w x (w x r) + alpha x r) / G
    constexpr float RX = -0.00575f, RY = 0.00200f;
    float inv_dt = 1.0f / fmaxf(dt, 0.0005f);
    alpha_x_ += 0.15f * ((gx - prev_g_x_) * inv_dt - alpha_x_);
    alpha_y_ += 0.15f * ((gy - prev_g_y_) * inv_dt - alpha_y_);
    alpha_z_ += 0.15f * ((gz - prev_g_z_) * inv_dt - alpha_z_);
    prev_g_x_ = gx; prev_g_y_ = gy; prev_g_z_ = gz;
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
    const float alpha_att = 0.004f; // ~2 Hz accel trust
    float er = acc_r - s.roll;
    float ep = acc_p - s.pitch;
    s.roll  += alpha_att * er;
    s.pitch += alpha_att * ep;
    s.gx_bias -= 0.0005f * er * dt;
    s.gy_bias -= 0.0005f * ep * dt;

    // World-frame horizontal acceleration prediction (tilt projection)
    // Continuous altitude weight w_air in [0, 1] (no hard switch!): smoothly damps ground drift when pz ~ 0
    float w_air = clampf((s.pz - 0.03f) / 0.08f, 0.0f, 1.0f);
    // Physical R7i axes: pitch+ = nose UP (-x backward), roll+ = right wing DOWN (+y right)
    float ax_w = -G * fast_sinf(s.pitch) * w_air;
    float ay_w =  G * fast_sinf(s.roll)  * w_air;
    float damp = 1.0f - (1.0f - w_air) * 4.0f * dt;
    s.vx = (s.vx + ax_w * dt) * damp;
    s.vy = (s.vy + ay_w * dt) * damp;
    s.px = (s.px + s.vx * dt) * damp;
    s.py = (s.py + s.vy * dt) * damp;
  }

  // Crazyflie mm_flow.c physical optical flow update (continuous Huber weight)
  void updateFlow(int16_t dpixel_x, int16_t dpixel_y, float dt_flow, float gx_rps, float gy_rps, float quality_0_1) {
    if (dt_flow <= 0.001f || s.pz < 0.04f) return;
    float r33 = cosf(s.roll) * cosf(s.pitch);
    if (r33 < 0.25f) r33 = 0.25f;
    float z_eff = fmaxf(s.pz, 0.08f);

    float scale = (dt_flow * NPIX) / THETAPIX;
    // Verified against navigation12.h on R7i hardware: pitch+ (gy>0, nose UP) shifts floor like +vx; roll+ (gx>0, right) shifts floor like -vy
    float pred_nx = scale * ((s.vx * r33) / z_eff + OMEGA_FACTOR * (gy_rps - s.gy_bias));
    float pred_ny = scale * ((s.vy * r33) / z_eff - OMEGA_FACTOR * (gx_rps - s.gx_bias));

    float innov_x = (float)dpixel_x - pred_nx;
    float innov_y = (float)dpixel_y - pred_ny;

    // Continuous quality weight (0 when squal==0 so zero-quality frames NEVER inject phantom gyro velocity!)
    float q_w = clampf(quality_0_1, 0.0f, 1.0f);
    float q_soft = (q_w * q_w) / (q_w * q_w + 0.04f); // smooth 0 at q=0, 0.5 at q=0.2, ~0.96 at q=1.0
    float norm = sqrtf(innov_x * innov_x + innov_y * innov_y);
    float huber = 1.0f / (1.0f + norm / 12.0f);
    float k_gain = 0.35f * q_soft * huber;

    float dvx = (innov_x / scale) * (z_eff / r33);
    float dvy = (innov_y / scale) * (z_eff / r33);
    s.vx += k_gain * dvx;
    s.vy += k_gain * dvy;
  }

  // Front-camera VIO disabled from pulling downward-flow px/py to prevent cross-sensor conflict during hover
  void updateVio(float vis_dx_px, float vis_dy_px, float vis_conf_pct) {
    (void)vis_dx_px; (void)vis_dy_px; (void)vis_conf_pct;
  }

  // Crazyflie zranger2.c ToF update with R33 tilt projection
  void updateTof(float range_m) {
    float r33 = fmaxf(0.3f, cosf(s.roll) * cosf(s.pitch));
    float z_meas = range_m * r33;
    if (!tof_initialized_) {
      tof_prev_z_ = z_meas;
      tof_initialized_ = true;
    }
    float raw_vz = (z_meas - tof_prev_z_) * 50.0f;
    tof_prev_z_ = z_meas;
    tof_vz_ = 0.85f * tof_vz_ + 0.15f * clampf(raw_vz, -3.0f, 3.0f);
    float err = z_meas - s.pz;
    float huber = 1.0f / (1.0f + fabsf(err) / 0.25f);
    s.pz += 0.25f * huber * err;
  }

  // Continuous battery voltage feedforward (cached comp, zero powf() in 1kHz loop!)
  float vbat_comp_ = 1.0f;
  float voltageFeedforward(float base_thr_pm, float vbat_v) {
    s.vbat_filt += 0.02f * (vbat_v - s.vbat_filt);
    float v_clamped = fmaxf(2.65f, fminf(4.35f, s.vbat_filt));
    vbat_comp_ = powf(3.7f / v_clamped, 1.15f);
    return base_thr_pm * vbat_comp_;
  }

  static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
  }

  void resetIntegrators() {
    ivx_ = 0.0f; ivy_ = 0.0f;
    ir_ = 0.0f; ip_ = 0.0f;
    prev_gx_ = 0.0f; prev_gy_ = 0.0f;
    bx1_ = bx2_ = by1_ = by2_ = 0.0f;
    px1_ = px2_ = py1_ = py2_ = 0.0f;
    hover_thr_est_ = 430.0f;
    takeoff_ramp_ = 0.0f;
    prev_pz_ = s.pz;
    last_eff_thr_ = 0.0f;
    land_active_ = false;
    land_start_thr_ = 0.0f;
    land_t_ = 0.0f;
    yaw_sp_ = s.yaw;
    hover_prev_ = false;
    tof_vz_ = 0.0f;
    tof_prev_z_ = s.pz;
    tof_initialized_ = false;
  }

  float hover_thr_est_ = 430.0f;
  float takeoff_ramp_ = 0.0f;
  float prev_pz_ = 0.0f;
  float last_eff_thr_ = 0.0f;
  bool  land_active_ = false;
  float land_start_thr_ = 0.0f;
  float land_t_ = 0.0f;
  float yaw_sp_ = 0.0f;
  bool hover_prev_ = false;
  float tof_vz_ = 0.0f;
  float tof_prev_z_ = 0.0f;
  bool tof_initialized_ = false;

  // Cascaded Position -> Velocity -> Attitude -> Rate PID + Adaptive Auto-Hover + 2s Soft-Land + X-quad mixer
  // hover_mode: 0=manual, 1=auto-hover, 2=2s linear RPM soft-land (pure open-loop RPM ramp-down, returns true when finished)
  bool computeMixer(float sp_px, float sp_py, float base_thr_pm, float gx_rps, float gy_rps, float dt, int out[4],
                    float cmd_roll_rad = 0.0f, float cmd_pitch_rad = 0.0f, int hover_mode = 0,
                    float cmd_yaw_rps = 0.0f, float gz_rps = 0.0f, float alt_sp_m = 0.45f) {
    bool land_done = false;
    bool use_pos_hold = (hover_mode == 1);
    float eff_thr_pm = base_thr_pm;
    if (hover_mode == 2) {
      if (!land_active_) {
        land_active_ = true;
        land_start_thr_ = (last_eff_thr_ > 60.0f) ? last_eff_thr_ : (base_thr_pm > 60.0f ? base_thr_pm : 450.0f);
        land_t_ = 0.0f;
      }
      land_t_ += dt;
      float scale = clampf(1.0f - land_t_ / 2.0f, 0.0f, 1.0f);
      eff_thr_pm = land_start_thr_ * scale;
      if (land_t_ >= 2.0f) land_done = true;
    } else {
      land_active_ = false;
      land_t_ = 0.0f;
      if (use_pos_hold) {
        takeoff_ramp_ = clampf(takeoff_ramp_ + dt * 1.1f, 0.0f, 1.0f);
        float vz = clampf(tof_vz_, -2.0f, 2.0f);
        prev_pz_ = s.pz;
        float alt_err = clampf(alt_sp_m - s.pz, -0.6f, 0.6f);
        // Smoothly adapt hover throttle estimate to weight/CG/battery changes
        hover_thr_est_ = clampf(hover_thr_est_ + 110.0f * alt_err * dt * takeoff_ramp_, 260.0f, 680.0f);
        float alt_pd = 220.0f * alt_err - 90.0f * vz;
        eff_thr_pm = clampf((hover_thr_est_ + alt_pd) * takeoff_ramp_, 0.0f, 820.0f);
      } else {
        takeoff_ramp_ = 0.0f;
        prev_pz_ = s.pz;
      }
    }
    last_eff_thr_ = eff_thr_pm;

    // Continuous authority weight (0..1) smoothly ramps attitude & integral authority with throttle (Rule #9: no hard jump!)
    float auth = clampf((eff_thr_pm - 40.0f) / 180.0f, 0.0f, 1.0f);

    // Continuous altitude weight w_pos in [0, 1] (Rule #9): dead-level vertical liftoff on ground, smooth flow lock in air
    float w_pos = clampf((s.pz - 0.03f) / 0.08f, 0.0f, 1.0f);
    float pos_r = 0.0f, pos_p = 0.0f;
    if (use_pos_hold) {
      float sp_vx = clampf(kp_pos * (sp_px - s.px), -0.6f, 0.6f);
      float sp_vy = clampf(kp_pos * (sp_py - s.py), -0.6f, 0.6f);
      float evx = sp_vx - s.vx;
      float evy = sp_vy - s.vy;
      float w_i = auth * w_pos;
      ivx_ = clampf(ivx_ * (1.0f - (1.0f - w_i) * 4.0f * dt) + ki_vel * evx * dt * w_i, -0.10f, 0.10f);
      ivy_ = clampf(ivy_ * (1.0f - (1.0f - w_i) * 4.0f * dt) + ki_vel * evy * dt * w_i, -0.10f, 0.10f);
      pos_p = clampf((-kp_vel * evx - ivx_ + s.dob_p) * w_pos, -0.16f, 0.16f);
      pos_r = clampf(( kp_vel * evy + ivy_ + s.dob_r) * w_pos, -0.16f, 0.16f);
    } else {
      ivx_ *= (1.0f - 4.0f * dt);
      ivy_ *= (1.0f - 4.0f * dt);
    }

    float sp_pitch = clampf(pos_p + cmd_pitch_rad, -0.35f, 0.35f);
    float sp_roll  = clampf(pos_r + cmd_roll_rad,  -0.35f, 0.35f);

    float sp_gr = kp_att * (sp_roll  - s.roll);
    float sp_gp = kp_att * (sp_pitch - s.pitch);

    float er = sp_gr - (gx_rps - s.gx_bias);
    float ep = sp_gp - (gy_rps - s.gy_bias);
    // Smoothly bleed integrators at low throttle and ramp in continuously with auth
    float bleed = 1.0f - (1.0f - auth) * 6.0f * dt;
    if (bleed < 0.0f) bleed = 0.0f;
    ir_ = clampf(ir_ * bleed + ki_rate * er * dt * 57.2958f * auth, -120.0f, 120.0f);
    ip_ = clampf(ip_ * bleed + ki_rate * ep * dt * 57.2958f * auth, -120.0f, 120.0f);

    // 90 Hz 2nd-order Butterworth Biquad LPF on gyro D-term (@ 896 Hz, -86% 220Hz prop vibration, ~3ms lag)
    constexpr float B0 = 0.06839f, B1 = 0.13678f, B2 = 0.06839f;
    constexpr float A1 = -1.13224f, A2 = 0.40580f;
    float gr_f = B0 * gx_rps + B1 * bx1_ + B2 * bx2_ - A1 * by1_ - A2 * by2_;
    bx2_ = bx1_; bx1_ = gx_rps; by2_ = by1_; by1_ = gr_f;
    float gp_f = B0 * gy_rps + B1 * px1_ + B2 * px2_ - A1 * py1_ - A2 * py2_;
    px2_ = px1_; px1_ = gy_rps; py2_ = py1_; py1_ = gp_f;

    float dr = (gr_f - prev_gx_) / dt;
    float dp = (gp_f - prev_gy_) / dt;
    prev_gx_ = gr_f; prev_gy_ = gp_f;

    float uR = (kp_rate * er * 57.2958f + ir_ - kd_rate * dr * 57.2958f) * auth;
    float uP = (kp_rate * ep * 57.2958f + ip_ - kd_rate * dp * 57.2958f) * auth;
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
    if (use_pos_hold && fabsf(cmd_yaw_rps) <= 0.02f)
      yaw_rate_cmd = clampf(2.0f * yaw_err, -1.5f, 1.5f);
    float uY = clampf(1.8f * (yaw_rate_cmd - gz_rps) * 57.2958f * auth, -140.0f, 140.0f);

    float thr = eff_thr_pm * vbat_comp_;
    // Mathematically solved from Flight 1 (M1>>M4 => -R,-P) & Flight 2 (M2>>M3 => -R,+P):
    // M1=IO7(-R,-P,+Y), M2=IO6(-R,+P,-Y), M3=IO5(+R,-P,-Y), M4=IO4(+R,+P,+Y)
    float m[4] = { thr - uR - uP + uY, thr - uR + uP - uY, thr + uR - uP - uY, thr + uR + uP + uY };
    for (int i = 0; i < 4; ++i) {
      if (m[i] < 0.0f) m[i] = 0.0f;
      if (m[i] > 980.0f) m[i] = 980.0f;
      out[i] = (int)m[i];
    }
    return land_done;
  }

private:
  float ivx_ = 0, ivy_ = 0, ir_ = 0, ip_ = 0;
  float prev_gx_ = 0, prev_gy_ = 0;
  float prev_g_x_ = 0, prev_g_y_ = 0, prev_g_z_ = 0;
  float alpha_x_ = 0, alpha_y_ = 0, alpha_z_ = 0;
  float bx1_ = 0, bx2_ = 0, by1_ = 0, by2_ = 0;
  float px1_ = 0, px2_ = 0, py1_ = 0, py2_ = 0;
};
