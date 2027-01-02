// 主机端封闭回路。两个版本使用同一套机体、传感器和输入，只在编译时更换包含目录。
#include "mounted_frame.h"
#include <algorithm>
#include <cmath>
#include <random>

namespace {
constexpr int hz = 896;
constexpr double dt = 1.0 / hz, rad = 0.0174532925199433, g = 9.81;
struct Cmd { double right, pitch, turn, height, wind, longitudinal; };
struct Row {
  double t, x, y, z, vx, vy, roll, pitch, rollSp, pitchSp, m0, m1, m2, m3;
  double ax, ay, trueR, trueP, yaw, vxEst, vyEst, trust, zEst, p, q, r;
};
struct Config {
  double loss, delay, tau, br, bp, drag, damping, inertiaR, inertiaP, timeScale, sag;
  double flowNoise, opticalR, opticalP, opticalDelay, torqueR, torqueP, gyroNoise;
  double seed, hold, shape, link, att, kp, kd, kin, tiltDrag, imudelay, noiseScale;
};
struct Sample {
  double sx, sy, sz, wx, wy, wz, dx, dy, range;
  int motor[4];
};
}

// 输入与输出均为每秒一百行，内部不做遥测回灌，返回完成的行数。
extern "C" __declspec(dllexport) int fly(const Config& c, const Cmd* script, int rows, Row* data) {
  R7iMountedController f;
  f.saved_hover_thr_ = 617;
  f.s.pz = .020f;
  f.resetFlight();
  if (c.att) { f.kp_att_p = c.att; f.kp_att = c.att; }
  if (c.kp) f.kp_rate = c.kp;
  if (c.kd) f.kd_rate = c.kd;
  if (c.kin) f.ki_rate = c.kin;
  std::mt19937 rng((unsigned)c.seed);
  std::normal_distribution<double> dist;
  auto noise = [&]() { return dist(rng); };
  Sample ring[256]{};
  int k = 0, lastFlow = 0, lastTof = 0, spikes = 0;
  double x = 0, y = 0, z = .020, vx = 0, vy = 0, vz = 0;
  // 先用板轴计算刚体运动，再投影到前、右、上。板轴正偏航为左转。
  double a = 0, b = 0, h = 0, p = 0, q = 0, r = 0, mx = 0, my = 0;
  double power[4]{}, tr = 0, tp = 0;
  const double motorAlpha = 1 - exp(-dt / (.001*c.tau*c.timeScale));
  const double gustAlpha = 1 - exp(-dt/.040);
  auto ticks = [&](double ms){ return int(round(ms*.001*hz*c.timeScale)); };
  const int motorLag = std::max(1, ticks(c.delay)), imuLag = ticks(c.imudelay);
  const int opticalLag = ticks(c.opticalDelay), tofLag = ticks(20);
  const double forceScale = c.hold / c.shape;
  for (int i = 1; k < rows; ++i) {
    double t = i*dt;
    auto ago = [&](int delay) -> Sample& { return ring[(i-std::min(delay,i-1)) & 255]; };
    Sample& now = ago(0);
    const Cmd& cmd = script[std::clamp(int((t-c.link*c.timeScale*.001)*100),0,rows-1)];
    const Cmd& air = script[std::min(rows-1,int(t*100))];
    double bat = 3.68 - c.sag*std::min(t/18,1.);
    double thrust[4];
    for (int j = 0; j < 4; ++j) {
      const double target = ago(motorLag).motor[j]/c.hold * pow(bat/3.7,1.15);
      power[j] += motorAlpha * (target-power[j]);
      thrust[j] = pow(power[j],c.shape) * (j == 0 ? 1-c.loss : 1);
    }
    const double lift = (thrust[0]+thrust[1]+thrust[2]+thrust[3])*.25;
    const double ur = (thrust[0]-thrust[1]+thrust[2]-thrust[3])*.25*forceScale;
    const double up = (thrust[0]+thrust[1]-thrust[2]-thrust[3])*.25*forceScale;
    const double uy = (-thrust[0]+thrust[1]+thrust[2]-thrust[3])*.25*forceScale;
    const double ca = cos(a), sa = sin(a), cb = cos(b), sb = sin(b), ch = cos(h), sh = sin(h);
    const double u = ch*vy+sh*vx, v = -sh*vy+ch*vx;
    const double dragU = -c.drag*u + ch*air.wind + sh*air.longitudinal;
    const double dragV = -c.drag*v - sh*air.wind + ch*air.longitudinal;
    const double au = -g*lift*sb*ca + dragU, av = g*lift*sa + dragV;
    const double ax = sh*au+ch*av, ay = ch*au-sh*av;
    double az = g*(lift*ca*cb-1) - .40*vz;
    bool pad = z <= .020 && az <= 0;
    if (pad) az = 0;
    // 作用线经过重心的自由刚体没有固定铰点。偏置、推力不均与风力臂进力矩方程。
    tr += -gustAlpha*tr + sqrt(gustAlpha*(2-gustAlpha))*noise();
    tp += -gustAlpha*tp + sqrt(gustAlpha*(2-gustAlpha))*noise();
    const double ix = c.inertiaP, iy = c.inertiaR*c.bp/c.br, iz = .9*(ix+iy);
    double pd = (-c.bp*rad*(up+lift*c.torqueP*tp) - c.damping*p
                 + (iy-iz)*q*r + c.tiltDrag*dragV)/ix;
    double qd = (-c.br*rad*(ur+lift*c.torqueR*tr) - c.damping*q)/c.inertiaR
                 + ((iz-ix)*p*r - c.tiltDrag*dragU)/iy;
    double rd = (-8*rad*uy - 1.2*r + (ix-iy)*p*q)/iz;
    if (pad) pd = qd = rd = 0;
    // 板上加计比力与测点偏置。保留电机滞后、机体角速度和量化引起的转动光流。
    const double scale = c.noiseScale*lift;
    now.sx = -sb*(1+az/g) - cb*au/g + .011*scale*noise();
    now.sy = cb*sa*(1+az/g) - (sb*sa*au+ca*av)/g + .010*scale*noise();
    now.sz = ca*cb*(1+az/g) - (sb*ca*au-sa*av)/g + (.002*pd+.00575*qd)/g + .009*scale*noise();
    now.wx = p + c.gyroNoise*scale*rad*noise();
    now.wy = q + c.gyroNoise*scale*rad*noise();
    now.wz = r + .8*scale*rad*noise();
    now.dx = dt*409.256*(u*ca*cb/z+c.opticalR*q);
    now.dy = dt*409.256*(v*ca*cb/z-c.opticalP*p);
    now.range = z/(ca*cb);
    const Sample& im = ago(imuLag);
    f.sampleInterval(1116);
    f.predictImu(im.sx,im.sy,im.sz,im.wx,im.wy,im.wz,dt);
    if (i*25/hz != (i-1)*25/hz) {
      f.updateTof(round(1000*ago(tofLag).range+3*noise())*.001,(i-lastTof)*dt);
      lastTof = i;
    }
    mx += ago(opticalLag).dx;
    my += ago(opticalLag).dy;
    if (i*100/hz != (i-1)*100/hz) {
      const int dx = int(round(mx)), dy = int(round(my));
      mx -= dx; my -= dy;
      int nx = int(round(dx+c.flowNoise*noise())), ny = int(round(dy+c.flowNoise*.82*noise()));
      f.observePmw(nx,-ny,(i-lastFlow)*dt,im.wx,im.wy,z>.055 ? 140 : 0);
      lastFlow = i;
    }
    if (i==1 || i*10/hz != (i-1)*10/hz) f.voltageFeedforward(0,bat);
    if (f.mixBody(0,im.wx,im.wy,dt,now.motor,cmd.right,cmd.pitch,1,cmd.turn,im.wz,cmd.height)) return k;
    spikes = (z>.055 && std::max(fabs(im.wx),fabs(im.wy))>12) ? spikes+1 : 0;
    if (!std::isfinite(a+b+h+x+y+z+vx+vy+vz+p+q+r) || std::max(fabs(a),fabs(b)) > 1.13 ||
        std::max(fabs(f.s.roll),fabs(f.s.pitch))>1.13 || z>1.5 || (i>3*hz && z<.1) ||
        spikes>=2 || hypot(vx,vy)>3) return k;
    if (i*100/hz>=k) {
      auto s = f.bodyState();
      data[k] = {k*.01,x,y,z,vx,vy,s.roll/rad,s.pitch/rad,-f.target_native_pitch/rad,
        -f.target_native_roll/rad,double(now.motor[0]),double(now.motor[1]),double(now.motor[2]),
        double(now.motor[3]),ax,ay,-b/rad,-a/rad,-h/rad,s.vx,s.vy,f.flow_trust_,s.pz,p,q,r};
      ++k;
    }
    double hd = (sa*q+ca*r)/cb;
    a += (p+sb*hd)*dt; b += (ca*q-sa*r)*dt; h += hd*dt;
    p += pd*dt; q += qd*dt; r += rd*dt;
    vx += ax*dt; vy += ay*dt; vz += az*dt;
    x += vx*dt; y += vy*dt; z += vz*dt;
    if (z<.020) { z=.020; vz=0; }
  }
  return k;
}
