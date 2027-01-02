// 从仓库根目录离线运行。只比较同一条实测轨迹生成的目标角，电机输出不反馈给轨迹。
// 基线对照可用 /DR7I_TAKEOFF_BASELINE /I<旧版头文件目录> 单独编译。
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#ifdef R7I_TAKEOFF_BASELINE
#include "mounted_frame.h"
#else
#include "../firmware/r7i_espidf/src/mounted_frame.h"
#endif

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "FAIL %d: %s\n", __LINE__, #expr); std::exit(1); } } while (0)

namespace {
constexpr float rad = 3.14159265359f / 180.0f;
struct Sample {
  int line, ms;
  float x, y, z, vx, vy, vz, roll, pitch, yaw, yawRate, trust, vb, rollSp, pitchSp;
};

std::vector<Sample> readLaunch() {
  std::ifstream file("records/flight_20270102_151143_1798873903244662500.csv");
  std::map<std::string, size_t> column;
  std::vector<Sample> rows;
  for (int line = 1; line <= 120; ++line) {
    std::string text;
    CHECK(std::getline(file, text));
    if (line != 1 && line < 9) continue;
    // 此固定样本段没有带引号的字段。拒绝意外的格式变更，避免列错位。
    CHECK(text.find('"') == std::string::npos);
    std::istringstream input(text);
    std::vector<std::string> fields;
    for (std::string field; std::getline(input, field, ',');) fields.push_back(field);
    if (line == 1) {
      for (size_t i = 0; i < fields.size(); ++i) column[fields[i]] = i;
      continue;
    }
    auto value = [&](const char* key) {
      const auto& field = fields.at(column.at(key));
      size_t end = 0;
      const float v = std::stof(field, &end);
      CHECK(end == field.size() && std::isfinite(v));
      return v;
    };
    CHECK(value("arm") == 1 && value("hov") == 1 && value("altCm") == 45);
    CHECK(value("cmdRoll") == 0 && value("cmdPitch") == 0 && value("cmdYaw") == 0);
    rows.push_back({line, int(value("ms")), value("px"), value("py"), value("altEst") * .001f,
                    value("vx"), value("vy"), value("vz"), value("roll") * rad, value("pitch") * rad,
                    value("yaw") * rad, value("yawRate") * .001f, value("trust"), value("vb") * .001f,
                    value("rollSp"), value("pitchSp")});
  }
  return rows;
}

void replay(const std::vector<Sample>& rows, int hz) {
  R7iMountedController f;
  f.resetFlight();
  float peakR = 0, peakP = 0, peakNorm = 0, recordedPeak = 0;
  const Sample* prev = &rows.front();
  for (const auto& row : rows) {
    recordedPeak = fmaxf(recordedPeak, hypotf(row.rollSp, row.pitchSp));
    const int elapsed = row.ms - prev->ms;
    CHECK((elapsed > 0 && elapsed <= 100) || row.line == 9);
    // 按相邻遥测的飞控时间分段，最后一步精确落到原始样本。两个版本使用同一时间网格。
    const int count = elapsed ? int(std::lround(elapsed * .001f * hz)) : 1;
    CHECK(count > 0);
    const float dt = elapsed ? elapsed * .001f / count : 1.f / hz;
    const float gyroZ = -(row.yaw - prev->yaw) / (count * dt);
    for (int step = 1; step <= count; ++step) {
      auto at = [&](float Sample::*field) {
        return prev->*field + (row.*field - prev->*field) * (float(step) / count);
      };
      // 仅借预测器推进航向基向量。原生 Z 轴左转为正，解锁后航向以首行为零。
      // 这里的水平姿态与单位重力是构造该旋转的夹具。随后用实测值覆盖导航状态。
      f.s.roll = f.s.pitch = f.s.gz_bias = 0;
      f.predictImu(0, 0, 1, 0, 0, gyroZ, dt);
      CHECK(std::fabs(f.s.yaw - (at(&Sample::yaw) - rows.front().yaw)) < .001f);
      f.s.px = at(&Sample::y);
      f.s.py = at(&Sample::x);
      f.s.pz = at(&Sample::z);
      f.s.vx = at(&Sample::vy);
      f.s.vy = at(&Sample::vx);
      f.s.vz = at(&Sample::vz);
      f.s.roll = -at(&Sample::pitch);
      f.s.pitch = -at(&Sample::roll);
      f.flow_trust_ = at(&Sample::trust);
      CHECK(f.flow_trust_ >= 0 && f.flow_trust_ <= 1);
      f.s.vbat_filt = at(&Sample::vb);
      f.voltageFeedforward(0, f.s.vbat_filt);
      // CSV 缺少原生横滚/俯仰陀螺值。它们只参与内环，本回放不评价电机响应。
      int motors[4]{};
      CHECK(!f.mixBody(0, 0, 0, dt, motors, 0, 0, 1, 0, -at(&Sample::yawRate), .45f));
      const float roll = -f.target_native_pitch / rad;
      const float pitch = -f.target_native_roll / rad;
      CHECK(std::isfinite(roll) && std::isfinite(pitch));
      peakR = fmaxf(peakR, fabsf(roll));
      peakP = fmaxf(peakP, fabsf(pitch));
      peakNorm = fmaxf(peakNorm, hypotf(roll, pitch));
      if (row.line == 61 && step == count) {
        CHECK(row.ms == 254325 && row.x > 0 && row.y < 0 && row.z > .228f && row.z < .230f);
        std::printf("%d Hz, line 61, logged R/P %.3f %.3f deg, replay R/P %.3f %.3f deg\n",
                    hz, row.rollSp, row.pitchSp, roll, pitch);
        CHECK(roll > 0 && pitch > 0);
#ifdef R7I_TAKEOFF_BASELINE
        CHECK(fabsf(roll - row.rollSp) < .20f && fabsf(pitch - row.pitchSp) < .20f);
#else
        CHECK(roll < row.rollSp && pitch < row.pitchSp);
#endif
      }
    }
    prev = &row;
  }
  std::printf("%d Hz, lines 9-120, max |R| / |P| / hypot(R,P) %.3f %.3f %.3f deg, logged peak %.3f deg\n",
              hz, peakR, peakP, peakNorm, recordedPeak);
#ifndef R7I_TAKEOFF_BASELINE
  CHECK(peakNorm < recordedPeak);
#endif
}
}  // namespace

int main() {
  const auto rows = readLaunch();
  replay(rows, 537);
  replay(rows, 896);
  return 0;
}
