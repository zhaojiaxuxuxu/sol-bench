#pragma once

#include "sol_tracking_core.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <vector>
#include <cstdint>

namespace sol {
struct Sample { double elapsed, dt, ref, angle, raw, force, speed; };

struct ForcePacket {
  double received, raw;
  uint32_t sequence, micros, parsed;
  bool updated;
};

inline bool export_force_csv(const std::filesystem::path& dir, const Plan& p,
                             const std::vector<ForcePacket>& packets,
                             double start, double stop, const std::vector<Sample>& control,
                             size_t control_count) {
  std::ofstream out;
  out.exceptions(std::ios::badbit | std::ios::failbit);
  auto path = dir/std::filesystem::u8path("拉力采样.csv");
  auto tmp = path;
  tmp += ".tmp";
  out.open(tmp, std::ios::binary);
  out << "\xef\xbb\xbf时间(s),STM32时间(us),包序号,前序缺包数,拉力解析计数,新拉力读数,"
         "拉力通道,传感器原值,实测拉力(N),目标拉力(N)\n" << std::setprecision(12);
  bool first = true, continuous = true;
  double offset = 0.;
  uint64_t elapsed_us = 0;
  uint32_t prev_seq = 0, prev_us = 0;
  size_t cmd = 0;
  for (const auto& f : packets) {
    if (f.received < start || f.received > stop) continue;
    uint32_t lost = 0;
    if (first) {
      offset = f.received-start;
      first = false;
    } else {
      uint32_t delta = f.sequence-prev_seq;
      uint32_t usec = f.micros-prev_us;
      if (!delta) continue;
      if (delta > UINT32_MAX/2 || usec > UINT32_MAX/2) {
        continuous = false;
        break;
      }
      lost = delta-1;
      elapsed_us += usec;
    }
    prev_seq=f.sequence;
    prev_us=f.micros;
    double t=offset+elapsed_us*1.e-6;
    while (cmd+1<control_count && control[cmd+1].elapsed<=t) ++cmd;
    out << t << ',' << f.micros << ',' << f.sequence << ',' << lost << ',' << f.parsed
        << ',' << int(f.updated) << ",tension" << p.sensor << ',' << f.raw << ',' << f.raw*p.factor << ',';
    if (!p.position && control_count) out << control[cmd].ref;
    out << '\n';
  }
  out.close();
  std::filesystem::rename(tmp,path);
  return continuous;
}

inline void export_csv(const std::filesystem::path& dir, const sol::Plan& p,
                       const std::vector<Sample>& rows, size_t count) {
  std::ofstream out;
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out.open(dir/std::filesystem::u8path("跟踪.csv.tmp"), std::ios::binary);
  out << "\xef\xbb\xbf时间(s),目标角度(°),实测角度(°),目标拉力(N),实测拉力(N),传感器原值,指令速度(rad/s),"
         "电机CAN ID,拉力通道,跟踪模式,Kp,Ki,Kd,速度前馈(rad/s),控制周期(ms)\n" << std::setprecision(12);
  for (size_t i=0; i<count; ++i) {
    const auto& r = rows[i];
    out << r.elapsed << ',';
    if (p.position) out << r.ref;
    out << ',' << r.angle << ',';
    if (!p.position) out << r.ref;
    out << ',' << r.force << ',' << r.raw << ',' << r.speed << ',' << p.motor
        << ",tension" << p.sensor << ',' << (p.position ? "位置跟踪" : "拉力跟踪")
        << ',' << p.kp << ',' << p.ki << ',' << p.kd << ',' << p.ff << ',' << r.dt*1000 << '\n';
  }
  out.close();
  std::filesystem::rename(dir/std::filesystem::u8path("跟踪.csv.tmp"),dir/std::filesystem::u8path("跟踪.csv"));
}

}  // namespace sol
