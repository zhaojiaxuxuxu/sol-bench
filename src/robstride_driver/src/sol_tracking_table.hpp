#pragma once

#include "sol_tracking_core.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <vector>

namespace sol {
struct Sample { double elapsed, dt, ref, angle, raw, force, speed; };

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
