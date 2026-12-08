#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sol {
constexpr double radians = 0.017453292519943295;

struct Plan {
  int channel, motor, master, sensor, direction;
  bool position, peak;
  double low, high, min_force, max_force, factor, speed_limit, age;
  double target, duration, kp, ki, kd, ff;

  void validate() const {
    for (double x : {low, high, min_force, max_force, factor, speed_limit, age,
                     target, duration, kp, ki, kd, ff})
      if (!std::isfinite(x)) throw std::runtime_error("配置含无效数字");
    if ((channel != 1 && channel != 2) || (sensor != 1 && sensor != 2) ||
        motor < 1 || motor > 255 || master < 0 || master > 255 || master == motor ||
        low >= high || min_force >= max_force || max_force <= 0 || factor == 0 ||
        speed_limit <= 0 || speed_limit > .2 || age <= 0 || age > .1 ||
        duration < .1 || duration > 300 || kp < 0 || ki < 0 || kd < 0)
      throw std::runtime_error("设备、限位或 PID 配置无效");
    if (position ? !(low < target && target < high) :
        (std::abs(direction) != 1 || target < std::max(0.,min_force) || target >= max_force))
      throw std::runtime_error("目标超出范围或收绳方向未确认");
  }

  void check(double angle, double force) const {
    if (!std::isfinite(angle) || !std::isfinite(force)) throw std::runtime_error("反馈无效");
    if (angle <= low || angle >= high) throw std::runtime_error("达到机械角度限位");
    if (force < min_force || force >= max_force) throw std::runtime_error("达到拉力保护限位");
  }

  double reference(double t, double start) const {
    if (position || !peak) return target;
    if (t <= 0 || t >= duration) return start;
    double s = std::sin(3.141592653589793 * t / duration);
    return start + (target-start)*s*s;
  }
};

struct PID {
  double integral = 0, derivative = 0, previous = 0;
  bool initialized = false;
  double step(const Plan& p, double ref, double angle, double force, double dt) {
    double measured = p.position ? angle*radians : force;
    double error = (p.position ? ref*radians : ref) - measured;
    if (initialized && dt > 0)
      derivative += ((measured-previous)/dt-derivative)*dt/(.08+dt);
    previous = measured;
    initialized = true;
    double lo = std::max(-p.speed_limit, (p.low-angle)*radians/p.age);
    double hi = std::min(p.speed_limit, (p.high-angle)*radians/p.age);
    const int sign = p.position ? 1 : p.direction;
    if (sign < 0) { double tmp = lo; lo = -hi; hi = -tmp; }
    double pd = p.ff + p.kp*error - p.kd*derivative;
    double change = p.ki*error*dt, proposed = pd+integral+change;
    if (!std::isfinite(proposed)) throw std::runtime_error("PID 运算溢出");
    if ((lo <= proposed && proposed <= hi) || (proposed > hi && change < 0) ||
        (proposed < lo && change > 0)) integral = std::clamp(integral+change,lo,hi);
    return sign*std::clamp(pd+integral,lo,hi);
  }
};
}  // namespace sol
