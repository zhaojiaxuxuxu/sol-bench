#pragma once

#include "ankle_perception/gait_estimator.hpp"
#include <array>
#include <cstdint>
#include <future>
#include <vector>

namespace ankle_perception {
struct AoResult {
  double phase = nan;
  double period = nan;
  double before_anchor = nan;
  double fit_ms = nan;
  bool valid = false;
  const char* status = "waiting_for_anchor";
};

class OscillatorComparison {
 public:
  OscillatorComparison(double rate, double min_period, double max_period, double initial_period);
  void reset();
  // Returns single gyro, dual encoder, dual gyro in that order.
  std::array<AoResult, 3> update(double t, double encoder, double negative_gyro_deg_s, bool anchor);

 private:
  using Inputs = std::array<double, 2>;  // encoder, gyro
  struct State {
    std::array<double, 5> phase{};
    std::array<double, 5> amplitude{.5, .1, .05, .025, .0125};
    double offset = 0;
    double omega = 0;
  };
  struct Fit {
    std::array<State, 2> states;
    double time_ms;
    uint64_t anchor_id;
  };

  static State initial(double x, double period);
  static void step(State& state, double input, double dt, double min_period, double max_period);
  static Fit fit_cycle(std::vector<Inputs> cycle, double period, double dt,
                       double min_period, double max_period, uint64_t anchor_id);
  void collect_fit(double t);
  double dt_, min_period_, max_period_, initial_period_;
  double anchor_time_ = nan, single_bias_ = 0, correction_ = 0, target_ = 0;
  double fit_ms_ = nan;
  uint64_t anchor_id_ = 0;
  bool dual_ready_ = false, fit_requested_ = false, fit_unavailable_ = false;
  State single_;
  std::array<State, 2> dual_{};
  std::array<double, 2> dual_bias_{};
  std::vector<Inputs> cycle_;
  std::future<Fit> pending_;
};
}
