#pragma once
#include <array>
#include <vector>
#include <string>
#include <limits>
#include <utility>
namespace ankle_perception {
constexpr double nan = std::numeric_limits<double>::quiet_NaN();
using Features = std::array<double,19>;
double wrap(double x);
struct Model {
  double sample_rate, cutoff, min_period, max_period, initial_period, hs_offset;
  double gain, max_correction, search_window, time_penalty, confidence_scale;
  double min_confidence, horizon;
  int period_window;
  Features mu{}, scale{}, weights{};
  std::vector<Features> bank;
  static Model load(const std::string& path);
};
struct Estimate {
  double phase_time=nan, phase_state=nan, phase_fused=nan, phase_future=nan;
  double period=nan, confidence=nan, correction=nan, next_hs=nan;
  double phase_before_hs=nan;
  bool ready=false, hs=false, hs_accepted=false, hs_anchor=false;
};
// Literal port of MATLAB runBreitmanHs, including its startup/threshold logic.
class HsDetector {
 public: explicit HsDetector(double initial_threshold=100, int skip_samples=6)
      : skip_samples_(skip_samples), threshold_(initial_threshold) {}
  bool update(double t, double gyro);
 private:
  std::array<double,3> peaks_{};
  int peak_index_=0, skip_=0;
  int skip_samples_;
  double current_=0, threshold_=100, average_=0, first_ms_=0, new_ms_=0;
  bool ms_=false, crossed_=false, check_peak_=true, set_threshold_=false;
  bool first_hs_=true, second_hs_=true;
};
class Estimator {
 public:
  explicit Estimator(Model model, double hs_initial_threshold=100): m_(std::move(model)), hs_initial_threshold_(hs_initial_threshold) { reset(); }
  void reset();
  Estimate update(double t, const Features& filtered, double raw_negative_gx);
  const Model& model() const { return m_; }
 private:
  Estimate evaluate(double t, const Features& filtered, bool zero_at_anchor) const;
  Model m_; double hs_initial_threshold_; HsDetector hs_;
  double last_hs_=nan, period_=nan;
  std::vector<double> periods_;
};
// At the configured rate, unwrap Euler angles, then apply MATLAB's causal one-pole LPF.
class Preprocessor {
 public:
  explicit Preprocessor(const Model& m);
  Features update(Features physical);
  void reset();
 private:
  bool first_=true; double alpha_;
  Features previous_{}, unwrapped_{}, filtered_{};
};
}
