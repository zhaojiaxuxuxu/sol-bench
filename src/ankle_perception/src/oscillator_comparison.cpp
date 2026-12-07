#include "ankle_perception/oscillator_comparison.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <system_error>
#include <utility>

namespace ankle_perception {
namespace {
const double tau = 2 * std::acos(-1.0);
double unit_cycle(double x) { return x - std::floor(x); }
}

OscillatorComparison::OscillatorComparison(
    double rate, double min_period, double max_period, double initial_period)
    : dt_(1.0 / rate), min_period_(min_period), max_period_(max_period),
      initial_period_(initial_period) {
  cycle_.reserve(static_cast<std::size_t>(max_period_ / dt_) + 2);
}

void OscillatorComparison::reset() {
  ++anchor_id_;  // Any fit still running belongs to an old continuous segment.
  anchor_time_ = nan;
  single_bias_ = correction_ = target_ = 0;
  dual_ready_ = fit_requested_ = fit_unavailable_ = false;
  fit_ms_ = nan;
  cycle_.clear();
}

OscillatorComparison::State OscillatorComparison::initial(double x, double period) {
  State state;
  state.offset = x;
  state.omega = tau / period;
  return state;
}

void OscillatorComparison::step(
    State& state, double input, double dt, double min_period, double max_period) {
  std::array<double, 5> sin_phase{}, cos_phase{};
  double reconstructed = state.offset, denominator = 0;
  for (std::size_t i = 0; i < state.phase.size(); ++i) {
    sin_phase[i] = std::sin(state.phase[i]);
    cos_phase[i] = std::cos(state.phase[i]);
    reconstructed += state.amplitude[i] * sin_phase[i];
    denominator += state.amplitude[i];
  }
  // Same gains and numerical guards as the MATLAB comparison.
  if (std::abs(denominator) < .2) denominator = denominator < 0 ? -.2 : .2;
  const double error = input - reconstructed;
  const double drive = std::clamp(error / denominator, -3., 3.);
  for (std::size_t i = 0; i < state.phase.size(); ++i) {
    state.phase[i] = tau * unit_cycle((state.phase[i] +
        dt * ((i + 1) * state.omega + 6 * drive * cos_phase[i])) / tau);
    state.amplitude[i] += dt * 4 * error * sin_phase[i];
  }
  state.omega = std::clamp(state.omega + dt * 3 * drive * cos_phase[0],
                           tau / max_period, tau / min_period);
  state.offset += dt * 4 * error;
}

OscillatorComparison::Fit OscillatorComparison::fit_cycle(
    std::vector<Inputs> cycle, double period, double dt,
    double min_period, double max_period, uint64_t anchor_id) {
  const auto start = std::chrono::steady_clock::now();
  Fit result{{initial(cycle.front()[0], period), initial(cycle.front()[1], period)}, 0, anchor_id};
  for (int repetition = 0; repetition < 20; ++repetition) {
    for (const auto& sample : cycle) {
      for (std::size_t i = 0; i < result.states.size(); ++i)
        step(result.states[i], sample[i], dt, min_period, max_period);
    }
  }
  result.time_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
  return result;
}

void OscillatorComparison::collect_fit(double t) {
  if (!pending_.valid() ||
      pending_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
  const auto fit = pending_.get();
  if (fit.anchor_id != anchor_id_ || !std::isfinite(anchor_time_)) return;
  dual_ = fit.states;
  fit_ms_ = fit.time_ms;
  const double age = t - anchor_time_;
  for (std::size_t i = 0; i < dual_.size(); ++i) {
    dual_bias_[i] = dual_[i].phase[0] / tau;
    // Advance from the anchor to this tick if the worker took several ticks.
    for (std::size_t harmonic = 0; harmonic < dual_[i].phase.size(); ++harmonic)
      dual_[i].phase[harmonic] = tau * unit_cycle((dual_[i].phase[harmonic] +
          (harmonic + 1) * dual_[i].omega * age) / tau);
  }
  dual_ready_ = true;
}

std::array<AoResult, 3> OscillatorComparison::update(
    double t, double encoder, double negative_gyro_deg_s, bool anchor) {
  const Inputs input{(encoder - 280) / 20, negative_gyro_deg_s / 100};
  collect_fit(t);
  std::array<AoResult, 3> result{};
  const double age = t - anchor_time_;
  const bool running = std::isfinite(age) && age <= max_period_ + 1e-8;
  const bool completed = running && age >= min_period_ - 1e-8 && !cycle_.empty();
  const double single_phase = unit_cycle(single_.phase[0] / tau - single_bias_ - correction_);
  std::array<double, 2> dual_phase{};
  for (std::size_t i = 0; i < dual_phase.size(); ++i)
    dual_phase[i] = unit_cycle(dual_[i].phase[0] / tau - dual_bias_[i]);

  if (anchor) {
    if (completed) {
      result[0].before_anchor = single_phase;
      target_ = correction_ + wrap(single_phase);
      if (dual_ready_) {
        result[1].before_anchor = dual_phase[0];
        result[2].before_anchor = dual_phase[1];
      }
    } else {
      single_ = initial(input[1], initial_period_);
      single_bias_ = single_.phase[0] / tau;
      correction_ = target_ = 0;
    }
    ++anchor_id_;
    anchor_time_ = t;
    dual_ready_ = false;
    fit_requested_ = false;
    fit_unavailable_ = false;
    fit_ms_ = nan;
    if (completed && !pending_.valid()) {
      try {
        pending_ = std::async(std::launch::async, fit_cycle, std::move(cycle_),
                              age, dt_, min_period_, max_period_, anchor_id_);
        fit_requested_ = true;
      } catch (const std::system_error&) {
        fit_unavailable_ = true;
      }
    } else if (completed) {
      fit_unavailable_ = true;
    }
    cycle_.clear();
  } else if (!running) {
    if (std::isfinite(anchor_time_))
      for (auto& value : result) value.status = "waiting_for_new_anchor";
    return result;
  }

  result[0].phase = unit_cycle(single_.phase[0] / tau - single_bias_ - correction_);
  result[0].period = tau / single_.omega;
  result[0].valid = fit_requested_ || fit_unavailable_;
  result[0].status = result[0].valid ? "tracking" : "warming_up";

  for (std::size_t i = 0; i < dual_.size(); ++i) {
    auto& value = result[i + 1];
    if (dual_ready_) {
      value.phase = unit_cycle(dual_[i].phase[0] / tau - dual_bias_[i]);
      value.period = tau / dual_[i].omega;
      value.fit_ms = fit_ms_;  // Total cost of the shared worker for both methods.
      value.valid = true;
      value.status = "tracking";
      step(dual_[i], input[i], dt_, min_period_, max_period_);
    } else {
      value.status = fit_unavailable_ ? "fit_unavailable" :
          fit_requested_ ? "fitting_previous_stride" : "waiting_for_complete_stride";
    }
  }
  cycle_.push_back(input);
  step(single_, input[1], dt_, min_period_, max_period_);
  correction_ += (target_ - correction_) * (1 - std::exp(-single_.omega * dt_));
  return result;
}
}
