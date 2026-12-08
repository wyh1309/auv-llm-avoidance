#pragma once

#include <algorithm>
#include <cmath>

namespace auv_control
{

class Pid
{
public:
  Pid(double kp, double ki, double kd, double output_min, double output_max)
  : kp_(kp), ki_(ki), kd_(kd), output_min_(output_min), output_max_(output_max) {}

  void reset()
  {
    integral_ = 0.0;
    last_update_saturated_ = false;
    last_update_integral_frozen_ = false;
  }

  bool last_update_saturated() const { return last_update_saturated_; }
  bool last_update_integral_frozen() const { return last_update_integral_frozen_; }
  double integral_output() const { return ki_ * integral_; }

  double update(double error, double measured_rate, double dt)
  {
    if (dt <= 0.0 || !std::isfinite(dt)) {
      last_update_saturated_ = false;
      last_update_integral_frozen_ = false;
      return 0.0;
    }

    const double raw = kp_ * error + ki_ * integral_ - kd_ * measured_rate;
    const double output = std::clamp(raw, output_min_, output_max_);
    const bool output_saturated = std::abs(raw - output) > 1e-12;
    const bool error_reduces_saturation = (raw - output) * error < 0.0;
    last_update_saturated_ = output_saturated;
    last_update_integral_frozen_ = output_saturated && !error_reduces_saturation;
    if (!output_saturated || error_reduces_saturation) {
      integral_ += error * dt;
    }
    return std::clamp(kp_ * error + ki_ * integral_ - kd_ * measured_rate,
      output_min_, output_max_);
  }

private:
  double kp_{0.0};
  double ki_{0.0};
  double kd_{0.0};
  double output_min_{0.0};
  double output_max_{0.0};
  double integral_{0.0};
  bool last_update_saturated_{false};
  bool last_update_integral_frozen_{false};
};

}  // namespace auv_control
