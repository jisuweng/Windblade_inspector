#pragma once

#include <algorithm>
#include <cmath>

#include "wtb_control/control_math.hpp"

namespace wtb_control {

class Pid {
 public:
  void configure(const double kp, const double ki, const double kd,
                 const double integral_limit) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    integral_limit_ = std::abs(integral_limit);
    reset();
  }

  void reset() {
    integral_ = 0.0;
    previous_error_ = 0.0;
    have_previous_ = false;
  }

  double update(const double error, const double dt) {
    const double safe_dt = std::max(0.0, dt);
    const double derivative =
        (!have_previous_ || safe_dt <= 1.0e-6)
            ? 0.0
            : (error - previous_error_) / safe_dt;
    integral_ = clamp(integral_ + error * safe_dt, -integral_limit_,
                      integral_limit_);
    previous_error_ = error;
    have_previous_ = true;
    return kp_ * error + ki_ * integral_ + kd_ * derivative;
  }

 private:
  double kp_{0.0};
  double ki_{0.0};
  double kd_{0.0};
  double integral_limit_{0.0};
  double integral_{0.0};
  double previous_error_{0.0};
  bool have_previous_{false};
};

}  // namespace wtb_control
