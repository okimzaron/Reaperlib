// [Reaper] The one PID. See include/reaper/pid.hpp.
#include "reaper/pid.hpp"

#include <cmath>

namespace reaper {

void PID::reset() {
  error_ = last_error_ = integral_ = 0;
  first_ = true;
}

double PID::update(double error) {
  error_ = error;

  // kI: only near the target, and cleared when the error changes sign.
  if (gains_.ki != 0) {
    if ((error > 0) != (last_error_ > 0) && !first_) integral_ = 0;
    if (gains_.start_i == 0 || std::fabs(error) < gains_.start_i) integral_ += error;
  }

  const double change = first_ ? 0 : error - last_error_;
  first_ = false;
  last_error_ = error;

  return gains_.kp * error + gains_.ki * integral_ + gains_.kd * change;
}

}  // namespace reaper
