// [Reaper] The drivetrain. See include/reaper/drive.hpp.
#include "reaper/drive.hpp"

#include <algorithm>
#include <cmath>

namespace reaper {

namespace {
std::vector<pros::Motor> make_motors(const std::vector<int>& ports) {
  std::vector<pros::Motor> motors;
  for (int port : ports)
    if (port != 0) motors.emplace_back(static_cast<std::int8_t>(port));
  return motors;
}
}  // namespace

Drive::Drive(const std::vector<int>& left_ports, const std::vector<int>& right_ports)
    : left_(make_motors(left_ports)), right_(make_motors(right_ports)) {}

double Drive::shape(double stick, const DriverConfig& c) {
  const double size = std::fabs(stick);
  if (size < c.deadband || size == 0) return 0;
  const double sign = stick > 0 ? 1 : -1;

  // How far past the deadband the stick is, 0..1.
  const double deadband = std::clamp(c.deadband, 0, 126);
  const double x = (std::min(size, 127.0) - deadband) / (127.0 - deadband);
  const double curve = std::clamp(c.curve, 0.0, 1.0);
  const double curved = x * ((1 - curve) + curve * x * x);  // still 0..1, and 1 stays 1

  const double min = std::clamp(c.min_output, 0, 126);
  return sign * (min + curved * (127 - min));
}

void Drive::driver(pros::Controller& controller, const DriverConfig& c) {
  const double ly = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
  const double lx = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);
  const double ry = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
  const double rx = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

  double left = 0, right = 0;
  if (c.style == DriveStyle::Tank) {
    left = shape(ly, c);
    right = shape(ry, c);
  } else {
    double forward = 0, turn = 0;
    switch (c.style) {
      case DriveStyle::SingleArcade:        forward = ly; turn = lx; break;
      case DriveStyle::FlippedSplitArcade:  forward = ry; turn = lx; break;
      case DriveStyle::FlippedSingleArcade: forward = ry; turn = rx; break;
      case DriveStyle::SplitArcade:
      default:                              forward = ly; turn = rx; break;
    }
    forward = shape(forward, c);
    turn = shape(turn, c);
    left = forward + turn;
    right = forward - turn;
    const double biggest = std::max(std::fabs(left), std::fabs(right));
    if (biggest > 127) {
      left *= 127 / biggest;
      right *= 127 / biggest;
    }
  }

  const double cap = speed_max_ / 127.0;
  set(left * cap, right * cap);
}

void Drive::driver_speed_max_set(int max) { speed_max_ = std::clamp(max, 0, 127); }

void Drive::set(double left, double right) {
  const auto l = static_cast<std::int32_t>(std::lround(std::clamp(left, -127.0, 127.0)));
  const auto r = static_cast<std::int32_t>(std::lround(std::clamp(right, -127.0, 127.0)));
  for (auto& m : left_) m.move(l);
  for (auto& m : right_) m.move(r);
}

void Drive::brake_set(pros::motor_brake_mode_e_t mode) {
  brake_ = mode;
  for (auto& m : left_) m.set_brake_mode(mode);
  for (auto& m : right_) m.set_brake_mode(mode);
}

}  // namespace reaper
