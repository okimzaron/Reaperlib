#pragma once

// [Reaper] The drivetrain: its motors and driver control. Autonomous moves join it in week 2.
#include <vector>

#include "pros/misc.hpp"
#include "pros/motors.hpp"

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
// Ports come from robot_hardware.hpp, sticks and curve from robot_controls.hpp. Nothing to edit here.

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
namespace reaper {

enum class DriveStyle {
  SplitArcade,          // left stick forward/back, right stick turn
  SingleArcade,         // left stick does both
  FlippedSplitArcade,   // right stick forward/back, left stick turn
  FlippedSingleArcade,  // right stick does both
  Tank,                 // left stick left side, right stick right side
};

struct DriverConfig {
  DriveStyle style = DriveStyle::SplitArcade;
  int deadband = 3;      // stick values below this (0-127) count as centred
  int min_output = 0;    // smallest power once past the deadband (0-126); full stick is always 127
  double curve = 0.0;    // 0 = straight line, 1 = strongest curve (finer control near the centre)
};

class Drive {
 public:
  // Signed ports: negative reverses that motor. Port 0 is skipped (not plugged in yet).
  Drive(const std::vector<int>& left_ports, const std::vector<int>& right_ports);
  Drive(const Drive&) = delete;
  Drive& operator=(const Drive&) = delete;

  // One loop of driver control: reads the sticks and drives. Call every 10 ms in opcontrol().
  void driver(pros::Controller& controller, const DriverConfig& config);

  // Caps driver power (0-127) by scaling both sides, so steering still feels the same. 127 = no cap.
  void driver_speed_max_set(int max);
  int driver_speed_max() const { return speed_max_; }

  void set(double left, double right);  // raw power, -127..127 each side
  void stop() { set(0, 0); }
  void brake_set(pros::motor_brake_mode_e_t mode);
  pros::motor_brake_mode_e_t brake() const { return brake_; }

  const std::vector<pros::Motor>& left_motors() const { return left_; }
  const std::vector<pros::Motor>& right_motors() const { return right_; }

  // The stick shaping on its own (deadband, curve, minimum power), for testing or other mechanisms.
  static double shape(double stick, const DriverConfig& config);

 private:
  std::vector<pros::Motor> left_, right_;
  int speed_max_ = 127;
  pros::motor_brake_mode_e_t brake_ = pros::E_MOTOR_BRAKE_COAST;
};

}  // namespace reaper

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// Each stick goes through shape():
//   1. deadband: anything below it is 0, so a resting stick never creeps. The rest becomes x, 0 to 1
//   2. curve:    x * ((1 - curve) + curve * x^2). Full stick stays full stick, small pushes get smaller,
//                so slow lining up is easier
//   3. minimum:  the result is stretched to run from min_output to 127, so a light push actually moves
// Arcade then mixes forward and turn: left = forward + turn, right = forward - turn. If either side goes
// past 127, both are scaled down together so the robot still turns the way the sticks say.
// The speed cap scales both sides by cap / 127, the same way.
