#pragma once

// [Reaper] The robot's devices, built from robot_hardware.hpp. Nothing to edit here.
#include <array>
#include <memory>
#include <vector>

#include "field_map.hpp"
#include "Reaper-Template/roller.hpp"
#include "reaper/drive.hpp"
#include "reaper/piston.hpp"

// One owner for each device. Use the short names at the bottom (chassis, claw ...) rather than these.
class RobotHardware {
 public:
  pros::Motor lift_left{hardware.LIFT_LEFT};
  pros::Motor lift_right{hardware.LIFT_RIGHT};
  pros::Motor claw{hardware.CLAW_MOTOR};
  std::unique_ptr<reaper::Piston> claw_piston;  // set(true) = closed. Null without CLAW_PISTON
  // Trackers are declared before chassis so chassis is destroyed first.
  std::unique_ptr<reaper::Tracker> vertical_tracker;
  std::unique_ptr<reaper::Tracker> vertical_tracker_2;
  std::unique_ptr<reaper::Tracker> horizontal_tracker;
  reaper::Drive chassis{hardware.DRIVE_LEFT.list(), hardware.DRIVE_RIGHT.list(), imu_ports(), hardware.WHEEL_SIZE,
                        hardware.WHEEL_RPM, hardware.TRACK_WIDTH};

  RobotHardware() = default;
  RobotHardware(const RobotHardware&) = delete;
  RobotHardware& operator=(const RobotHardware&) = delete;
  void configure_devices();  // before chassis.initialize(); creates the trackers, roller and claw piston once
  static std::vector<int> imu_ports();
  static std::array<int, 3> vmp_ports();
  static bool lift_rotation_port_available();
  static localization::Config localization_config();

 private:
  bool configured_ = false;
};

extern RobotHardware robot;

// Short names for the robot's parts.
inline reaper::Drive& chassis = robot.chassis;
inline pros::Motor& LiftL = robot.lift_left;
inline pros::Motor& LiftR = robot.lift_right;
inline pros::Motor& claw = robot.claw;
