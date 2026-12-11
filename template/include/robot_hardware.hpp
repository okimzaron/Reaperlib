#pragma once

// [Reaper] Every port and sensor position in one place (see SETTINGS below).
// Guide: https://reaperlib.online/docs/#hardware
#include <array>
#include <memory>
#include <vector>
#include "Reaper-Template/wheel_sizes.hpp"
#include "Reaper-Template/localization.hpp"
#include "field_map.hpp"
#include "Reaper-Template/roller.hpp"
#include "reaper/drive.hpp"
#include "reaper/piston.hpp"

namespace hardware {
enum class TrackerType { Rotation, ADI, ExpanderADI };
struct TrackerConfig {
  bool enabled;
  TrackerType type;
  int smart_port; // Rotation sensor or ADI expander port; unused for brain ADI.
  std::array<int, 2> adi_ports; // Brain/expander encoder channels, e.g. {'A','B'}.
  double wheel_diameter;
  double distance_to_center;
  double gear_ratio;
};
}

// MASTER HARDWARE CONFIGURATION
// Edit the SETTINGS section here, then rebuild/upload. No port edits elsewhere.
// Negative motor ports reverse that device. Do not also reverse commands unless intended.
class RobotHardware {
 public:
  // ========================== SETTINGS ==========================
  // Drivetrain: signed ports, wheel diameter in inches, effective wheel RPM.
  static inline const std::vector<int> DRIVE_LEFT_PORTS{0, 0};
  static inline const std::vector<int> DRIVE_RIGHT_PORTS{0, 0};
  // Use the measured sizes in Reaper-Template/wheel_sizes.hpp, e.g. reaper::wheel::NEW_325 or reaper::wheel::OLD_4.
  static constexpr double DRIVE_WHEEL_DIAMETER = reaper::wheel::NEW_325;
  static constexpr double DRIVE_WHEEL_RPM = 450.0;
  // Track width: inches from the middle of the left wheels to the middle of the right wheels. Used for heading
  // if no IMU works, and by slip detection. 0 = not measured.
  static constexpr double DRIVE_TRACK_WIDTH = 0.0;

  // Mechanisms. Existing direction conventions are preserved.
  static constexpr int LIFT_LEFT_PORT = 0;  // 0 disables. Signed: negative reverses.
  static constexpr int LIFT_RIGHT_PORT = 0; // 0 disables. The motors face each other, so give this the
                                            // opposite sign of LEFT. R2 must make both count up.
  static constexpr int CLAW_PORT = 0;            // motor claw. 0 = none
  static constexpr int CLAW_PISTON_PORT = 0;     // [Reaper] pneumatic claw: 3-wire port 'A'..'H'. 0 = none
  static constexpr int CLAW_PISTON_EXPANDER = 0; // [Reaper] smart port of a 3-wire expander for it, 0 = brain ports
  static constexpr bool CLAW_PISTON_EXTENDED_CLOSES = true;  // [Reaper] false if extending the piston opens the claw
  static constexpr int CLAW_DISTANCE_PORT = 0;  // [Reaper] auto clamp sensor looking into the claw. 0 = no auto clamp
                                                // (settings: top of Reaper-Template/auto_clamp.hpp)
  static constexpr int LIFT_ROTATION_PORT = 0; // 0 disables; use an unused smart port.
  // Signed conversion: sensor degrees -> existing MOTOR-equivalent lift degrees.
  static constexpr double LIFT_MOTOR_DEGREES_PER_SENSOR_DEGREE = 1.0;

  // IMUs. IMU 1 and IMU 2 sit on the chassis: they give the robot its heading (turns, odometry,
  // localization) and feed VMP's still / hit / tipping checks. One IMU is enough: put it in IMU_1_PORT
  // and leave IMU_2_PORT at 0. With two, heading comes from IMU 1 and switches to IMU 2 if IMU 1 fails.
  static constexpr int IMU_1_PORT = 0;     // 0 = not used
  static constexpr int IMU_2_PORT = 0;     // 0 = not used (optional backup)
  static constexpr int LIFT_IMU_PORT = 0;  // Optional IMU on the lift, for VMP's lift-sway warning only. 0 = not used
  static constexpr bool VMP_CONSOLE_CSV = false;

  // Distance sensor face offsets: inches from turning center, +X right, +Y forward.
  // Heading is clockwise from forward. Scale is a distance calibration multiplier.
  //                              port, x,   y,   heading, scale
  static constexpr localization::Mount DISTANCE_FRONT{0, 0.0, 0.0,   0.0, 1.0};
  static constexpr localization::Mount DISTANCE_RIGHT{0, 0.0, 0.0,  90.0, 1.0};
  static constexpr localization::Mount DISTANCE_BACK {0, 0.0, 0.0, 180.0, 1.0};
  static constexpr localization::Mount DISTANCE_LEFT {0, 0.0, 0.0, 270.0, 1.0};
  static constexpr double FIELD_HALF_SIZE = 70.25;
  static constexpr unsigned DISTANCE_SENSOR_DELAY_MS = 40;
  static constexpr double DISTANCE_RESET_MAX_JUMP = 12.0;
  // Ignore readings the sensor itself is unsure of (0-63; only applies past 200 mm). 0 = off.
  static constexpr int DISTANCE_MIN_CONFIDENCE = 60;

  // Tracking wheels: enable only after setting a valid sensor type and its ports.
  // For a Rotation sensor on port 13, choose Rotation, smart_port=13, adi_ports={0,0}.
  // Fields: enabled, type, smart_port, ADI pair, diameter(in), offset(in), ratio.
  // offset: inches sideways from the turning centre. ratio: wheel turns per sensor turn; make it negative if
  // the wheel counts backwards when the robot drives forwards.
  static constexpr hardware::TrackerConfig LEFT_TRACKER{
      false, hardware::TrackerType::ADI, 0, {0, 0}, reaper::wheel::NEW_275, 4.0, 1.0};
  static constexpr hardware::TrackerConfig RIGHT_TRACKER{
      false, hardware::TrackerType::ADI, 0, {0, 0}, reaper::wheel::NEW_275, 4.0, 1.0};

  // Colour roller: its own motor and optical sensor, independent of the intake and every other mechanism.
  // Port 0 disables that device. No optical sensor (0) is fine: the roller buttons and timed spins still work,
  // only the colour features need it. The optical sensor alone (motor 0) still reports colours for testing.
  // Colour thresholds: SETTINGS at the top of Reaper-Template/roller.hpp.
  static constexpr int ROLLER_MOTOR_PORT = 0;    // Signed: negative reverses.
  static constexpr int ROLLER_OPTICAL_PORT = 0;  // Optical sensor that faces the roller.
  static constexpr int ROLLER_COLOR_POWER = 80;  // 1..127, speed while turning to a colour (button speed: robot_controls.hpp)
  // ======================== END SETTINGS ========================

  // One owner for each configured motor/chassis. Do not duplicate these objects.
  pros::Motor lift_left{LIFT_LEFT_PORT};
  pros::Motor lift_right{LIFT_RIGHT_PORT};
  pros::Motor claw{CLAW_PORT};
  std::unique_ptr<reaper::Piston> claw_piston;  // [Reaper] set(true) = closed. Null without CLAW_PISTON_PORT
  // Declare tracker ownership before chassis so chassis is destroyed first.
  std::unique_ptr<reaper::Tracker> left_tracker;
  std::unique_ptr<reaper::Tracker> right_tracker;
  reaper::Drive chassis{DRIVE_LEFT_PORTS, DRIVE_RIGHT_PORTS, imu_ports(),
                        DRIVE_WHEEL_DIAMETER, DRIVE_WHEEL_RPM, DRIVE_TRACK_WIDTH};

  RobotHardware() = default;
  RobotHardware(const RobotHardware&) = delete;
  RobotHardware& operator=(const RobotHardware&) = delete;
  void configure_devices(); // Before chassis.initialize(); creates enabled trackers once.
  static std::vector<int> imu_ports();
  static std::array<int, 3> vmp_ports();
  static bool lift_rotation_port_available();
  static localization::Config localization_config();
 private:
  bool configured_ = false;
  static std::unique_ptr<reaper::Tracker> make_tracker(const hardware::TrackerConfig& config);
};

extern RobotHardware robot;

// [Reaper] Short names for the robot's parts. Compatibility aliases: existing routes and controls use the same owned objects.
// Change ports/configuration only in robot_hardware.hpp, not here.
inline reaper::Drive& chassis = robot.chassis;
inline pros::Motor& LiftL = robot.lift_left;
inline pros::Motor& LiftR = robot.lift_right;
inline pros::Motor& claw = robot.claw;
