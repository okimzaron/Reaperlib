#pragma once

// [Reaper] Every port and sensor position. Guide: https://reaperlib.online/docs/#hardware
#include "reaper/hardware.hpp"

// Smart ports 1-21, negative = motor reversed, 0 = not used.   3-wire ports 'A'-'H'.
// Wheel sizes: NEW_275 NEW_325 NEW_4 OLD_275 OLD_325 OLD_4 (and _HALF versions for half-cut wheels).
struct Hardware : reaper::HardwareNames {
  // Drive
  Ports DRIVE_LEFT = {0, 0};     // left motors
  Ports DRIVE_RIGHT = {0, 0};    // right motors
  double WHEEL_SIZE = NEW_275;
  double WHEEL_RPM = 450;        // wheel speed after gearing
  double TRACK_WIDTH = 0;        // in, middle of the left wheels to middle of the right (0 = not measured)

  // IMUs: one is enough. IMU_2 takes over if IMU_1 fails.
  int IMU_1 = 0;
  int IMU_2 = 0;
  int LIFT_IMU = 0;              // optional, only for the lift-sway warning

  // Tracking wheels: NO_TRACKER, rotation(port, wheel, offset), adi('A', 'B', wheel, offset),
  // or expander(smart port, 'A', 'B', wheel, offset).
  // Vertical = rolls forward/back, offset = in right of the turning centre (- = left).
  // Horizontal = rolls sideways, offset = in in front of the turning centre (- = behind).
  Tracker VERTICAL_TRACKER = NO_TRACKER;
  Tracker VERTICAL_TRACKER_2 = NO_TRACKER;   // optional second vertical wheel
  Tracker HORIZONTAL_TRACKER = NO_TRACKER;

  // Lift
  int LIFT_LEFT = 0;
  int LIFT_RIGHT = 0;            // usually the opposite sign to LIFT_LEFT: LIFT_UP must make both count up
  int LIFT_ROTATION = 0;         // optional rotation sensor
  double LIFT_SENSOR_RATIO = 1;  // motor degrees per sensor degree (negative if it counts the other way)

  // Claw
  int CLAW_MOTOR = 0;
  int CLAW_PISTON = 0;           // 3-wire port
  int CLAW_PISTON_EXPANDER = 0;  // smart port of a 3-wire expander for it (0 = brain)
  bool CLAW_EXTEND_CLOSES = true;  // false if pushing the piston out opens the claw
  int CLAW_DISTANCE = 0;         // auto clamp sensor looking into the claw (settings: auto_clamp.hpp)

  // Roller
  int ROLLER_MOTOR = 0;
  int ROLLER_OPTICAL = 0;        // optional: only the colour features need it
  int ROLLER_COLOR_POWER = 80;   // 1-127, speed while turning to a colour

  // Distance sensors        port, x, y (in from the turning centre, + = right / forward), facing (deg), scale
  Distance DISTANCE_FRONT = {0, 0, 0, 0, 1};
  Distance DISTANCE_RIGHT = {0, 0, 0, 90, 1};
  Distance DISTANCE_BACK = {0, 0, 0, 180, 1};
  Distance DISTANCE_LEFT = {0, 0, 0, 270, 1};

  // Advanced: rarely changed
  double FIELD_HALF_SIZE = 70.25;     // in, field centre to each wall
  unsigned DISTANCE_DELAY_MS = 40;    // how far distance readings lag behind
  double DISTANCE_MAX_JUMP = 12;      // in, biggest single wall reset allowed
  int DISTANCE_MIN_CONFIDENCE = 60;   // 0-63, ignore readings the sensor is unsure of (0 = off)
  bool VMP_CONSOLE_CSV = false;       // print IMU data as CSV to the terminal
};

inline constexpr Hardware hardware{};  // nothing to edit below this line
#include "Reaper-Template/robot.hpp"
