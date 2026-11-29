#pragma once

// [Reaper] Start-position check. Before the match, compares where the distance sensors say the robot is with
// the start pose of the selected route, and says how to move it:
//   brain Home page:  "START  move R 1.2  B 0.4 in  turn CW 2.0"  (red) ... "START  placed" (green)
//   controller:       the same guidance, and one rumble the moment it is placed
// When autonomous starts, odometry is put on the start pose, or on the measured pose if the robot is a
// little off (field_settings.hpp has the limits), so a slightly-off placement no longer costs points.
//
// Give a route a start pose to use it (written for red, see alliance.hpp):
//   ez::Auton match_01() {
//     return {"Match 01", "Left side", {-36, -60, 0}, [] { ... }};
//   }
// It never moves the robot and never delays autonomous. Settings: field_settings.hpp.
#include <cstdint>
#include "Reaper-Template/start_check_core.hpp"

namespace start_check {

enum class State {
  Off,        // START_CHECK is false, or the check hasn't run yet
  NoRoute,    // the selected route has no start pose
  NoSensors,  // no distance sensors configured
  CantSee,    // the sensors can't see the walls they should from the start pose (or the robot is far off)
  Adjust,     // measured, not yet within START_OK_DISTANCE_IN / START_OK_HEADING_DEG
  Placed,     // measured and within tolerance
};

struct Status {
  State state = State::Off;
  Pose expected, measured;
  bool x = false, y = false, theta = false;  // which parts were measured
  Guidance move;                             // how to move the robot (robot directions)
  double off_in = 0;                         // straight-line distance from the start pose
  std::uint32_t ms = 0;                      // pros::millis() of this result
};

// Starts the check's task. Call once, after localization::start().
bool start(const localization::Config& config);

// Latest result. Safe from any task.
Status status();

// One line for the brain, e.g. "START  move R 1.2  B 0.4 in  turn CW 2.0".
void describe(const Status& status, char* out, unsigned size);

// Called by autonomous(): sets odometry to the selected route's start pose (corrected by the measurement
// when it is close), or to (0, 0, 0) when the route has none.
void apply_at_auton_start();

}  // namespace start_check
