#pragma once

// [Reaper] Controller button names and helpers behind robot_controls.hpp. Nothing to edit here.
#include "pros/misc.hpp"
#include "reaper/drive.hpp"

inline pros::Controller master{pros::E_CONTROLLER_MASTER};  // the driver's controller

namespace reaper {

using Button = pros::controller_digital_e_t;

// Everything robot_controls.hpp can write without a prefix (R2, LEFT, NONE, SplitArcade ...).
struct ControllerNames {
  using Button = reaper::Button;
  using DriveStyle = reaper::DriveStyle;
  static constexpr Button NONE = static_cast<Button>(0);
  static constexpr Button L1 = pros::E_CONTROLLER_DIGITAL_L1, L2 = pros::E_CONTROLLER_DIGITAL_L2;
  static constexpr Button R1 = pros::E_CONTROLLER_DIGITAL_R1, R2 = pros::E_CONTROLLER_DIGITAL_R2;
  static constexpr Button UP = pros::E_CONTROLLER_DIGITAL_UP, DOWN = pros::E_CONTROLLER_DIGITAL_DOWN;
  static constexpr Button LEFT = pros::E_CONTROLLER_DIGITAL_LEFT, RIGHT = pros::E_CONTROLLER_DIGITAL_RIGHT;
  static constexpr Button X = pros::E_CONTROLLER_DIGITAL_X, B = pros::E_CONTROLLER_DIGITAL_B;
  static constexpr Button Y = pros::E_CONTROLLER_DIGITAL_Y, A = pros::E_CONTROLLER_DIGITAL_A;
  static constexpr DriveStyle SplitArcade = DriveStyle::SplitArcade, SingleArcade = DriveStyle::SingleArcade,
                              FlippedSplitArcade = DriveStyle::FlippedSplitArcade,
                              FlippedSingleArcade = DriveStyle::FlippedSingleArcade, Tank = DriveStyle::Tank;
};

bool held(Button button);     // true while held; always false for NONE
bool pressed(Button button);  // true once per press; always false for NONE
const char* button_name(Button button);

}  // namespace reaper

// HOW IT WORKS: robot_controls.hpp's `Controls` inherits ControllerNames, which is why it can say R2 instead of
// pros::E_CONTROLLER_DIGITAL_R2. src/Reaper-Template/robot_controls.cpp checks the finished list when it builds
// (no button used twice, powers 0-127), so a mistake there stops the build with a message, not on the robot.
