// [Reaper] Applies robot_controls.hpp: driver buttons, drive style, deadband and curve.

#include "main.h"

#include <string>

const char* btn::name(Button button) {
  switch (button) {
    case pros::E_CONTROLLER_DIGITAL_L1:
      return "L1";
    case pros::E_CONTROLLER_DIGITAL_L2:
      return "L2";
    case pros::E_CONTROLLER_DIGITAL_R1:
      return "R1";
    case pros::E_CONTROLLER_DIGITAL_R2:
      return "R2";
    case pros::E_CONTROLLER_DIGITAL_UP:
      return "Up";
    case pros::E_CONTROLLER_DIGITAL_DOWN:
      return "Down";
    case pros::E_CONTROLLER_DIGITAL_LEFT:
      return "Left";
    case pros::E_CONTROLLER_DIGITAL_RIGHT:
      return "Right";
    case pros::E_CONTROLLER_DIGITAL_X:
      return "X";
    case pros::E_CONTROLLER_DIGITAL_B:
      return "B";
    case pros::E_CONTROLLER_DIGITAL_Y:
      return "Y";
    case pros::E_CONTROLLER_DIGITAL_A:
      return "A";
    default:
      return "none";
  }
}

bool RobotControls::held(Button button) { return button != btn::NONE && master.get_digital(button) == 1; }

bool RobotControls::pressed(Button button) {
  return button != btn::NONE && master.get_digital_new_press(button) == 1;
}

void RobotControls::drive(reaper::Drive& drive_base) {
  static constexpr reaper::DriverConfig config{DRIVE_STYLE, DRIVE_DEADBAND, DRIVE_MIN_OUTPUT, DRIVE_CURVE};
  drive_base.driver(master, config);
}
