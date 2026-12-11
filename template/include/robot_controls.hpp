#pragma once

// [Reaper] Driver controls: one line per action. Guide: https://reaperlib.online/docs/#controls
#include "reaper/controller.hpp"

// Buttons: L1 L2 R1 R2   UP DOWN LEFT RIGHT   X B Y A   NONE (not used)
// hold = works while held        press = once per press        The build stops if a button is used twice.
struct Controls : reaper::ControllerNames {
  // Drive                   SplitArcade, SingleArcade, Tank, FlippedSplitArcade, FlippedSingleArcade
  DriveStyle DRIVE_STYLE = SplitArcade;
  int DEADBAND = 3;        // stick values below this count as centred (0-127)
  int MIN_OUTPUT = 0;      // smallest power past the deadband; raise until a light push moves it (0 = off)
  double CURVE = 0.0;      // 0 = straight line, up to 1.0 = finer control near the centre

  // Lift
  Button LIFT_UP = R2;        // hold
  Button LIFT_DOWN = L2;      // hold
  Button LIFT_RETURN = LEFT;  // press: back to the bottom

  // Claw
  Button CLAW = NONE;         // press: piston claw opens / closes
  Button CLAW_FORWARD = R1;   // hold: motor claw forward
  Button CLAW_REVERSE = L1;   // hold: motor claw reverse
  Button AUTO_CLAMP = NONE;   // press: auto clamp on / off (NONE = always on)
  int CLAW_POWER = 127;       // motor claw, 0-127

  // Roller
  Button ROLLER_FORWARD = NONE;  // hold: spin forward
  Button ROLLER_REVERSE = NONE;  // hold: spin reverse
  Button ROLLER_TO_COLOR = A;    // hold: turn to the alliance colour (needs the optical sensor)
  int ROLLER_POWER = 127;        // ROLLER_FORWARD / ROLLER_REVERSE, 0-127

  // Test auton, no field connected: hold both to run / cancel the selected route
  Button TEST_AUTON_1 = DOWN;
  Button TEST_AUTON_2 = B;
};

inline constexpr Controls controls{};  // nothing to edit below this line
