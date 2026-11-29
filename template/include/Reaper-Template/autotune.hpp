/*
This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

#pragma once

// [Reaper, idea from LightLib and RW-Template] PID auto-tuner for drive, heading, turn and swing.
//
// Put one call in an empty route, select it, and run it with the test-auton buttons (no field controller).
// The robot drives (or turns) back and forth, adjusting kP and kD between runs:
//   1. raises kP until the robot overshoots, then narrows in on the highest kP that doesn't,
//   2. raises kP 30% past that on purpose, then finds the smallest kD that stops the overshoot,
//   3. keeps raising kP (adding kD when it wobbles) while each run's score keeps improving.
// The score is RW-Template's: 3 x final error + 2 x overshoot + 0.001 x ms until pid_wait() ended. Lower is better.
//
// While it runs, the brain shows each run as a graph and the controller shows kP / kD. The values are applied
// live, and the last line printed to the terminal is ready to paste into default_constants() in src/autons.cpp.
// Nothing is saved to the SD card: restart the program and the constants in default_constants() are back.
//
// Tune in this order: drive, heading, turn, swing. Use a charged battery and the real field tiles.
// It refuses to run while a field controller / competition switch is connected.
// Hand-tuning guide (what kP and kD do): https://reaperlib.online/docs/#pid-tuning
//
// Example:
//   ez::Auton match_15() {
//     return {"Tune turn", "Auto-tune turn PID", [] { autotune::turn(); }};
//   }

#include "Reaper-Template/util.hpp"

namespace autotune {

struct Options {
  double distance = 0;      // how far each run moves: inches (drive, heading) or degrees (turn, swing). 0 = default
  double overshoot = 0;     // how far past the target still counts as "no overshoot". 0 = default
  int speed = 110;          // max speed for every run (0-127). Tune at the speed your routes use
  int max_runs = 12;        // run limit for each of the three steps
  double kp_max = 0;        // highest kP it may try. 0 = default
  double good_enough = 0;   // stop step 3 as soon as a run scores this low. 0 = default
};

struct Result {
  bool ok = false;      // false: refused, or no kD could stop the overshoot (kP was left at the safe value)
  double kp = 0, kd = 0;
  double score = 0;     // best score from step 3 (0 for heading, which skips step 3)
  int runs = 0;
};

// Defaults: 24 in runs, 0.5 in overshoot allowed, kP up to 60.
Result drive(const Options& options = {});

// Drives straight with the heading PID on and watches how hard the left and right sides fight each other
// (the voltage difference). Defaults: 48 in runs, 3000 mV allowed, kP up to 40. Tune drive first.
// Heading has no step 3: driving time doesn't depend on heading gains.
Result heading(const Options& options = {});

// Defaults: 90 degree turns, 2 degrees overshoot allowed, kP up to 20.
Result turn(const Options& options = {});

// Defaults: 90 degree swings on `side`, 2 degrees overshoot allowed, kP up to 30.
Result swing(ez::e_swing side = ez::LEFT_SWING, const Options& options = {});

// True while a tune is running.
bool running();

// Stops watching and puts back the constants from before the tune. main.cpp calls this when a test auton is
// cancelled, so a half-finished tune never leaves trial values behind.
void cancel();

}  // namespace autotune
