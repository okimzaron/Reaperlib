/*
This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

#pragma once

// [Reaper, idea from LightLib and RW-Template] PID auto-tuner.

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

// ============================================================================================================
// Brain screen for the auto-tuner (also used by feedforward::measure())
// ============================================================================================================
// [Reaper, idea from RW-Template] The current the current run drawn as a graph against
// its target, plus three lines of text. It sits on LVGL's top layer over the dashboard; a tap hides it until
// the next run starts. All functions are safe to call from any task: they only store values, and an LVGL
// timer (on the display task) draws them.
namespace autotune::screen {

// Builds the overlay the first time, then shows it.
void show();

// Top line, status line and bottom line. nullptr leaves a line as it is.
void text(const char* title, const char* status, const char* bottom);

// Starts a new graph. The yellow line sits at `target` and the y axis runs from 0 to `full_scale`.
void run_begin(double target, double full_scale);

// Adds the next point to the current graph (the tuner adds one every 20 ms; extra points are dropped).
void sample(double value);

}  // namespace autotune::screen
