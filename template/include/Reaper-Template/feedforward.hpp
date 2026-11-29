#pragma once

// [Reaper] Measures the drive's feedforward numbers on the robot (FRC calls this "characterization").
//
// Put it in an empty route, select it, and run it with the test-auton buttons (no field controller):
//   ez::Auton match_14() {
//     return {"Measure FF", "Feedforward measurement", [] { feedforward::measure(); }};
//   }
// It needs about 4 ft of clear floor in front of the robot. The robot:
//   1. creeps the power up until it starts to drive forward, then backward     -> kS (drive)
//   2. does the same turning clockwise and counter-clockwise                    -> kS (turn)
//   3. drives forward and back at three powers and measures the speed          -> kV
// It finishes back near where it started. The terminal then shows a line to paste into default_constants()
// in src/autons.cpp:
//   chassis.drive_feedforward_set(9.5, 14.0);
//
// kV (the power it takes for each inch per second of speed) isn't used by the drive yet. It is printed so you
// can check your battery: run this on a full battery and again on a tired one. If kV goes up by more than about
// 5% on the tired battery, the robot really slows down as the battery drains, and
// chassis.drive_battery_compensation_set(true) will fix it. If it doesn't go up, leave compensation off.
//
// Feedforward never changes driver control. Measure and set it BEFORE running the PID auto-tuner, because
// the tuner tunes whatever the drive does with feedforward included.
// It refuses to run while a field controller / competition switch is connected.

namespace feedforward {

struct Options {
  double max_power = 70;  // highest power for the kV runs (0-127). Lower it if you have less than 4 ft of room
};

struct Result {
  bool ok = false;      // false: refused, or the robot never started moving
  double ks_drive = 0;  // output units (0-127)
  double ks_turn = 0;
  double kv = 0;        // output units per inch per second
  double battery_volts = 0;
  int battery_percent = 0;
};

Result measure(const Options& options = {});

}  // namespace feedforward
