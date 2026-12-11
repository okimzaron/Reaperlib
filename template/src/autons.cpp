#include "main.h"

// [Reaper] Every tuning number for autonomous moves. Routes live in src/routes/.
void default_constants() {
  // PID gains: kP, kI, kD, start_i (kI only builds up within this error; 0 = always).
  // Tune with autotune::drive() / heading() / turn() / swing(), or by hand: kP first, then kD.
  chassis.gains_set(reaper::Move::Drive, {0.0, 0.0, 0.0, 0.0});
  chassis.gains_set(reaper::Move::Heading, {0.0, 0.0, 0.0, 0.0});
  chassis.gains_set(reaper::Move::Turn, {0.0, 0.0, 0.0, 0.0});
  chassis.gains_set(reaper::Move::Swing, {0.0, 0.0, 0.0, 0.0});

  // When a move is finished: {small error, small ms, big error, big ms, stall ms, timeout ms}.
  // Drives in inches, turns and swings in degrees. A move's own timeout (drive(24_in, 110, 0.8_s)) wins.
  chassis.exit_set(reaper::Move::Drive, {1.0, 90, 3.0, 250, 300, 3000});
  chassis.exit_set(reaper::Move::Turn, {3.0, 90, 7.0, 250, 300, 2000});
  chassis.exit_set(reaper::Move::Swing, {3.0, 90, 7.0, 250, 300, 2000});

  // Drives ramp up by this much power every 10 ms (stops wheelies and wheel spin). 0 = off.
  chassis.slew_set(8.0);
  chassis.odom_set(7.0, 0.6, 6.0);  // path look-ahead (in), drive_to curve (0-1), straight-in radius (in)

  // Feedforward: kS for drives, kS for turns/swings. 0, 0 = off. Measure with feedforward::measure().
  // Battery compensation: only turn on if feedforward::measure() shows kV rising on a tired battery.
  chassis.feedforward_set(0.0, 0.0);
  chassis.battery_compensation_set(false);
}
