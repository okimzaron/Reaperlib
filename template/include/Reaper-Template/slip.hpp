#pragma once

// [Reaper] Slip detection. Compares what the drive motors say the robot did with what it really did:
//   - drive wheels against a parallel tracking wheel (spinning wheels, or the robot being shoved), and
//   - in turns, the wheel-measured turn against the IMU (needs chassis.drive_width_set()).
// When a slip is found it is printed while a route runs ("[Slip] left wheels spun 1.4 in more than the robot
// moved"), and localization trusts odometry less until the distance sensors confirm the position again.
//
// Without a tracking wheel and without a drive width there is nothing to compare against, and it stays off.
// Settings: slip_settings.hpp. Every function is safe to call from any task.
#include "Reaper-Template/slip_core.hpp"

namespace ez {
class Drive;
}

namespace slip {

// Starts the check. False when it is turned off or has nothing to compare against.
bool start(ez::Drive& chassis);

// True when the check is running.
bool available();

// True if a slip happened in the last settings::HOLD_MS.
bool slipping();

// The most recent slip (kind None before the first one).
Event last();

// Slips since start, or since count_reset().
unsigned count();
void count_reset();

// Inches of slip not yet handed to localization; resets to 0. Localization calls this.
double take_unaccounted();

const char* kind_name(Kind kind);

// Drive wheel travel from the motor encoders, in inches (each side's motors averaged). Uses the wheel size and
// RPM from robot_hardware.hpp, so it is right with or without tracking wheels. False if no motor could be read.
bool wheel_travel(double& left, double& right);

}  // namespace slip
