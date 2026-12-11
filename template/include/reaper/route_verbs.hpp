#pragma once

// [Reaper] Route verbs: what a route is written in. drive(24_in); turn_to(90_deg); swing_left(45_deg);
#include <functional>

#include "reaper/drive.hpp"
#include "reaper/units.hpp"

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
namespace reaper::verbs::settings {
inline constexpr int DRIVE_SPEED = 110;  // default top speed for drives (0-127)
inline constexpr int TURN_SPEED = 90;    // turns
inline constexpr int SWING_SPEED = 90;   // swings
inline constexpr int PUSH_POWER = 50;    // push()
}  // namespace reaper::verbs::settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
// Every verb waits until its move is finished, so a route reads top to bottom like a play-by-play.
// Speeds are 0-127 and optional. A timeout (e.g. 0.8_s) is optional too: the move ends when it runs out, even
// if it hasn't settled, which is how fast routes stay fast. Headings are written for red; on blue they flip
// automatically when alliance.hpp says the field is mirrored.
//
//   start_at(-36_in, -60_in, 0_deg);         where the robot is placed (once, first line of the route)
//   drive(24_in);                             forward 24 in, holding the current heading
//   drive(-12_in, 70);                        back 12 in at speed 70
//   drive(24_in, 110, 0.8_s);                 give up after 0.8 s
//   drive(36_in, 18_in, claw_close);          run claw_close 18 in into the drive, keep driving
//   turn_to(90_deg);                          face 90 deg (shortest way round)
//   turn_by(-45_deg);                         45 deg left of where the last move aimed
//   swing_left(45_deg);                       left side drives, pivots on the right wheels, ends facing 45
//   swing_right(0_deg);
//   push(250_ms);                             drive into something at raw power (lines up on goals / walls)
//   pause(200_ms);
namespace reaper::verbs {

void start_at(Length x, Length y, Angle heading);

void drive(Length distance, int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void drive(Length distance, Length at, const std::function<void()>& action, int speed = settings::DRIVE_SPEED,
           Time timeout = Time{0});

void turn_to(Angle heading, int speed = settings::TURN_SPEED, Time timeout = Time{0});
void turn_by(Angle amount, int speed = settings::TURN_SPEED, Time timeout = Time{0});

void swing_left(Angle heading, int speed = settings::SWING_SPEED, Time timeout = Time{0});
void swing_right(Angle heading, int speed = settings::SWING_SPEED, Time timeout = Time{0});

void push(Time time, int power = settings::PUSH_POWER);
void pause(Time time);

}  // namespace reaper::verbs

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// Each verb is one move on the drivetrain (drive.hpp) followed by wait(). The "at" form starts the drive,
// waits until it is that far in (wait_until), runs the action on the route's own task, then waits for the
// rest of the drive. The action should be quick (fire a piston, start the lift); a slow action delays only
// the check that follows it, never the drive, which keeps going in the background.
// push() hands the motors raw power for the time given, then stops; the next verb takes over normally.
// turn_by() adds to the heading the last move aimed for, not the heading the robot happens to be at, so a
// turn that lands 1 deg short doesn't make every later turn 1 deg off too.
