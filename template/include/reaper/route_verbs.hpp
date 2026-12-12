#pragma once

// [Reaper] Route verbs: what a route is written in. drive(24_in); turn_to(90_deg); swing_left(45_deg);
#include <functional>
#include <initializer_list>

#include "reaper/drive.hpp"
#include "reaper/units.hpp"

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
namespace reaper::verbs::settings {
inline constexpr int DRIVE_SPEED = 127;  // default top speed for drives (0-127)
inline constexpr int TURN_SPEED = 90;    // turns
inline constexpr int SWING_SPEED = 90;   // swings
inline constexpr int PUSH_POWER = 50;    // push()
inline constexpr int CLAW_MS = 250;      // motor claw only: how long claw_close / claw_open run the motor
inline constexpr int CLAW_POWER = 127;   // motor claw only
inline constexpr int LIFT_WAIT_MS = 2500;  // longest lift_wait() waits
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
//   turn_left_to(90_deg);                     always turn left (counter-clockwise) to get there
//   turn_right_to(270_deg);                   always turn right (clockwise)
//   turn_long_to(90_deg);                     the long way round
//   swing_left(90_deg, Way::Long);            swings and arcs take a way too: Way::Left / Right / Long
//   arc_left(45_deg, 30);                     like swing_left, but the right side runs at 30: a wider curve
//   arc_right(0_deg, 40, 100);                right side drives at 100, left side follows at 40
//   chain();                                  the NEXT move ends early, still moving, and the one after carries on
//   push(250_ms);                             drive into something at raw power (lines up on goals / walls)
//   pause(200_ms);
//
// Field moves (use odometry; x / y are field inches, set start_at first):
//   drive_to(24_in, 48_in);                   drive to that spot, turning on the way
//   drive_to(24_in, 48_in, 90_deg);           ... and arrive facing 90 (curves in)
//   back_to(0_in, 24_in);                     same, driving backwards
//   drive_to(24_in, 48_in, 6_in, claw_close); run claw_close once within 6 in of the spot, keep driving
//   face(24_in, 48_in);                       turn to look at that spot (face_back: back of the robot)
//   swing_left_face(24_in, 48_in);            swing until facing that spot (swing_right_face: other side)
//   path({{0_in, 24_in}, {24_in, 48_in}, {48_in, 48_in}});   drive through each spot without stopping
//   path_back({...});
//   path({...}, 2, claw_close);               run claw_close when passing spot 2, keep driving
//   curve({{0_in, 24_in}, {24_in, 48_in}});   like path, with the corners rounded off (curve_back too)
//
// Mechanisms:
//   lift_to("High");                          start the lift moving to a preset (lift.hpp); doesn't wait
//   lift_wait();                              wait for the lift to get there
//   claw_close();  claw_open();               piston claw fires; motor claw runs CLAW_MS
//   roller_for(400_ms);                       spin the roller for a time (no sensor needed); roller_for(400_ms, -127) reverses
//   roller_spin(127);  roller_stop();         start / stop it and keep driving
//   roller_to_color();                        turn to the alliance colour (needs the optical sensor)
namespace reaper::verbs {

using reaper::Way;  // Way::Shortest, Way::Left, Way::Right, Way::Long

void start_at(Length x, Length y, Angle heading);

void drive(Length distance, int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void drive(Length distance, Length at, const std::function<void()>& action, int speed = settings::DRIVE_SPEED,
           Time timeout = Time{0});

void turn_to(Angle heading, int speed = settings::TURN_SPEED, Time timeout = Time{0});
void turn_by(Angle amount, int speed = settings::TURN_SPEED, Time timeout = Time{0});

void swing_left(Angle heading, int speed = settings::SWING_SPEED, Time timeout = Time{0});
void swing_right(Angle heading, int speed = settings::SWING_SPEED, Time timeout = Time{0});
void swing_left(Angle heading, Way way, int speed = settings::SWING_SPEED, Time timeout = Time{0});
void swing_right(Angle heading, Way way, int speed = settings::SWING_SPEED, Time timeout = Time{0});

void turn_left_to(Angle heading, int speed = settings::TURN_SPEED, Time timeout = Time{0});
void turn_right_to(Angle heading, int speed = settings::TURN_SPEED, Time timeout = Time{0});
void turn_long_to(Angle heading, int speed = settings::TURN_SPEED, Time timeout = Time{0});

void arc_left(Angle heading, int other_speed, int speed = settings::SWING_SPEED, Time timeout = Time{0});
void arc_right(Angle heading, int other_speed, int speed = settings::SWING_SPEED, Time timeout = Time{0});
void arc_left(Angle heading, int other_speed, Way way, int speed = settings::SWING_SPEED, Time timeout = Time{0});
void arc_right(Angle heading, int other_speed, Way way, int speed = settings::SWING_SPEED, Time timeout = Time{0});

void chain();

void push(Time time, int power = settings::PUSH_POWER);
void pause(Time time);

struct Spot {
  Length x, y;
};
void drive_to(Length x, Length y, int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void drive_to(Length x, Length y, Angle heading, int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void back_to(Length x, Length y, int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void back_to(Length x, Length y, Angle heading, int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void drive_to(Length x, Length y, Length within, const std::function<void()>& action,
              int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void back_to(Length x, Length y, Length within, const std::function<void()>& action,
             int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void face(Length x, Length y, int speed = settings::TURN_SPEED, Time timeout = Time{0});
void face_back(Length x, Length y, int speed = settings::TURN_SPEED, Time timeout = Time{0});
void swing_left_face(Length x, Length y, int speed = settings::SWING_SPEED, Time timeout = Time{0});
void swing_right_face(Length x, Length y, int speed = settings::SWING_SPEED, Time timeout = Time{0});
void path(std::initializer_list<Spot> spots, int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void path_back(std::initializer_list<Spot> spots, int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void path(std::initializer_list<Spot> spots, int at_spot, const std::function<void()>& action,
          int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void path_back(std::initializer_list<Spot> spots, int at_spot, const std::function<void()>& action,
               int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void curve(std::initializer_list<Spot> spots, int speed = settings::DRIVE_SPEED, Time timeout = Time{0});
void curve_back(std::initializer_list<Spot> spots, int speed = settings::DRIVE_SPEED, Time timeout = Time{0});

bool lift_to(const char* preset);
bool lift_wait();
void claw_close();
void claw_open();

void roller_for(Time time, int power = 127);
void roller_spin(int power = 127);
void roller_stop();
bool roller_to_color(Time timeout = Time{0});

}  // namespace reaper::verbs

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// Each verb is one move on the drivetrain (drive.hpp) followed by wait(). The "at" form starts the drive,
// waits until it is that far in (wait_until), runs the action on the route's own task, then waits for the
// rest of the drive. The action should be quick (fire a piston, start the lift); a slow action delays only
// the check that follows it, never the drive, which keeps going in the background.
// push() hands the motors raw power for the time given, then stops; the next verb takes over normally.
// Field moves flip x / y / heading for blue the same way start_at does, so one route works on both sides.
// lift_to only starts the lift: it moves on its own task while the route keeps driving. A motor claw is
// powered through lift.hpp (the lift task owns that motor), so it can't fight the driver or a sequence.
// chain() marks the next move: it ends CHAIN_INCHES / CHAIN_DEGREES (drive.hpp) short, still at speed, and the
// move after it takes over from there with no stop and no slew ramp. If nothing follows within CHAIN_HOLD_MS
// the motors stop. On blue, Way::Left / Way::Right swap along with the headings.
// curve() rounds each corner by cutting it (Chaikin), up to three times, then follows that like path().
// turn_by() adds to the heading the last move aimed for, not the heading the robot happens to be at, so a
// turn that lands 1 deg short doesn't make every later turn 1 deg off too.
