#pragma once

// [Reaper] Slip detection settings. The code lives in slip.hpp.
namespace slip::settings {

// Turns slip detection off completely.
inline constexpr bool ENABLED = true;

// Print each slip to the terminal while a route runs (autonomous or a test auton). Driver control never prints.
inline constexpr bool PRINT = true;

// Every check compares the last WINDOW_MS of motion.
inline constexpr unsigned WINDOW_MS = 100;

// ---- Wheels against tracking wheels (needs at least one parallel tracking wheel) -------------------------
// A side slipped when its drive wheels and its tracking wheel disagree by more than MIN_IN and by more than
// RATIO of the distance moved. Only checked while driving fairly straight (turning less than
// STRAIGHT_DEG per window), because in a turn the drive wheels and the tracking wheel travel different arcs.
inline constexpr double MIN_IN = 0.4;
inline constexpr double RATIO = 0.25;
inline constexpr double STRAIGHT_DEG = 2.0;

// ---- Wheels against the IMU in turns (needs chassis.drive_width_set(), from wheel centre to wheel centre) --
// A turn slipped when the wheels say the robot turned more than TURN_RATIO times what the IMU measured, by at
// least TURN_MIN_DEG. Tank drives always scrub a little in turns; raise TURN_RATIO if normal turns get flagged.
inline constexpr double TURN_RATIO = 1.3;
inline constexpr double TURN_MIN_DEG = 4.0;

// How long slip::slipping() stays true after a slip.
inline constexpr unsigned HOLD_MS = 300;

}  // namespace slip::settings
