#pragma once

// [Reaper] Field layout and the start-position check. Edit the values here; the code lives in alliance.hpp
// and start_check.hpp.
namespace field_settings {

// ---- Alliance -------------------------------------------------------------------------------------------
// How the blue alliance's half of the field relates to red's. This changes from game to game, so check the
// field drawing each season:
//   ROTATE_180  blue's half is red's half turned around the field centre. A route written for red runs
//               unchanged from blue's matching start: every drive, turn and swing is the same from the
//               robot's point of view. Nothing gets flipped.
//   MIRROR_X    blue's half is red's half mirrored left <-> right (across the line from the middle of the
//               bottom wall to the middle of the top wall). Wrap field numbers in alliance::x(),
//               alliance::heading() and alliance::swing() so they flip when blue is picked.
//   MIRROR_Y    blue's half is red's half mirrored top <-> bottom. Same helpers, flipped the other way.
enum class Symmetry { ROTATE_180, MIRROR_X, MIRROR_Y };
inline constexpr Symmetry FIELD_SYMMETRY = Symmetry::ROTATE_180;

// ---- Start-position check -------------------------------------------------------------------------------
// Give a route a start pose ({"Match 01", "...", {x, y, heading}, [] {...}}) and, before the match, the
// distance sensors check that the robot sits on it. The brain's Home page and the controller say which way
// to move it until it turns green. Needs at least two distance sensors that see different walls.
inline constexpr bool START_CHECK = true;

// Counts as placed when the robot is within this of the start pose.
inline constexpr double START_OK_DISTANCE_IN = 0.5;
inline constexpr double START_OK_HEADING_DEG = 1.5;

// How far off the heading can be when the robot is placed. The sensors can only measure heading when they
// are mounted spread out along a wall; otherwise this is what the check assumes. With a physical aligner
// that squares the robot up, 1-2 degrees is right.
inline constexpr double START_HEADING_TRUST_DEG = 2.0;

// When autonomous starts, use the measured position instead of the route's start pose if the robot is a
// little off (within these limits). A robot further off still starts from the route's pose, and the
// terminal says by how much it was off.
inline constexpr bool START_AUTO_CORRECT = true;
inline constexpr double START_MAX_CORRECT_IN = 2.0;
inline constexpr double START_MAX_CORRECT_DEG = 3.0;

// Show the move-it guidance on the controller. During a match (field controller connected and disabled) it
// always shows; at practice it shows once the robot is within START_PLACING_RANGE_IN of the start pose and
// not moving, so it doesn't cover the normal controller screen while driving.
inline constexpr bool START_CONTROLLER_GUIDANCE = true;
inline constexpr double START_PLACING_RANGE_IN = 8.0;

// One short rumble the moment the robot becomes correctly placed.
inline constexpr bool START_RUMBLE_WHEN_PLACED = true;

}  // namespace field_settings
