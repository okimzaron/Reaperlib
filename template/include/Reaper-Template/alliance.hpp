#pragma once

// [Reaper] Alliance.
#include "Reaper-Template/roller.hpp"
#include "reaper/drive.hpp"

// ============================================================================================================
// 1. SETTINGS (yours to edit)
// ============================================================================================================
namespace alliance {

// How the blue alliance's half of the field relates to red's. This changes from game to game, so check the
// field drawing each season:
//   ROTATE_180  blue's half is red's half turned around the field centre. A route written for red runs
//               unchanged from blue's matching start: every drive, turn and swing is the same from the
//               robot's point of view. Nothing gets flipped.
//   MIRROR_X    blue's half is red's half mirrored left <-> right (across the line from the middle of the
//               bottom wall to the middle of the top wall). The route verbs flip headings, swings and
//               start_at() for you; wrap any other field numbers in alliance::x() / alliance::y().
//   MIRROR_Y    blue's half is red's half mirrored top <-> bottom. Same helpers, flipped the other way.
enum class Symmetry { ROTATE_180, MIRROR_X, MIRROR_Y };
inline constexpr Symmetry FIELD_SYMMETRY = Symmetry::ROTATE_180;

}  // namespace alliance

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
namespace alliance {

bool red();
bool blue();

// True when blue is picked and the field is mirrored, i.e. when the helpers below change their input.
bool flipped();

// Field X / Y (inches, field centre = 0) and heading (degrees, clockwise from +Y) written for red.
double x(double red_x);
double y(double red_y);
double heading(double red_heading);

// Swing side written for red. A mirrored field swaps left and right swings.
reaper::Swing swing(reaper::Swing red_side);

// A whole pose written for red.
void pose(double& x, double& y, double& heading);

}  // namespace alliance

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
namespace alliance {

inline bool red() { return roller::target_get() != roller::Color::Blue; }
inline bool blue() { return !red(); }
inline bool flipped() { return blue() && FIELD_SYMMETRY != Symmetry::ROTATE_180; }

inline double x(double red_x) { return flipped() && FIELD_SYMMETRY == Symmetry::MIRROR_X ? -red_x : red_x; }
inline double y(double red_y) { return flipped() && FIELD_SYMMETRY == Symmetry::MIRROR_Y ? -red_y : red_y; }

inline double heading(double red_heading) {
  if (!flipped()) return red_heading;
  // Headings are clockwise from +Y. Mirroring left <-> right turns clockwise into counter-clockwise;
  // mirroring top <-> bottom also points +Y the other way.
  return FIELD_SYMMETRY == Symmetry::MIRROR_X ? -red_heading : 180.0 - red_heading;
}

inline reaper::Swing swing(reaper::Swing red_side) {
  if (!flipped()) return red_side;
  return red_side == reaper::Swing::Left ? reaper::Swing::Right : reaper::Swing::Left;
}

inline void pose(double& px, double& py, double& ph) {
  px = x(px);
  py = y(py);
  ph = heading(ph);
}

}  // namespace alliance
