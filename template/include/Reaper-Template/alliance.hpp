#pragma once

// [Reaper] Alliance. The RED / BLUE button on the brain's Routes page is the one alliance setting: it sets
// the roller's target colour, and (on a mirrored field) which way routes flip.
//
// Write every route for red. What happens when blue is picked depends on FIELD_SYMMETRY in
// field_settings.hpp:
//   ROTATE_180  nothing flips: the same route runs from blue's matching start. The helpers below return
//               their input unchanged, so wrapping numbers in them is harmless.
//   MIRROR_X/Y  the helpers flip their input when blue is picked:
//                 chassis.pid_turn_set(alliance::heading(90), 110);
//                 chassis.pid_swing_set(alliance::swing(ez::LEFT_SWING), alliance::heading(45), 110);
//                 chassis.pid_odom_set({{alliance::x(24), 36}, ez::fwd, 110});
//               Start poses given to a route are flipped automatically.
#include "Reaper-Template/field_settings.hpp"
#include "Reaper-Template/util.hpp"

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
ez::e_swing swing(ez::e_swing red_side);

// A whole pose written for red.
void pose(double& x, double& y, double& heading);

}  // namespace alliance
