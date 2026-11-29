#pragma once

// [Reaper] Your field map (yours to edit).
#include "Reaper-Template/field_map_core.hpp"

// FIELD MAP FOR LOCALIZATION
// List the field elements that can block a distance sensor's view of the wall: goals, loaders, barriers.
// Localization then ignores any sensor whose beam would pass near one of them. Edit the SETTINGS section for
// your game, rebuild, upload. Guide and measuring tips: https://reaperlib.online/docs/#field-map.
//
// Coordinates: inches from the field center, +X right and +Y forward as seen from your starting side (the
// same frame as chassis.odom_xyt_set()). Take positions from your game manual's field drawings, then check
// them with a tape measure on a real field.
namespace field_map {

inline localization::FieldMap obstacles() {
  localization::FieldMap map;

  // ========================== SETTINGS ==========================
  // Clearance added around every obstacle (inches): covers position error and the beam's width.
  map.margin = 2.0;

  // Round things: {x, y, radius}
  map.circles = {
      // {0.0, 0.0, 5.0},       // example: a round goal in the middle of the field
      // {21.0, 47.5, 4.0},     // example: a goal leg
  };

  // Straight things: {x1, y1, x2, y2}
  map.segments = {
      // {-24.0, 0.0, 24.0, 0.0},  // example: a barrier across the middle
  };
  // ======================== END SETTINGS ========================

  return map;
}

// [Reaper] CONTACT POINTS
// Where the robot's centre is, and which way it faces, while it is pressed against a field element: your
// aligner seated on a goal, the robot against a match loader in skills. After pushing into one, a route calls
//   localization::contact_reset(field_map::GOAL_1);
// and odometry snaps to that pose, wiping out drift and any counts a bouncing tracking wheel gained or lost.
// It waits for the bounce to settle first, and refuses if odometry thinks the robot is more than max_jump
// inches away (wrong contact, or it never got there).
//
// Fields: {x, y, heading, fix_x, fix_y, fix_heading, max_jump, max_turn}. Written for red, same frame as above.
//   fix_x / fix_y: which axes the contact really pins. A V-shaped aligner on a goal pins both; flat against
//                  a loader on the left wall pins only X (it can still be slid along the wall).
//   fix_heading:   only if the contact squares the robot up every time.
//
// Finding the numbers: seat the robot on the element the way the route will, do a wall reset or check the
// position by tape measure, then read X / Y / heading off the controller screen. Do it a few times and
// average.
// ========================== SETTINGS ==========================
inline constexpr localization::Contact GOAL_1{0.0, 0.0, 0.0, true, true, false, 6.0, 10.0};    // example: fill in
inline constexpr localization::Contact LOADER_1{0.0, 0.0, 0.0, true, true, false, 6.0, 10.0};  // example: fill in
// ======================== END SETTINGS ========================

}  // namespace field_map
