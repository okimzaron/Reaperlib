#pragma once

// [Reaper, idea from RW-Template] Field-wall geometry for distance sensors: where a beam hits, and what a reading says about x / y.
#include <cmath>

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
namespace reaper::walls::settings {
// How far odometry may have drifted (in, each axis) when deciding which wall a beam hits. A reading is only
// used if drifting this far couldn't make it hit the other wall instead.
inline constexpr double DRIFT = 2.0;
inline constexpr double MIN_CORNER_GAP = 1.0;  // never use a beam that lands closer than this to a corner
}  // namespace reaper::walls::settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
// Field: square, centre (0, 0), walls at +/- half. Headings in degrees clockwise from +Y. Sensors are placed
// on the robot with x = right, y = forward, angle 0 = facing forward, 90 = facing right.
//
//   Beam b = walls::beam(x, y, heading, sensor_x, sensor_y, sensor_angle);   sensor's spot and direction
//   Hit h = walls::hit(b, half);                                            distance to the wall it hits
//   Fix f = walls::fix(x, y, heading, sx, sy, angle, reading, half, max_angle, corner_margin);
//           f.axis == Axis::X -> f.value is the robot's x; Axis::Y -> y; Axis::None -> don't trust it
namespace reaper::walls {

struct Beam {
  double x, y;    // sensor face on the field (in)
  double dx, dy;  // unit direction the beam points
};
struct Hit {
  double distance;  // along the beam to the wall (in)
  bool x_wall;      // true = east / west wall (x = +/- half), false = north / south
  double along;     // where on that wall it lands: y for an x wall, x for a y wall
};
enum class Axis { None, X, Y };
struct Fix {
  Axis axis = Axis::None;
  double value = 0;
};

// Rotates a robot-relative offset (x right, y forward) to the field.
inline void to_field(double rx, double ry, double heading_deg, double& fx, double& fy) {
  const double h = heading_deg * M_PI / 180.0, s = std::sin(h), c = std::cos(h);
  fx = rx * c + ry * s;
  fy = -rx * s + ry * c;
}

inline Beam beam(double x, double y, double heading_deg, double sx, double sy, double sensor_angle_deg) {
  Beam b;
  double ox, oy;
  to_field(sx, sy, heading_deg, ox, oy);
  b.x = x + ox;
  b.y = y + oy;
  const double a = (heading_deg + sensor_angle_deg) * M_PI / 180.0;
  b.dx = std::sin(a);
  b.dy = std::cos(a);
  return b;
}

inline Hit hit(const Beam& b, double half) {
  // Time (in inches of beam) to reach the x wall and the y wall it points at; the nearer one is hit.
  const double tx = std::fabs(b.dx) > 1e-9 ? (std::copysign(half, b.dx) - b.x) / b.dx : INFINITY;
  const double ty = std::fabs(b.dy) > 1e-9 ? (std::copysign(half, b.dy) - b.y) / b.dy : INFINITY;
  if (tx < ty) return {tx, true, b.y + tx * b.dy};
  return {ty, false, b.x + ty * b.dx};
}

inline Fix fix(double x, double y, double heading_deg, double sx, double sy, double sensor_angle_deg,
               double reading, double half, double max_angle_deg, double corner_margin) {
  Beam b = beam(x, y, heading_deg, sx, sy, sensor_angle_deg);
  b.x = std::fmax(-half + 0.1, std::fmin(half - 0.1, b.x));  // a sensor a hair outside the wall still works
  b.y = std::fmax(-half + 0.1, std::fmin(half - 0.1, b.y));
  const Hit h = hit(b, half);
  if (!std::isfinite(h.distance)) return {};

  // Straight on is cos = 1; steeper than max_angle reads badly.
  const double square_on = std::fabs(h.x_wall ? b.dx : b.dy), sideways = std::fabs(h.x_wall ? b.dy : b.dx);
  if (square_on < std::cos(max_angle_deg * M_PI / 180.0)) return {};

  // Drift of up to DRIFT in x and y moves the landing spot by at most DRIFT * (1 + sideways / square_on).
  // If that could push it past the corner, we can't be sure which wall it's reading.
  const double to_corner = half - std::fabs(h.along);
  const double wobble = settings::DRIFT * (1.0 + sideways / square_on);
  if (to_corner < std::fmax(wobble, settings::MIN_CORNER_GAP)) return {};
  if (corner_margin > 0 && to_corner < corner_margin) return {};  // loaders etc. sit in the corners

  // Wall, back along the beam by the reading, back from the sensor to the robot's centre.
  double ox, oy;
  to_field(sx, sy, heading_deg, ox, oy);
  if (h.x_wall) return {Axis::X, std::copysign(half, b.dx) - reading * b.dx - ox};
  return {Axis::Y, std::copysign(half, b.dy) - reading * b.dy - oy};
}

}  // namespace reaper::walls

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// A beam leaving the sensor reaches x = +/-half after (wall - x) / dx inches and y = +/-half after
// (wall - y) / dy inches; whichever comes first is the wall it hits. Turning a reading back into a position
// is the same line run backwards: the wall, minus the reading along the beam, minus the sensor's offset.
// The only hard part is trusting the answer. Near a corner, a small odometry error could mean the beam
// really hits the other wall, and then the "fix" would be miles off. Moving the sensor by e in x and y moves
// the landing spot along the wall by up to e * (1 + tan of the angle to the wall), so a reading is only used
// when the landing spot is farther than that from the corner.
