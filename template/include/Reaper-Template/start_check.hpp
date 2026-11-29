#pragma once

// [Reaper] Start-position check.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "Reaper-Template/localization.hpp"

// ============================================================================================================
// 1. SETTINGS (yours to edit)
// ============================================================================================================
namespace start_check::settings {

// Give a route a start pose ({"Match 01", "...", {x, y, heading}, [] {...}}) and, before the match, the
// distance sensors check that the robot sits on it. The brain's Home page and the controller say which way
// to move it until it turns green. Needs at least two distance sensors that see different walls.
inline constexpr bool ENABLED = true;

// Counts as placed when the robot is within this of the start pose.
inline constexpr double OK_DISTANCE_IN = 0.5;
inline constexpr double OK_HEADING_DEG = 1.5;

// How far off the heading can be when the robot is placed. The sensors can only measure heading when they
// are mounted spread out along a wall; otherwise this is what the check assumes. With a physical aligner
// that squares the robot up, 1-2 degrees is right.
inline constexpr double HEADING_TRUST_DEG = 2.0;

// When autonomous starts, use the measured position instead of the route's start pose if the robot is a
// little off (within these limits). A robot further off still starts from the route's pose, and the
// terminal says by how much it was off.
inline constexpr bool AUTO_CORRECT = true;
inline constexpr double MAX_CORRECT_IN = 2.0;
inline constexpr double MAX_CORRECT_DEG = 3.0;

// Show the move-it guidance on the controller. During a match (field controller connected and disabled) it
// always shows; at practice it shows once the robot is within PLACING_RANGE_IN of the start pose and
// not moving, so it doesn't cover the normal controller screen while driving.
inline constexpr bool CONTROLLER_GUIDANCE = true;
inline constexpr double PLACING_RANGE_IN = 8.0;

// One short rumble the moment the robot becomes correctly placed.
inline constexpr bool RUMBLE_WHEN_PLACED = true;

}  // namespace start_check::settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
namespace start_check {

using localization::Pose;

// How to move the robot from `measured` to `expected`, in the robot's own directions (as the person placing
// it sees them): + right, + forward, + clockwise.
struct Guidance {
  double right_in = 0, forward_in = 0, turn_deg = 0;
};

enum class State {
  Off,        // START_CHECK is false, or the check hasn't run yet
  NoRoute,    // the selected route has no start pose
  NoSensors,  // no distance sensors configured
  CantSee,    // the sensors can't see the walls they should from the start pose (or the robot is far off)
  Adjust,     // measured, not yet within START_OK_DISTANCE_IN / START_OK_HEADING_DEG
  Placed,     // measured and within tolerance
};

struct Status {
  State state = State::Off;
  Pose expected, measured;
  bool x = false, y = false, theta = false;  // which parts were measured
  Guidance move;                             // how to move the robot (robot directions)
  double off_in = 0;                         // straight-line distance from the start pose
  std::uint32_t ms = 0;                      // pros::millis() of this result
};

// Starts the check's task. Call once, after localization::start().
bool start(const localization::Config& config);

// Latest result. Safe from any task.
Status status();

// One line for the brain, e.g. "START  move R 1.2  B 0.4 in  turn CW 2.0".
void describe(const Status& status, char* out, unsigned size);

// Called by autonomous(): sets odometry to the selected route's start pose (corrected by the measurement
// when it is close), or to (0, 0, 0) when the route has none.
void apply_at_auton_start();

}  // namespace start_check

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
namespace start_check {

struct Fix {
  bool valid = false;                        // at least one axis measured
  Pose pose;                                 // best-fit pose; parts not measured equal the expected pose
  bool x = false, y = false, theta = false;  // which parts the sensors measured
  int used = 0;                              // sensors that saw the wall they should
  double rms = 0;                            // how far the readings are from the fitted pose, inches
};

namespace detail {
constexpr double PI = 3.141592653589793;

// Beam length from a sensor on the robot at pose p to the wall it faces. Same geometry as beam_blocked().
inline double beam(const localization::Mount& m, const Pose& p, double half) {
  const double h = p.theta * PI / 180.0;
  const double sx = p.x + m.x * std::cos(h) + m.y * std::sin(h);
  const double sy = p.y - m.x * std::sin(h) + m.y * std::cos(h);
  const double b = (p.theta + m.angle) * PI / 180.0;
  const double bx = std::sin(b), by = std::cos(b);
  const double tx = std::fabs(bx) > 1e-9 ? ((bx > 0 ? half : -half) - sx) / bx : 1e9;
  const double ty = std::fabs(by) > 1e-9 ? ((by > 0 ? half : -half) - sy) / by : 1e9;
  return std::min(tx, ty);
}

// Inverts a symmetric 3x3 matrix. False if it is singular.
inline bool invert3(const double a[3][3], double out[3][3]) {
  const double c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
  const double c01 = a[1][2] * a[2][0] - a[1][0] * a[2][2];
  const double c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
  const double det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
  if (!std::isfinite(det) || std::fabs(det) < 1e-12) return false;
  const double inv = 1.0 / det;
  out[0][0] = c00 * inv;
  out[0][1] = (a[0][2] * a[2][1] - a[0][1] * a[2][2]) * inv;
  out[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * inv;
  out[1][0] = c01 * inv;
  out[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * inv;
  out[1][2] = (a[0][2] * a[1][0] - a[0][0] * a[1][2]) * inv;
  out[2][0] = c02 * inv;
  out[2][1] = (a[0][1] * a[2][0] - a[0][0] * a[2][1]) * inv;
  out[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * inv;
  return true;
}
}  // namespace detail

// Tuning for measure(). The defaults suit V5 distance sensors.
struct Limits {
  double reading_sigma_in = 0.3;   // how noisy one (median-filtered) reading is
  double position_trust_in = 6.0;  // how far off the robot may be placed before the check stops helping
  double heading_trust_deg = 2.0;  // how far off the heading may be (settings::HEADING_TRUST_DEG)
  double gross_in = 12.0;          // a reading this far from what the start pose predicts is not the wall
  double measured_in = 0.4;        // an axis counts as measured when known to within this (1 sigma)
  double measured_deg = 1.0;       // same for heading
};

// readings: inches per sensor (front, right, back, left), negative = no reading.
inline Fix measure(const localization::Config& c, const Pose& expected, const std::array<double, 4>& readings,
                   const Limits& lim = {}) {
  Fix fix;
  fix.pose = expected;
  const double half = c.field_half_size;

  // Sensors that should see a wall from the expected pose, and do.
  int use[4];
  double dist[4];
  int n = 0;
  for (int i = 0; i < 4; ++i) {
    const auto& m = c.sensors[i];
    const double d = readings[i] * m.scale;
    if (!m.port || !std::isfinite(d) || d < 1.5 || d > c.max_range) continue;
    double unused = 0;
    if (!reaper_rw::distanceResetPosition(expected.x, expected.y, expected.theta, m.x, m.y, m.angle, d, half,
                                          c.max_angle, c.corner_margin, unused))
      continue;  // aimed into a corner or at a steep angle
    if (localization::beam_blocked(c.field_map, half, expected.x, expected.y, expected.theta, m.x, m.y, m.angle))
      continue;  // a mapped field element sits in front of that wall
    if (std::fabs(d - detail::beam(m, expected, half)) > lim.gross_in) continue;  // seeing something else
    use[n] = i;
    dist[n] = d;
    ++n;
  }
  fix.used = n;
  if (n == 0) return fix;

  // Gauss-Newton on (x, y, heading), with a soft pull towards the expected pose so parts the sensors
  // cannot see stay put instead of wandering.
  const double prior[3] = {lim.position_trust_in, lim.position_trust_in, lim.heading_trust_deg};
  const double step[3] = {0.01, 0.01, 0.02};
  const double w = 1.0 / (lim.reading_sigma_in * lim.reading_sigma_in);
  double p[3] = {expected.x, expected.y, expected.theta};
  const double e[3] = {expected.x, expected.y, expected.theta};
  double cov[3][3] = {};
  bool solved = false;
  for (int iter = 0; iter < 8; ++iter) {
    double h[3][3] = {}, g[3] = {};
    for (int k = 0; k < 3; ++k) {
      h[k][k] = 1.0 / (prior[k] * prior[k]);
      g[k] = (e[k] - p[k]) / (prior[k] * prior[k]);
    }
    for (int s = 0; s < n; ++s) {
      const auto& m = c.sensors[use[s]];
      const Pose at{p[0], p[1], p[2]};
      const double r = dist[s] - detail::beam(m, at, half);
      double j[3];
      for (int k = 0; k < 3; ++k) {
        double hi[3] = {p[0], p[1], p[2]}, lo[3] = {p[0], p[1], p[2]};
        hi[k] += step[k];
        lo[k] -= step[k];
        j[k] = (detail::beam(m, {hi[0], hi[1], hi[2]}, half) - detail::beam(m, {lo[0], lo[1], lo[2]}, half)) /
               (2 * step[k]);
      }
      for (int a = 0; a < 3; ++a) {
        g[a] += w * j[a] * r;
        for (int b = 0; b < 3; ++b) h[a][b] += w * j[a] * j[b];
      }
    }
    if (!detail::invert3(h, cov)) break;
    solved = true;
    double moved = 0;
    for (int a = 0; a < 3; ++a) {
      double d = 0;
      for (int b = 0; b < 3; ++b) d += cov[a][b] * g[b];
      d = std::clamp(d, -prior[a], prior[a]);  // never jump further than the trust range in one step
      p[a] += d;
      moved = std::max(moved, std::fabs(d));
    }
    if (moved < 1e-4) break;
  }
  if (!solved) return fix;

  fix.x = std::sqrt(std::max(0.0, cov[0][0])) < lim.measured_in;
  fix.y = std::sqrt(std::max(0.0, cov[1][1])) < lim.measured_in;
  fix.theta = std::sqrt(std::max(0.0, cov[2][2])) < lim.measured_deg;
  fix.pose = {fix.x ? p[0] : expected.x, fix.y ? p[1] : expected.y, fix.theta ? p[2] : expected.theta};

  double sum = 0;
  for (int s = 0; s < n; ++s) {
    const double r = dist[s] - detail::beam(c.sensors[use[s]], {p[0], p[1], p[2]}, half);
    sum += r * r;
  }
  fix.rms = std::sqrt(sum / n);
  fix.valid = (fix.x || fix.y) && std::isfinite(fix.pose.x) && std::isfinite(fix.pose.y) &&
              std::isfinite(fix.pose.theta);
  return fix;
}

inline Guidance guidance(const Pose& expected, const Pose& measured) {
  const double dx = expected.x - measured.x, dy = expected.y - measured.y;
  const double h = expected.theta * detail::PI / 180.0;
  // Robot forward is (sin h, cos h) and robot right is (cos h, -sin h) for a clockwise-from-+Y heading.
  return {dx * std::cos(h) - dy * std::sin(h), dx * std::sin(h) + dy * std::cos(h),
          std::remainder(expected.theta - measured.theta, 360.0)};
}

}  // namespace start_check
