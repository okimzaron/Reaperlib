#pragma once

// [Reaper, field map idea from RCL-Tracking] Localization and field map. Guide: https://reaperlib.online/docs/#localization
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
#include "reaper/drive.hpp"
#include "reaper/particles.hpp"
#include "reaper/walls.hpp"

// ============================================================================================================
// 1. SETTINGS (yours to edit)
// ============================================================================================================
// Nothing to edit in this file. Distance sensor ports and positions: robot_hardware.hpp.
// Field obstacles and contact points: include/field_map.hpp.

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
namespace reaper {
class Drive;
}

namespace localization {

// ---- Field map types (fill them in in include/field_map.hpp) ----
struct Circle {  // a post, goal leg, round goal...
  double x, y, r;
};
struct Segment {  // a straight barrier, the long edge of a goal...
  double x1, y1, x2, y2;
};

// [Reaper] A pose the robot is known to be at while pressed against a field element: your aligner seated on
// a goal, the robot against a match loader. localization::contact_reset() snaps odometry to it. Written for
// red (see alliance.hpp), in the same frame as obstacles: inches from the field centre, heading clockwise
// from +Y. Only the parts marked fix_* are reset: a flat face pins one axis, a V or cup pins both, and only
// an aligner that squares the robot up should fix the heading.
struct Contact {
  double x = 0, y = 0, theta = 0;
  bool fix_x = true, fix_y = true, fix_theta = false;
  // Refuse the reset if odometry thinks the robot is further than this from the contact (wrong contact, or
  // the robot never got there). Inches, and degrees for the heading.
  double max_jump = 6.0, max_turn = 10.0;
};

struct FieldMap {
  std::vector<Circle> circles;
  std::vector<Segment> segments;
  // Extra clearance, inches, added around every obstacle: covers position error and the beam's width.
  double margin = 2.0;
};

// ---- Localization ----
struct Pose {
  double x = 0, y = 0, theta = 0;
};
enum class Sensor : unsigned { front, right, back, left };
struct Mount {
  int port = 0;
  double x = 0, y = 0, angle = 0, scale = 1;
};
struct Config {
  std::array<Mount, 4> sensors{{{0, 0, 0, 0, 1}, {0, 0, 0, 90, 1}, {0, 0, 0, 180, 1}, {0, 0, 0, 270, 1}}};
  int particles = 200;
  double field_half_size = 70.25, max_range = 60, max_angle = 30, corner_margin = 0;
  double reset_max_jump = 12;
  unsigned sensor_delay_ms = 40;
  // Distance sensors report how sure they are (0-63) for readings over 200 mm. Below this, the reading is
  // ignored (angled or shiny surfaces, a beam half on an object). 0 turns the check off.
  int min_confidence = 60;
  // Field elements that can block a sensor's view of the wall (include/field_map.hpp). Empty = no checks.
  FieldMap field_map;
};
struct Sample {
  Pose pose;
  double motion_x = 0, motion_y = 0;
  std::uint32_t epoch = 0, ms = 0;
  bool ready = false;
};
struct Correction {
  double x = 0, y = 0;
  bool valid = false;
};
struct Diagnostics {
  Pose estimate;
  double spread_x = 0, spread_y = 0, speed_ips = 0, turn_dps = 0;
  unsigned accepted = 0;
  unsigned blocked = 0;  // sensors skipped last update because a mapped field element was in the way
  bool ready = false;
  // [Reaper] For localization::confident() / lost():
  double gap = 0;               // inches between the filter's estimate and odometry
  bool slip_unresolved = false; // a wheel slip was reported and no reading has confirmed the position since
};

// Call once, after chassis.initialize(). Port 0 disables a distance sensor.
bool start(reaper::Drive& chassis, const Config& config);
// Reset the odometry pose. Filter automatically recenters on the next sample.
void set_pose(Pose pose);
Pose getPose();
Diagnostics diagnostics();

// [Reaper] "Am I sure where I am?" for routes:
//   if (!localization::confident()) localization::distance_reset(localization::Sensor::left, 150);
// confident(): localization is running, the filter's spread is at most max_spread_in on both axes, and it
// isn't lost(). False when no distance sensors are configured (it can't tell).
// lost(): a wheel slip hasn't been confirmed by a reading yet, the filter and odometry disagree by more
// than 4 in, or the spread is over 6 in. A wall reset or a few accepted readings clear it.
bool confident(double max_spread_in = 1.5);
bool lost();

// Snap one axis of the position to a wall seen by `sensor`. The robot must be stopped (vmp::settle() is
// the easy way). False means rejected; last_reset_result() says why.
//
// average_ms = 0 uses a single reading. Above 0, readings are collected for that long (at the sensor's update
// rate, ~35 ms each) and the median is used, which is steadier; 150 is a good value. The reset is refused if
// the readings disagree by more than an inch (something moved in front of the sensor) or the robot moved.
bool distance_reset(Sensor sensor, std::uint32_t average_ms = 0);

enum class ResetResult {
  None,           // no reset attempted yet
  Applied,        // position corrected
  NotRunning,     // localization not started, or no distance sensors configured
  NoReading,      // sensor unplugged, out of range, or every reading failed the confidence check
  TooFewReadings, // averaging got fewer than 3 good readings
  Unsteady,       // averaged readings spread over 1 inch: something moved in front of the sensor
  RobotMoved,     // the robot moved while readings were being collected
  Blocked,        // a field element in include/field_map.hpp is between the sensor and the wall
  Refused,        // reading not square to a wall, robot not settled, or jump over DISTANCE_RESET_MAX_JUMP
  NotSettled,     // [Reaper] contact_reset(): the robot was still moving / bouncing when the wait ran out
};
// [Reaper] Contact reset: snap odometry to a known contact pose (field_map.hpp) while the robot is pressed
// against that element. Call it after pushing in, e.g. with the aligner on a goal or at a match loader:
//   drive(10_in, 60);
//   localization::contact_reset(field_map::GOAL_1);
// The hit makes the robot, and a sprung tracking wheel, bounce. So it first waits (up to settle_ms) for the
// drive to stop and the IMU to go quiet, then resets. Any drift or bounced counts before that are wiped out.
// Doesn't need distance sensors. False means refused; last_reset_result() says why (NotSettled, or Refused
// when odometry was further than contact.max_jump / max_turn from the contact).
bool contact_reset(const Contact& contact, std::uint32_t settle_ms = 500);

ResetResult last_reset_result();
const char* reset_result_name(ResetResult result);

}  // namespace localization

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
namespace localization {

// Field map geometry, no VEX calls: does a sensor beam pass a goal or barrier before the wall?
inline bool field_map_valid(const FieldMap& map) {
  if (!std::isfinite(map.margin) || map.margin < 0 || map.margin > 24)
    return false;
  for (const auto& c : map.circles)
    if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.r) || c.r < 0)
      return false;
  for (const auto& s : map.segments)
    if (!std::isfinite(s.x1) || !std::isfinite(s.y1) || !std::isfinite(s.x2) || !std::isfinite(s.y2))
      return false;
  return true;
}

namespace detail {
// Shortest distance between segments P0-P1 and Q0-Q1 (Ericson, "Real-Time Collision Detection" 5.1.9).
inline double segment_distance(double p0x, double p0y, double p1x, double p1y, double q0x, double q0y, double q1x,
                               double q1y) {
  const double d1x = p1x - p0x, d1y = p1y - p0y, d2x = q1x - q0x, d2y = q1y - q0y;
  const double rx = p0x - q0x, ry = p0y - q0y;
  const double a = d1x * d1x + d1y * d1y, e = d2x * d2x + d2y * d2y, f = d2x * rx + d2y * ry;
  constexpr double eps = 1e-12;
  double s = 0, t = 0;
  if (a <= eps && e <= eps) {
    s = t = 0;
  } else if (a <= eps) {
    s = 0;
    t = std::clamp(f / e, 0.0, 1.0);
  } else {
    const double c = d1x * rx + d1y * ry;
    if (e <= eps) {
      t = 0;
      s = std::clamp(-c / a, 0.0, 1.0);
    } else {
      const double b = d1x * d2x + d1y * d2y, denom = a * e - b * b;
      s = denom > eps ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = std::clamp(-c / a, 0.0, 1.0);
      } else if (t > 1) {
        t = 1;
        s = std::clamp((b - c) / a, 0.0, 1.0);
      }
    }
  }
  const double dx = (p0x + d1x * s) - (q0x + d2x * t), dy = (p0y + d1y * s) - (q0y + d2y * t);
  return std::hypot(dx, dy);
}
}  // namespace detail

// True if the beam of a sensor mounted at (mount_x, mount_y) on the robot, facing mount_angle (0 = front,
// 90 = right), passes within an obstacle's radius + map.margin before it reaches the field wall.
inline bool beam_blocked(const FieldMap& map, double field_half_size, double robot_x, double robot_y,
                         double heading_deg, double mount_x, double mount_y, double mount_angle) {
  if (map.circles.empty() && map.segments.empty())
    return false;
  constexpr double PI = 3.141592653589793;
  const double h = heading_deg * PI / 180.0;
  // Sensor position on the field (robot frame +x right, +y forward, rotated clockwise by the heading).
  const double sx = robot_x + mount_x * std::cos(h) + mount_y * std::sin(h);
  const double sy = robot_y - mount_x * std::sin(h) + mount_y * std::cos(h);
  const double b = (heading_deg + mount_angle) * PI / 180.0;
  const double bx = std::sin(b), by = std::cos(b);

  // Beam length to the nearest wall.
  const double tx = std::fabs(bx) > 1e-9 ? ((bx > 0 ? field_half_size : -field_half_size) - sx) / bx : 1e9;
  const double ty = std::fabs(by) > 1e-9 ? ((by > 0 ? field_half_size : -field_half_size) - sy) / by : 1e9;
  const double length = std::max(0.0, std::min(tx, ty));
  const double ex = sx + bx * length, ey = sy + by * length;

  for (const auto& c : map.circles)
    if (detail::segment_distance(sx, sy, ex, ey, c.x, c.y, c.x, c.y) <= c.r + map.margin)
      return true;
  for (const auto& s : map.segments)
    if (detail::segment_distance(sx, sy, ex, ey, s.x1, s.y1, s.x2, s.y2) <= map.margin)
      return true;
  return false;
}

// The filter wrapper, no VEX calls. localization.cpp runs it in a task.
inline bool valid_config(const Config& c) {
  if (c.particles < 1 || c.particles > 1000 || !std::isfinite(c.field_half_size) || c.field_half_size <= 0 ||
      !std::isfinite(c.max_range) || c.max_range < 1.5 || c.max_range > 2000.0 / 25.4 ||
      !std::isfinite(c.max_angle) || c.max_angle < 0 || c.max_angle > 45 || !std::isfinite(c.corner_margin) ||
      c.corner_margin < 0 || c.corner_margin >= c.field_half_size || !std::isfinite(c.reset_max_jump) ||
      c.reset_max_jump < 0 || c.sensor_delay_ms > 150 || c.min_confidence < 0 || c.min_confidence > 63 ||
      !field_map_valid(c.field_map))
    return false;
  for (unsigned i = 0; i < 4; ++i) {
    const auto& m = c.sensors[i];
    if (m.port < 0 || m.port > 21 || !std::isfinite(m.x) || !std::isfinite(m.y) || !std::isfinite(m.angle) ||
        !std::isfinite(m.scale) || m.scale <= 0)
      return false;
    for (unsigned j = 0; j < i; ++j)
      if (m.port && m.port == c.sensors[j].port)
        return false;
  }
  return true;
}
// One engine per robot. Caller serializes access; no sensor or RTOS calls in this class.
class Engine {
 public:
  explicit Engine(const Config& config) : config_(config) {}
  Diagnostics diagnostics() const { return diag_; }
  // [Reaper] A wheel slip of `inches`: widen the particle cloud so the next readings count for more than
  // odometry, and report the position as unconfirmed until a reading is accepted.
  void doubt(double inches) {
    if (!initialized_ || !(inches > 0)) return;
    filter_.blur(std::min(inches, 12.0));
    diag_.slip_unresolved = true;
  }
  void reset(const Sample& s) {
    filter_.start(config_.particles, s.pose.x, s.pose.y, 1.0);
    previous_ = s;
    history_.fill(s);
    history_count_ = 1;
    head_ = 0;
    last_reading_.fill(-1);
    moved_ = 0;
    motion_dx_ = motion_dy_ = heading_delta_ = 0;
    filter_ms_ = s.ms;
    stationary_ms_ = s.ms;
    have_measurement_ = false;
    diag_ = {};
    diag_.estimate = s.pose;
    diag_.ready = s.ready;
    initialized_ = true;
  }
  Correction update(const Sample& s, const std::array<double, 4>& distances) {
    if (!s.ready || !finite(s)) {
      initialized_ = false;
      diag_.ready = false;
      return {};
    }
    if (!initialized_ || s.epoch != previous_.epoch) {
      reset(s);
      return {};
    }
    const auto dt = s.ms - previous_.ms;
    if (dt == 0)
      return {};
    if (dt > 150) {
      reset(s);
      return {};
    }  // stale history after a paused task
    const double dh = std::remainder(s.pose.theta - previous_.pose.theta, 360.0);
    const double dx = s.motion_x - previous_.motion_x, dy = s.motion_y - previous_.motion_y;
    diag_.speed_ips = std::hypot(dx, dy) * 1000 / dt;
    diag_.turn_dps = std::abs(dh) * 1000 / dt;
    if (diag_.speed_ips > 2 || diag_.turn_dps > 10)
      stationary_ms_ = s.ms;
    motion_dx_ += dx;
    motion_dy_ += dy;
    heading_delta_ += dh;
    moved_ += std::hypot(dx, dy) + std::abs(dh) * 0.05;
    previous_ = s;
    head_ = (head_ + 1) % history_.size();
    history_[head_] = s;
    history_count_ = std::min(history_count_ + 1, history_.size());
    if (s.ms - filter_ms_ < 30)
      return {};
    filter_ms_ = s.ms;
    filter_.move(motion_dx_, motion_dy_, heading_delta_);
    motion_dx_ = motion_dy_ = heading_delta_ = 0;
    const Sample* then = nullptr;
    for (std::size_t i = 0; i < history_count_; ++i) {
      const auto& h = history_[(head_ + history_.size() - i) % history_.size()];
      if (s.ms - h.ms >= config_.sensor_delay_ms) {
        then = &h;
        break;
      }
    }
    diag_.accepted = 0;
    diag_.blocked = 0;
    if (then) {
      const double sx = s.motion_x - then->motion_x, sy = s.motion_y - then->motion_y;
      reaper::ParticleFilter::Reading readings[4];
      int count = 0;
      for (unsigned i = 0; i < 4; ++i) {
        const auto& m = config_.sensors[i];
        const double d = distances[i] * m.scale;
        const bool repeat = d == last_reading_[i];
        last_reading_[i] = d;
        if (!m.port || repeat || !distance_valid(d))
          continue;
        // A mapped field element between the sensor and the wall: the sensor sees it, not the wall.
        if (beam_blocked(config_.field_map, config_.field_half_size, s.pose.x - sx, s.pose.y - sy,
                         then->pose.theta, m.x, m.y, m.angle)) {
          ++diag_.blocked;
          continue;
        }
        if (reaper::walls::fix(s.pose.x - sx, s.pose.y - sy, then->pose.theta, m.x, m.y, m.angle, d,
                               config_.field_half_size, config_.max_angle, config_.corner_margin)
                .axis == reaper::walls::Axis::None)
          continue;
        readings[count++] = {m.x, m.y, m.angle, d};
      }
      if (count && moved_ > 0.25 && diag_.turn_dps < 200) {
        if (filter_.weigh(then->pose.theta, readings, count, config_.field_half_size, diag_.speed_ips * 0.01,
                          sx, sy)) {
          diag_.accepted = count;
          diag_.slip_unresolved = false;
          have_measurement_ = true;
          measurement_ms_ = s.ms;
        }
        moved_ = 0;
      }
    }
    const auto e = filter_.estimate();
    diag_.estimate.x = e.x;
    diag_.estimate.y = e.y;
    diag_.spread_x = e.spread_x;
    diag_.spread_y = e.spread_y;
    diag_.estimate.theta = s.pose.theta;
    diag_.gap = std::hypot(diag_.estimate.x - s.pose.x, diag_.estimate.y - s.pose.y);
    if (!have_measurement_ || s.ms - measurement_ms_ > 300)
      return {};
    return {nudge(s.pose.x, e.x, e.spread_x), nudge(s.pose.y, e.y, e.spread_y), true};
  }
  // True if a mapped field element is between `sensor` and the wall it faces, at pose `s`.
  bool sensor_blocked(const Sample& s, Sensor sensor) const {
    const unsigned i = static_cast<unsigned>(sensor);
    if (i >= 4)
      return false;
    const auto& m = config_.sensors[i];
    return beam_blocked(config_.field_map, config_.field_half_size, s.pose.x, s.pose.y, s.pose.theta, m.x, m.y,
                        m.angle);
  }
  // Explicit DSR is only allowed after a stationary sensor-delay window.
  Correction distance_reset(const Sample& s, Sensor sensor, double raw_inches) const {
    unsigned i = static_cast<unsigned>(sensor);
    if (i >= 4 || !initialized_ || !s.ready || !finite(s) || s.epoch != previous_.epoch ||
        s.ms - previous_.ms > 30 || s.ms - stationary_ms_ < config_.sensor_delay_ms + 30 ||
        std::hypot(s.motion_x - previous_.motion_x, s.motion_y - previous_.motion_y) > 0.02 ||
        std::abs(std::remainder(s.pose.theta - previous_.pose.theta, 360.0)) > 0.1 || diag_.speed_ips > 2 ||
        diag_.turn_dps > 10)
      return {};
    const auto& m = config_.sensors[i];
    const double d = raw_inches * m.scale;
    if (!m.port || !distance_valid(d))
      return {};
    using reaper::walls::Axis;
    const auto f = reaper::walls::fix(s.pose.x, s.pose.y, s.pose.theta, m.x, m.y, m.angle, d,
                                      config_.field_half_size, config_.max_angle, config_.corner_margin);
    const double delta = f.value - (f.axis == Axis::X ? s.pose.x : s.pose.y);
    if (f.axis == Axis::None || !std::isfinite(f.value) || std::abs(f.value) >= config_.field_half_size ||
        (config_.reset_max_jump > 0 && std::abs(delta) > config_.reset_max_jump))
      return {};
    return {f.axis == Axis::X ? delta : 0, f.axis == Axis::Y ? delta : 0, true};
  }

 private:
  static bool finite(const Sample& s) {
    return std::isfinite(s.pose.x) && std::isfinite(s.pose.y) && std::isfinite(s.pose.theta) &&
           std::isfinite(s.motion_x) && std::isfinite(s.motion_y);
  }
  bool distance_valid(double d) const { return std::isfinite(d) && d >= 1.5 && d <= config_.max_range; }
  // How far to move one axis toward the filter's estimate this update: only when the filter is sure of that
  // axis (spread under 2 in) and agrees to within a foot, and never more than 0.15 in, so moves never jump.
  static double nudge(double now, double estimate, double spread) {
    const double gap = estimate - now;
    if (spread > 2.0 || std::abs(gap) < 0.02 || std::abs(gap) > 12.0) return 0;
    return std::clamp(gap * 0.15, -0.15, 0.15);
  }
  reaper::ParticleFilter filter_;
  Config config_;
  Diagnostics diag_;
  Sample previous_;
  std::array<Sample, 20> history_{};
  std::size_t head_ = 0, history_count_ = 0;
  std::array<double, 4> last_reading_{};
  double moved_ = 0, motion_dx_ = 0, motion_dy_ = 0, heading_delta_ = 0;
  std::uint32_t filter_ms_ = 0, stationary_ms_ = 0;
  bool initialized_ = false, have_measurement_ = false;
  std::uint32_t measurement_ms_ = 0;
};

}  // namespace localization
