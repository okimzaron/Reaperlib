#pragma once

// [Reaper] Slip detection maths with no VEX calls. See slip.hpp.
#include <cmath>
#include <cstdint>
#include <algorithm>

namespace slip {

enum class Kind {
  None,
  WheelSpin,  // the drive wheels turned further than the robot moved (spinning, scrubbing, pushing a wall)
  Pushed,     // the robot moved further than the drive wheels turned (shoved, or sliding with the wheels held)
  TurnSlip,   // in a turn, the wheels turned the robot further than the IMU measured
};
enum class Side { Left, Right, Both };

struct Event {
  Kind kind = Kind::None;
  Side side = Side::Both;
  double inches = 0;  // how much the two measurements disagreed
  std::uint32_t ms = 0;
};

struct Input {
  double motor_left = 0, motor_right = 0;      // drive wheel travel from the motor encoders, inches
  bool tracker_left = false, tracker_right = false;
  double track_left = 0, track_right = 0;      // parallel tracking wheel travel, inches
  double imu_deg = 0;                          // heading, degrees clockwise
  double width = 0;                            // drive width (wheel centre to wheel centre), 0 = unknown
  std::uint32_t ms = 0;
};

struct Limits {
  unsigned window_ms = 100;
  double min_in = 0.4, ratio = 0.25, straight_deg = 2.0;
  double turn_ratio = 1.3, turn_min_deg = 4.0;
};

class Detector {
 public:
  // Call often (every 10-20 ms). Returns an event once per window when one side disagrees.
  Event update(const Input& in, const Limits& lim) {
    if (!have_) {
      start_ = in;
      have_ = true;
      return {};
    }
    if (in.ms - start_.ms < lim.window_ms) return {};
    const Input from = start_;
    start_ = in;
    if (in.ms - from.ms > lim.window_ms * 3) return {};  // the task was paused: this window means nothing

    // A sensor reset (drive_sensor_reset(), a new odom pose) jumps the readings: faster than any robot drives.
    const double jump = lim.window_ms * 0.15;  // 150 in/s
    if (std::fabs(in.motor_left - from.motor_left) > jump || std::fabs(in.motor_right - from.motor_right) > jump ||
        std::fabs(in.track_left - from.track_left) > jump || std::fabs(in.track_right - from.track_right) > jump)
      return {};
    const double turned = std::remainder(in.imu_deg - from.imu_deg, 360.0);
    Event best;
    best.ms = in.ms;

    // Drive wheels against the tracking wheel on the same side, while driving fairly straight.
    if (std::fabs(turned) < lim.straight_deg) {
      auto side_check = [&](bool has, double m0, double m1, double t0, double t1, Side side) {
        if (!has) return;
        const double motor = m1 - m0, track = t1 - t0;
        const double diff = motor - track;
        const double moved = std::max(std::fabs(motor), std::fabs(track));
        if (std::fabs(diff) <= lim.min_in || std::fabs(diff) <= lim.ratio * moved) return;
        if (std::fabs(diff) <= best.inches) return;
        // Wheels ran further than the tracking wheel = spin; the tracking wheel ran further = pushed.
        best.kind = std::fabs(motor) > std::fabs(track) ? Kind::WheelSpin : Kind::Pushed;
        best.side = side;
        best.inches = std::fabs(diff);
      };
      side_check(in.tracker_left, from.motor_left, in.motor_left, from.track_left, in.track_left, Side::Left);
      side_check(in.tracker_right, from.motor_right, in.motor_right, from.track_right, in.track_right, Side::Right);
    }

    // Wheel-measured turn against the IMU.
    if (best.kind == Kind::None && in.width > 0) {
      constexpr double PI = 3.141592653589793;
      const double dl = in.motor_left - from.motor_left, dr = in.motor_right - from.motor_right;
      const double wheel_turn = (dl - dr) / in.width * 180.0 / PI;  // clockwise positive, like the IMU
      const double excess = std::fabs(wheel_turn) - std::fabs(turned) * lim.turn_ratio;
      if (std::fabs(wheel_turn) > lim.turn_min_deg && excess > lim.turn_min_deg) {
        best.kind = Kind::TurnSlip;
        best.side = Side::Both;
        best.inches = excess * PI / 180.0 * in.width / 2.0;  // extra travel at each wheel
      }
    }
    return best;
  }
  void reset() { have_ = false; }

 private:
  Input start_;
  bool have_ = false;
};

}  // namespace slip
