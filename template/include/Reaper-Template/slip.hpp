#pragma once

// [Reaper] Slip detection.
#include <algorithm>
#include <cmath>
#include <cstdint>

// ============================================================================================================
// 1. SETTINGS (yours to edit)
// ============================================================================================================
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

// ---- Wheels against the IMU in turns (needs DRIVE_TRACK_WIDTH in robot_hardware.hpp, wheel centre to wheel centre) --
// A turn slipped when the wheels say the robot turned more than TURN_RATIO times what the IMU measured, by at
// least TURN_MIN_DEG. Tank drives always scrub a little in turns; raise TURN_RATIO if normal turns get flagged.
inline constexpr double TURN_RATIO = 1.3;
inline constexpr double TURN_MIN_DEG = 4.0;

// How long slip::slipping() stays true after a slip.
inline constexpr unsigned HOLD_MS = 300;

}  // namespace slip::settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
namespace reaper {
class Drive;
}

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

// Starts the check. False when it is turned off or has nothing to compare against.
bool start(reaper::Drive& chassis);

// True when the check is running.
bool available();

// True if a slip happened in the last settings::HOLD_MS.
bool slipping();

// The most recent slip (kind None before the first one).
Event last();

// Slips since start, or since count_reset().
unsigned count();
void count_reset();

// Inches of slip not yet handed to localization; resets to 0. Localization calls this.
double take_unaccounted();

const char* kind_name(Kind kind);

// Drive wheel travel from the motor encoders, in inches (each side's motors averaged). Uses the wheel size and
// RPM from robot_hardware.hpp, so it is right with or without tracking wheels. False if no motor could be read.
bool wheel_travel(double& left, double& right);

}  // namespace slip

// ============================================================================================================
// 3. HOW IT WORKS: detector maths with no VEX calls, used by slip.cpp
// ============================================================================================================
namespace slip {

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
