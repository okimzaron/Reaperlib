#pragma once

// [Reaper] The one PID every Reaper move uses. Tune kP first, then kD, and only add kI if it stops short.

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
// No settings here: each move's gains live in autons.cpp (default_constants), so all tuning is in one place.

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
namespace reaper {

class PID {
 public:
  struct Gains {
    double kp = 0, ki = 0, kd = 0;
    double start_i = 0;  // kI only builds up once the error is smaller than this. 0 = always.
  };

  PID() = default;
  explicit PID(Gains gains) : gains_(gains) {}

  void gains_set(Gains gains) { gains_ = gains; }
  Gains gains() const { return gains_; }

  // Clears the remembered error and kI build-up. Call once at the start of every move.
  void reset();

  // One step: give it how far off you are, get back the power to send. Call once per 10 ms loop.
  double update(double error);

  double error() const { return error_; }

 private:
  Gains gains_{};
  double error_ = 0, last_error_ = 0, integral_ = 0;
  bool first_ = true;
};

}  // namespace reaper

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// power = kP * error + kI * (sum of errors) + kD * (change in error since last loop)
//
// - The change and the sum are counted per loop, not per second, so update() must run on the 10 ms loop.
// - kI stays off until the error is inside start_i, so it can't wind up during a long move.
// - The sum resets when the error crosses zero, so kI never pushes the robot past the target.
// - The first update after reset() has no change to measure, so kD sends nothing that loop (no kick).
// - Output isn't capped here: the move that owns this PID caps it at that move's speed.
