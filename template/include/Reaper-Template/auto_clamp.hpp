#pragma once

// [Reaper] Auto clamp.
#include <cstdint>

// ============================================================================================================
// 1. SETTINGS (yours to edit)
// ============================================================================================================
namespace auto_clamp::settings {

// ========================== SETTINGS ==========================
constexpr bool ENABLED = true;        // false = claw buttons work exactly as before
constexpr bool CLOSE_IS_FORWARD = true;  // true: CLAW_FORWARD closes (motor or piston). false: CLAW_REVERSE closes

constexpr double DETECT_MM = 50;      // something closer than this is in the claw
constexpr unsigned DETECT_MS = 40;    // ... for this long (stops a passing object from triggering it)
constexpr double CLEAR_MM = 100;      // farther than this = the object has gone
constexpr unsigned CLEAR_MS = 300;    // ... for this long before it can grab again

// Motor claw only (a piston claw just fires):
constexpr int CLOSE_POWER = 127;      // 0-127, closing on the object
constexpr int HOLD_POWER = 15;        // 0-127, grip kept while holding. Higher grips harder but heats the motor
constexpr unsigned CLOSE_MAX_MS = 600;  // longest it closes at full power before switching to the grip
constexpr double STALL_RPM = 10;      // claw motor slower than this = it has closed on the object

constexpr bool RUMBLE_ON_GRAB = true; // one short rumble when it grabs by itself
constexpr bool PRINT = true;          // print grabs and releases to the terminal
// ======================== END SETTINGS ========================

static_assert(DETECT_MM > 0 && CLEAR_MM > DETECT_MM, "auto_clamp.hpp: CLEAR_MM must be above DETECT_MM.");
static_assert(CLOSE_POWER >= 0 && CLOSE_POWER <= 127 && HOLD_POWER >= 0 && HOLD_POWER <= 127,
              "auto_clamp.hpp: powers must be 0..127.");

}  // namespace auto_clamp::settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
namespace auto_clamp {

enum class State {
  Off,        // feature switched off or no sensor: the buttons drive the claw exactly as before
  Armed,      // claw open, watching for a pin / cup
  Closing,    // saw one: closing at full power until the claw stalls on it
  Holding,    // gripping with a small power until the driver opens
  WaitClear,  // driver opened: won't grab again until the object has left the sensor
};

/// Call once per driver loop with the claw buttons. Drives the motor claw (CLAW_PORT) and / or the
/// pneumatic claw (CLAW_PISTON_PORT). With no clamp sensor the buttons work the claw directly.
/// toggle_pressed (CLAW_TOGGLE, once per press) opens a closed piston claw and closes an open one.
void driver_update(bool forward_held, bool reverse_held, bool toggle_pressed = false);

/// Turns auto clamping on / off during driver control (AUTO_CLAMP_TOGGLE in robot_controls.hpp).
/// Turning it off while holding lets go of the grip power; the claw then stays where it is.
void toggle();
bool enabled();

/// True when a sensor port is set and ENABLED is on in the settings.
bool available();
State state();
const char* state_name(State state);
/// Live sensor reading in mm, or -1 with no sensor / nothing in range. Safe from any task.
double distance_mm();

}  // namespace auto_clamp

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
namespace auto_clamp {

struct Limits {
  int close_sign = 1;             // +1: closing is the CLAW_FORWARD direction, -1: CLAW_REVERSE
  double detect_mm = 50;          // closer than this = something is in the claw
  std::uint32_t detect_ms = 40;   // ... for this long
  double clear_mm = 100;          // farther than this (or nothing seen) = the object has gone
  std::uint32_t clear_ms = 300;   // ... for this long before it re-arms
  int close_power = 127;          // 0-127
  int hold_power = 15;            // 0-127, kept on while holding
  std::uint32_t close_min_ms = 150;  // stall is only judged after this (the motor needs time to start)
  std::uint32_t close_max_ms = 600;  // holding starts after this even with no stall seen
  double stall_rpm = 10;          // claw motor slower than this = closed on the object
  std::uint32_t stall_ms = 60;    // ... for this long
};

struct Input {
  std::uint32_t now = 0;
  double distance_mm = -1;  // < 0: no reading (nothing in range or sensor error)
  double claw_rpm = 0;
  bool close_held = false;  // the driver's close button (manual close)
  bool open_held = false;   // the driver's open button
  int close_power = 127;    // the driver buttons' powers from robot_controls.hpp
  int open_power = 127;
};

class Clamp {
 public:
  explicit Clamp(const Limits& limits = {}) : lim(limits) {}

  void enable(bool on) {
    state_ = on ? State::Armed : State::Off;
    near_since = far_since = stall_since = 0;
  }
  State state() const { return state_; }
  /// True for one update after the claw has closed on something by itself.
  bool just_grabbed() const { return grabbed; }

  /// Returns the signed claw power for this loop.
  int update(const Input& in) {
    grabbed = false;
    const bool near = in.distance_mm >= 0 && in.distance_mm <= lim.detect_mm;
    const bool far = in.distance_mm < 0 || in.distance_mm > lim.clear_mm;
    near_since = near ? (near_since ? near_since : in.now) : 0;
    far_since = far ? (far_since ? far_since : in.now) : 0;
    const bool seen = near && in.now - near_since >= lim.detect_ms;
    const int manual = in.open_held ? -lim.close_sign * in.open_power : in.close_held ? lim.close_sign * in.close_power : 0;

    if (state_ == State::Off) return manual;

    // Open always wins, from any state.
    if (in.open_held) {
      state_ = State::WaitClear;
      return manual;
    }

    switch (state_) {
      case State::Armed:
        if (in.close_held) {
          if (near) hold_after_manual = true;
          return manual;
        }
        if (hold_after_manual || seen) {
          // A manual close on an object becomes a hold when the button is let go; otherwise grab it.
          if (hold_after_manual) {
            hold_after_manual = false;
            state_ = near ? State::Holding : State::Armed;
            return state_ == State::Holding ? lim.close_sign * lim.hold_power : 0;
          }
          state_ = State::Closing;
          closing_since = in.now;
          stall_since = 0;
        } else {
          return 0;
        }
        [[fallthrough]];
      case State::Closing: {
        const std::uint32_t t = in.now - closing_since;
        const bool slow = t >= lim.close_min_ms && (in.claw_rpm < 0 ? -in.claw_rpm : in.claw_rpm) < lim.stall_rpm;
        stall_since = slow ? (stall_since ? stall_since : in.now) : 0;
        if (t >= lim.close_max_ms || (slow && in.now - stall_since >= lim.stall_ms)) {
          state_ = State::Holding;
          grabbed = true;
          return lim.close_sign * lim.hold_power;
        }
        return lim.close_sign * lim.close_power;
      }
      case State::Holding:
        // Pressing close while holding squeezes harder for as long as it is held.
        return in.close_held ? manual : lim.close_sign * lim.hold_power;
      case State::WaitClear:
        if (in.close_held) {
          if (near) hold_after_manual = true;
          return manual;
        }
        if (hold_after_manual) {
          hold_after_manual = false;
          if (near) {
            state_ = State::Holding;
            return lim.close_sign * lim.hold_power;
          }
        }
        if (far && in.now - far_since >= lim.clear_ms) state_ = State::Armed;
        return 0;
      default:
        return manual;
    }
  }

 private:
  Limits lim;
  State state_ = State::Off;
  std::uint32_t near_since = 0, far_since = 0, closing_since = 0, stall_since = 0;
  bool hold_after_manual = false;
  bool grabbed = false;
};

}  // namespace auto_clamp
