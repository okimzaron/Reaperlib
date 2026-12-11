#pragma once

// [Reaper] Roller: spin it by hand or by time, and (with an optical sensor) turn it to a colour. Guide: https://reaperlib.online/docs/#roller
#include <cmath>
#include <cstdint>

// ============================================================================================================
// 1. SETTINGS (yours to edit)
// ============================================================================================================
namespace roller {

// The optical sensor is optional. Without one, everything except the colour features works: driver buttons,
// spin(), spin_for(). The settings below only matter with a sensor.
// Hue windows are in degrees (0-360, red wraps around 0). Tune these on the real roller with the sensor at
// its mounted distance: watch the Home page / terminal readout while holding each colour in front of it.
struct Thresholds {
  double min_saturation = 0.35;  // Below this the colour is too washed out to trust (field tiles, metal).
  int min_proximity = 80;        // 0-255. Below this nothing is close enough to the sensor.
  double red_below = 20;         // Red is hue <= red_below ...
  double red_above = 340;        // ... or hue >= red_above.
  double yellow_min = 40, yellow_max = 75;
  double blue_min = 180, blue_max = 250;
};

}  // namespace roller

// Roller colour tuning: change the defaults above here, not in the struct. Ports, power and direction live in robot_hardware.hpp.
namespace roller::settings {

inline Thresholds thresholds() {
  Thresholds t;
  // Defaults are a starting point. Tune with the sensor mounted: the brain Home page and the terminal
  // show the live hue / saturation / proximity and the colour it decided on.
  // t.red_below = 20;  t.red_above = 340;
  // t.yellow_min = 40; t.yellow_max = 75;
  // t.blue_min = 180;  t.blue_max = 250;
  // t.min_saturation = 0.35;
  // t.min_proximity = 80;
  return t;
}

// How long a colour must be seen continuously before the roller believes it.
constexpr std::uint32_t CONFIRM_MS = 40;

// Optical sensor LED brightness, 0-100. A fixed light source makes readings repeatable.
constexpr int LED_PWM = 100;

// Default limit for roller::seek() when no timeout is given.
constexpr std::uint32_t DEFAULT_SEEK_TIMEOUT_MS = 2000;

}  // namespace roller::settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
namespace roller {

// What the optical sensor can report. Only Red and Blue are valid targets; Yellow is recognised so the
// roller knows it is NOT on a target colour and keeps turning past it.
enum class Color { None, Red, Yellow, Blue };

inline const char* color_name(Color color) {
  switch (color) {
    case Color::Red:
      return "RED";
    case Color::Yellow:
      return "YELLOW";
    case Color::Blue:
      return "BLUE";
    default:
      return "NONE";
  }
}

// Supplied by RobotHardware::configure_devices(). Port 0 disables that device.
struct Config {
  int motor_port;    // Signed: a negative port reverses the motor.
  int optical_port;  // 1..21, or 0 for none (seeking is then unavailable; spin() still works).
  int power;         // 1..127, speed used while seeking.
};

enum class Mode { Disabled, Idle, Manual, Seek, Maintain };
enum class Result { None, Running, Reached, TimedOut, Cancelled, Fault };

struct Status {
  Mode mode = Mode::Disabled;
  Result result = Result::None;   // Outcome of the most recent seek().
  Color seen = Color::None;       // Debounced colour the roller is acting on.
  Color raw = Color::None;        // This cycle's undebounced classification.
  double hue = NAN, saturation = NAN;
  int proximity = -1;
  bool sensor_ok = false;         // Optical sensor plugged in and returning valid data.
  bool on_target = false;         // seen == target_get().
  int power = 0;                  // Last power sent to the motor.
};

/// Starts the roller task. Called once by RobotHardware::configure_devices().
bool initialize(Config config);

/// Alliance colour to roll to. Only Red or Blue are accepted.
void target_set(Color color);
Color target_get();

/// Spin at a fixed power (-127..127) until told otherwise. 0 is the same as stop(). No sensor needed.
void spin(int power);

/// Spin at a power for a set time, then stop. Blocking; for timed autonomous routes. No sensor needed.
void spin_for(int power, std::uint32_t duration_ms);

/// Stop the motor (brake) and cancel any seek/maintain.
void stop();

/// Non-blocking: turn until the target colour is confirmed, then stop. Returns false if the roller or its
/// optical sensor is not configured. Check progress with status().result or block with wait().
bool seek(std::uint32_t timeout_ms = 0);  // 0 = settings::DEFAULT_SEEK_TIMEOUT_MS

/// Blocks until the current seek() finishes. True only if the target colour was reached.
bool wait(std::uint32_t timeout_ms = 3000);

/// seek() then wait(). Convenience for autonomous routes.
bool roll_to_target(std::uint32_t timeout_ms = 0);

/// Keep defending the target colour: turn whenever it is not in front of the sensor, stop when it is.
/// Runs until stop()/spin()/seek() replaces it.
bool maintain();

/// maintain() for a fixed time, then stop. Blocking; for autonomous routes.
void maintain_for(std::uint32_t duration_ms);

/// Driver helper, call every opcontrol loop with the three roller buttons. forward / reverse spin at `power`
/// while held (no sensor needed); to_color holds the alliance colour (needs the sensor). Releasing stops.
/// Only acts when the buttons change, so it never overrides spin() / seek() calls made elsewhere.
void driver_update(bool forward, bool reverse, bool to_color, int power);

/// Latest snapshot, safe from any task including the brain-screen UI.
Status status();

const char* mode_name(Mode mode);
const char* result_name(Result result);

}  // namespace roller

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
namespace roller {

// Pure colour logic: no PROS calls.
inline bool thresholds_valid(const Thresholds& t) {
  auto hue_ok = [](double h) { return std::isfinite(h) && h >= 0 && h <= 360; };
  return std::isfinite(t.min_saturation) && t.min_saturation >= 0 && t.min_saturation <= 1 &&
         t.min_proximity >= 0 && t.min_proximity <= 255 && hue_ok(t.red_below) && hue_ok(t.red_above) &&
         hue_ok(t.yellow_min) && hue_ok(t.yellow_max) && hue_ok(t.blue_min) && hue_ok(t.blue_max) &&
         t.yellow_min <= t.yellow_max && t.blue_min <= t.blue_max;
}

// Classifies one optical reading. Anything ambiguous is None, never a guess.
inline Color classify(double hue, double saturation, int proximity, const Thresholds& t) {
  if (!std::isfinite(hue) || hue < 0 || hue >= 360 || !std::isfinite(saturation) ||
      saturation < t.min_saturation || saturation > 1 || proximity < t.min_proximity || proximity > 255)
    return Color::None;
  if (hue <= t.red_below || hue >= t.red_above)
    return Color::Red;
  if (hue >= t.yellow_min && hue <= t.yellow_max)
    return Color::Yellow;
  if (hue >= t.blue_min && hue <= t.blue_max)
    return Color::Blue;
  return Color::None;
}

// Debounces the raw classification: a colour must be seen continuously for `confirm_ms` before it becomes
// the stable colour. This stops a single noisy reading from stopping (or restarting) the roller.
class ColorFilter {
 public:
  void reset() {
    stable_ = Color::None;
    candidate_ = Color::None;
    have_candidate_ = false;
  }

  Color update(Color raw, std::uint32_t now, std::uint32_t confirm_ms) {
    if (raw == stable_) {
      have_candidate_ = false;
      return stable_;
    }
    if (!have_candidate_ || raw != candidate_) {
      candidate_ = raw;
      candidate_since_ = now;
      have_candidate_ = true;
    }
    if (static_cast<std::uint32_t>(now - candidate_since_) >= confirm_ms) {
      stable_ = candidate_;
      have_candidate_ = false;
    }
    return stable_;
  }

  Color stable() const { return stable_; }

 private:
  Color stable_ = Color::None;
  Color candidate_ = Color::None;
  bool have_candidate_ = false;
  std::uint32_t candidate_since_ = 0;
};

}  // namespace roller
