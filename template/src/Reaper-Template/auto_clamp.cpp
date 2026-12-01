// [Reaper] Auto clamp.

#include "Reaper-Template/auto_clamp.hpp"
#include "Reaper-Template/controller_ui.hpp"
#include "Reaper-Template/lift.hpp"
#include "robot_controls.hpp"
#include "robot_hardware.hpp"
#include "pros/distance.h"
#include <atomic>
#include <cstdio>

namespace auto_clamp {
namespace {
namespace S = settings;
constexpr int SIGN = S::CLOSE_IS_FORWARD ? 1 : -1;

Limits limits() {
  Limits l;
  l.close_sign = SIGN;
  l.detect_mm = S::DETECT_MM;
  l.detect_ms = S::DETECT_MS;
  l.clear_mm = S::CLEAR_MM;
  l.clear_ms = S::CLEAR_MS;
  l.close_power = S::CLOSE_POWER;
  l.hold_power = S::HOLD_POWER;
  l.close_max_ms = S::CLOSE_MAX_MS;
  l.stall_rpm = S::STALL_RPM;
  if (RobotHardware::CLAW_PORT == 0) {  // piston-only claw: no stall to wait for, it is closed the moment it fires
    l.close_max_ms = 0;
    l.close_power = 1;
    l.hold_power = 1;
  }
  return l;
}

// Only the driver loop touches the clamp itself; other tasks read the copies below.
Clamp clamp(limits());
bool started = false;
std::atomic<bool> on{S::ENABLED};
std::atomic<State> shown{State::Off};
}  // namespace

bool available() { return S::ENABLED && RobotHardware::CLAW_DISTANCE_PORT != 0; }
bool enabled() { return available() && on.load(); }
State state() { return shown.load(); }

double distance_mm() {
  const int port = RobotHardware::CLAW_DISTANCE_PORT;
  if (port < 1 || port > 21) return -1;
  const auto mm = pros::c::distance_get(port);
  if (mm == PROS_ERR || mm <= 0 || mm > 2000) return -1;  // 9999 = nothing in range
  return static_cast<double>(mm);
}

const char* state_name(State s) {
  switch (s) {
    case State::Armed: return "ready";
    case State::Closing: return "closing";
    case State::Holding: return "holding";
    case State::WaitClear: return "released";
    default: return "off";
  }
}

void toggle() {
  if (!available()) return;
  const bool now_on = !on.load();
  on.store(now_on);
  controller_ui::override_set("AUTO CLAMP", now_on ? "ON" : "OFF", "", 1000);
  controller_ui::rumble(now_on ? "." : "..");
}

namespace {
int power_for(bool forward_held, bool reverse_held) {
  using C = RobotControls;
  const bool want = enabled();
  if (!started || want != (clamp.state() != State::Off)) {
    clamp.enable(want);
    started = true;
  }
  if (!want) {  // exactly the old button behaviour
    shown.store(State::Off);
    return reverse_held ? -C::CLAW_REVERSE_POWER : forward_held ? C::CLAW_FORWARD_POWER : 0;
  }

  Input in;
  in.now = pros::millis();
  in.distance_mm = distance_mm();
  in.claw_rpm = RobotHardware::CLAW_PORT ? claw.get_actual_velocity() : 0;
  // The driver buttons keep their own powers; reverse wins if both are held, as before.
  in.open_held = S::CLOSE_IS_FORWARD ? reverse_held : forward_held;
  in.close_held = !in.open_held && (S::CLOSE_IS_FORWARD ? forward_held : reverse_held);
  in.close_power = S::CLOSE_IS_FORWARD ? C::CLAW_FORWARD_POWER : C::CLAW_REVERSE_POWER;
  in.open_power = S::CLOSE_IS_FORWARD ? C::CLAW_REVERSE_POWER : C::CLAW_FORWARD_POWER;

  const State before = clamp.state();
  const int power = clamp.update(in);
  const State after = clamp.state();
  shown.store(after);

  if (clamp.just_grabbed()) {
    if (S::RUMBLE_ON_GRAB) controller_ui::rumble(".");
    if (S::PRINT) printf("[Clamp] grabbed (%.0f mm)\n", in.distance_mm);
  } else if (S::PRINT && before != after && after == State::WaitClear && before == State::Holding) {
    printf("[Clamp] released\n");
  }
  return power;
}
}  // namespace

void driver_update(bool forward_held, bool reverse_held, bool toggle_pressed) {
  // The piston toggle is one loop of the open or the close button, picked from where the claw is now.
  if (toggle_pressed && robot.claw_piston) {
    const bool open = robot.claw_piston->get();  // closed now -> open it
    const bool forward = S::CLOSE_IS_FORWARD ? !open : open;
    forward_held = forward_held || forward;
    reverse_held = reverse_held || !forward;
  }
  const int power = power_for(forward_held, reverse_held);
  if (RobotHardware::CLAW_PORT != 0) lift::claw_driver_update(power);
  // A piston keeps its last state: + (towards close) closes, - opens, 0 leaves it where it is.
  if (robot.claw_piston && power != 0) {
    const bool close = power * SIGN > 0;
    if (robot.claw_piston->get() != close) robot.claw_piston->set(close);
  }
}

}  // namespace auto_clamp
