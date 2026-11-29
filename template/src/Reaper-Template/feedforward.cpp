// [Reaper] Feedforward measurement routine. See feedforward.hpp.
//
// The drive is put in DISABLE mode and the motors are driven directly with move_voltage(), so the PID task and
// the feedforward it would add stay out of the measurement. A cancelled test auton deletes this task;
// main.cpp's test_auton_release_robot() then stops the drive and puts the brake mode back.

#include "Reaper-Template/feedforward.hpp"

#include <array>
#include <cmath>
#include <cstdio>

#include "autotune_screen.hpp"
#include "main.h"
#include "pros/misc.h"

namespace feedforward {
namespace {

void power_set(double left, double right) {
  for (auto& m : chassis.left_motors) m.move_voltage(left * (12000.0 / 127.0));
  for (auto& m : chassis.right_motors) m.move_voltage(right * (12000.0 / 127.0));
}

void stop_and_settle(std::uint32_t ms) {
  power_set(0, 0);
  pros::delay(ms);
}

void say(const char* title, const char* status, const char* line2 = "") {
  autotune::screen::text(title, status, line2);
  controller_ui::override_set(title, status, line2, 0);
  printf("[FF] %s %s\n", title, status);
}

// Raises the power from 0 until the robot moves, and returns the power it took.
// sign_l / sign_r: +1/-1 per side (same = drive, opposite = turn). Motion is judged from the wheel
// encoders (drive) or the IMU (turn), as a speed held for 3 checks so backlash can't trigger it.
double ramp_until_moving(int sign_l, int sign_r) {
  const bool turn = sign_l != sign_r;
  constexpr double RAMP_PER_S = 20.0;  // power units per second
  constexpr int HISTORY = 6;           // 50 ms of 10 ms samples
  std::array<double, HISTORY> history{};
  int filled = 0, head = 0, moving = 0;
  double power = 0;
  while (power < 50) {
    power += RAMP_PER_S * 0.01;
    power_set(sign_l * power, sign_r * power);
    pros::delay(10);
    double value = 0;
    if (turn) {
      value = chassis.drive_imu_get();
    } else {
      double l = 0, r = 0;
      if (!slip::wheel_travel(l, r)) return -1;
      value = (sign_l * l + sign_r * r) / 2.0;
    }
    const double oldest = history[head];
    history[head] = value;
    head = (head + 1) % HISTORY;
    if (filled < HISTORY) {
      ++filled;
      continue;
    }
    const double speed = std::fabs(value - oldest) / 0.05;  // in/s or deg/s
    moving = speed > (turn ? 8.0 : 1.0) ? moving + 1 : 0;
    if (moving >= 3) {
      power_set(0, 0);
      return std::fmax(0.0, power - RAMP_PER_S * 0.05);  // take off the ~50 ms it took to notice
    }
  }
  power_set(0, 0);
  return -1;  // never moved
}

// Drives at `power` for 900 ms and returns the speed over the last 300 ms (in/s, positive).
double cruise_speed(double power) {
  double l0 = 0, r0 = 0, l1 = 0, r1 = 0;
  power_set(power, power);
  pros::delay(600);
  if (!slip::wheel_travel(l0, r0)) return -1;
  pros::delay(300);
  if (!slip::wheel_travel(l1, r1)) return -1;
  stop_and_settle(600);
  return std::fabs(((l1 - l0) + (r1 - r0)) / 2.0) / 0.3;
}

}  // namespace

Result measure(const Options& options) {
  Result result;
  if (pros::competition::is_connected()) {
    printf("[FF] Refused: unplug the field controller / competition switch and run it as a test auton.\n");
    return result;
  }
  double l = 0, r = 0;
  if (chassis.left_motors.empty() || chassis.right_motors.empty() || !slip::wheel_travel(l, r)) {
    printf("[FF] Refused: no drive motors could be read (check robot_hardware.hpp).\n");
    return result;
  }
  const double max_power = std::fmax(20.0, std::fmin(options.max_power, 110.0));

  autotune::screen::show();
  chassis.drive_mode_set(ez::DISABLE, true);
  const auto brake = chassis.drive_brake_get();
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);
  result.battery_volts = pros::c::battery_get_voltage() / 1000.0;
  result.battery_percent = static_cast<int>(pros::c::battery_get_capacity());
  vmp::wait_quiet(500);

  // 1. kS drive, forward then backward.
  say("FF: kS drive", "forward...");
  const double ks_fwd = ramp_until_moving(1, 1);
  stop_and_settle(500);
  say("FF: kS drive", "backward...");
  const double ks_back = ramp_until_moving(-1, -1);
  stop_and_settle(500);

  // 2. kS turn, both ways.
  say("FF: kS turn", "clockwise...");
  const double ks_cw = ramp_until_moving(1, -1);
  stop_and_settle(500);
  say("FF: kS turn", "counter-cw...");
  const double ks_ccw = ramp_until_moving(-1, 1);
  stop_and_settle(500);

  if (ks_fwd < 0 || ks_back < 0 || ks_cw < 0 || ks_ccw < 0) {
    chassis.drive_brake_set(brake);
    say("FF: failed", "never moved");
    printf("[FF] The robot didn't start moving below power 50. Check the drive motors and that it isn't blocked.\n");
    return result;
  }
  result.ks_drive = (ks_fwd + ks_back) / 2.0;
  result.ks_turn = (ks_cw + ks_ccw) / 2.0;

  // 3. kV: forward and back at three powers, so the robot ends up near where it started.
  const double powers[3] = {0.4 * max_power, 0.7 * max_power, max_power};
  double speeds[3] = {};
  double num = 0, den = 0;
  for (int i = 0; i < 3; ++i) {
    char status[16];
    std::snprintf(status, sizeof(status), "power %.0f", powers[i]);
    say("FF: kV", status);
    const double fwd = cruise_speed(powers[i]);
    const double back = cruise_speed(-powers[i]);
    if (fwd < 0 || back < 0) continue;
    speeds[i] = (fwd + back) / 2.0;
    // Least squares through the origin: power - kS = kV * speed.
    num += (powers[i] - result.ks_drive) * speeds[i];
    den += speeds[i] * speeds[i];
  }
  chassis.drive_brake_set(brake);
  result.kv = den > 0 ? num / den : 0;
  result.ok = result.kv > 0;

  printf("\n[FF] Battery %.2f V (%d%%)\n", result.battery_volts, result.battery_percent);
  printf("[FF] kS drive: forward %.1f  backward %.1f  -> %.1f\n", ks_fwd, ks_back, result.ks_drive);
  printf("[FF] kS turn:  cw %.1f  ccw %.1f  -> %.1f\n", ks_cw, ks_ccw, result.ks_turn);
  printf("[FF] kV: %.3f power per in/s  (power %.0f -> %.1f in/s, %.0f -> %.1f, %.0f -> %.1f)\n", result.kv, powers[0],
         speeds[0], powers[1], speeds[1], powers[2], speeds[2]);
  printf("[FF] Run this again on a tired battery: if kV goes up by more than ~5%%, turn on\n"
         "[FF] chassis.drive_battery_compensation_set(true) in default_constants().\n");
  printf("[FF] Paste into default_constants() in src/autons.cpp:\n");
  printf("chassis.drive_feedforward_set(%.1f, %.1f);\n\n", result.ks_drive, result.ks_turn);

  char status[16], line2[16];
  std::snprintf(status, sizeof(status), "kS %.1f/%.1f", result.ks_drive, result.ks_turn);
  std::snprintf(line2, sizeof(line2), "kV %.3f", result.kv);
  autotune::screen::text("FF: done", status, line2);
  controller_ui::override_set("FF: done", status, line2, 0);
  return result;
}

}  // namespace feedforward
