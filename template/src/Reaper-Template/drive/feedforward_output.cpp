// [Reaper] Feedforward and battery compensation for autonomous PID motions. See drive_feedforward_set() and
// drive_battery_compensation_set() in drive.hpp, and feedforward.hpp for measuring the numbers.

#include <cmath>

#include "Reaper-Template/drive/drive.hpp"
#include "Reaper-Template/lock.hpp"
#include "pros/misc.h"

using namespace ez;

namespace {
// Below this output the PID isn't really asking to move (it is holding or settling), so no kS is added.
constexpr double KS_MIN_OUTPUT = 1.0;
// Battery compensation never raises the output by more than this factor.
constexpr double MAX_BATTERY_BOOST = 1.25;
}  // namespace

void Drive::drive_feedforward_set(double ks_drive, double ks_turn) {
  ez::KillSafeGuard<pros::RecursiveMutex> lock(drive_mutex);
  ff_ks_drive = std::isfinite(ks_drive) ? std::fmax(0.0, std::fmin(ks_drive, 60.0)) : 0.0;
  ff_ks_turn = std::isfinite(ks_turn) ? std::fmax(0.0, std::fmin(ks_turn, 60.0)) : 0.0;
}
double Drive::drive_feedforward_drive_get() { return ff_ks_drive; }
double Drive::drive_feedforward_turn_get() { return ff_ks_turn; }

void Drive::drive_battery_compensation_set(bool on, double nominal_volts) {
  ez::KillSafeGuard<pros::RecursiveMutex> lock(drive_mutex);
  ff_battery_on = on;
  ff_nominal_volts = std::isfinite(nominal_volts) && nominal_volts > 6.0 && nominal_volts < 14.0 ? nominal_volts : 12.0;
}
bool Drive::drive_battery_compensation_get() { return ff_battery_on; }

void Drive::auton_drive_set(double left, double right, bool ks_left, bool ks_right) {
  // Off (the default): exactly what EZ-Template did, private_drive_set() with the same int conversion.
  const bool turning = mode == TURN || mode == TURN_TO_POINT || mode == SWING;
  const double ks = turning ? ff_ks_turn : ff_ks_drive;
  if (ks <= 0.0 && !ff_battery_on) {
    private_drive_set(left, right);
    return;
  }

  // kS: add the power that gets the drive moving, but never above the motion's speed limit, so cruising
  // speed is unchanged and only the slow parts (start, final approach) get the help.
  const double cap = max_speed > 0 ? max_speed : 127.0;
  auto add_ks = [&](double out, bool on) {
    if (!on || ks <= 0.0 || !std::isfinite(out) || std::fabs(out) < KS_MIN_OUTPUT) return out;
    const double magnitude = std::fabs(out);
    return std::copysign(std::fmin(magnitude + ks, std::fmax(magnitude, cap)), out);
  };
  left = add_ks(left, ks_left);
  right = add_ks(right, ks_right);

  // Battery: smoothed (about 1 s) so the dip under load doesn't feed back into the output.
  if (ff_battery_on) {
    const double volts = pros::c::battery_get_voltage() / 1000.0;
    if (std::isfinite(volts) && volts > 5.0) {
      ff_battery_volts = ff_battery_volts <= 0.0 ? volts : ff_battery_volts + (volts - ff_battery_volts) * 0.01;
    }
    if (ff_battery_volts > 5.0 && ff_battery_volts < ff_nominal_volts) {
      const double boost = std::fmin(ff_nominal_volts / ff_battery_volts, MAX_BATTERY_BOOST);
      left *= boost;
      right *= boost;
    }
  }

  // Keep the left/right ratio if anything went past full power.
  const double faster = std::fmax(std::fabs(left), std::fabs(right));
  if (faster > 127.0) {
    left *= 127.0 / faster;
    right *= 127.0 / faster;
  }
  private_drive_set(left, right);
}
