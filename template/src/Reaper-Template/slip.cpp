// [Reaper] Slip detection task. See slip.hpp.

#include "Reaper-Template/slip.hpp"

#include <atomic>
#include <cmath>
#include <cstdio>

#include "main.h"
#include "Reaper-Template/lock.hpp"
#include "Reaper-Template/slip_settings.hpp"

namespace slip {
namespace {
namespace st = settings;

ez::Drive* drive = nullptr;
pros::task_t worker = nullptr;
ez::Lock<pros::Mutex> mutex;
Event last_event;
std::atomic<unsigned> events{0};
std::atomic<std::uint32_t> last_ms{0};
double unaccounted = 0;  // under mutex

// Motor encoder counts per inch of wheel travel. EZ reads the drive motors in counts, 50 per rev at 3600 rpm
// before gearing, so with the effective wheel RPM: counts per wheel rev = 50 * 3600 / rpm.
double counts_per_inch() {
  return (50.0 * 3600.0 / RobotHardware::DRIVE_WHEEL_RPM) / (RobotHardware::DRIVE_WHEEL_DIAMETER * M_PI);
}

bool side_average(std::vector<pros::Motor>& motors, double& out) {
  double sum = 0;
  int n = 0;
  for (auto& m : motors) {
    const double p = m.get_position();
    if (!std::isfinite(p) || p == PROS_ERR_F) continue;
    sum += p;
    ++n;
  }
  if (!n) return false;
  out = sum / n / counts_per_inch();
  return true;
}

bool route_running() {
  return pros::competition::is_autonomous() || ez::as::auton_selector.running();
}

const char* side_name(Side side) {
  return side == Side::Left ? "left " : side == Side::Right ? "right " : "";
}

void run(void*) {
  Detector detector;
  const Limits lim{st::WINDOW_MS, st::MIN_IN, st::RATIO, st::STRAIGHT_DEG, st::TURN_RATIO, st::TURN_MIN_DEG};
  std::uint32_t last_print = 0;
  while (true) {
    Input in;
    in.ms = pros::millis();
    if (wheel_travel(in.motor_left, in.motor_right)) {
      if (auto* t = drive->odom_tracker_left) {
        in.tracker_left = true;
        in.track_left = t->get();
      }
      if (auto* t = drive->odom_tracker_right) {
        in.tracker_right = true;
        in.track_right = t->get();
      }
      in.imu_deg = drive->drive_imu_get();
      in.width = drive->drive_width_get();
      const Event e = detector.update(in, lim);
      if (e.kind != Kind::None) {
        {
          ez::KillSafeGuard<pros::Mutex> guard(mutex);
          last_event = e;
          unaccounted += e.inches;  // handed to localization, which widens its uncertainty by this much
        }
        events.fetch_add(1);
        last_ms.store(e.ms | 1u);  // never 0, so slipping() can tell "never" from "at 0 ms"
        if (st::PRINT && route_running() && e.ms - last_print > 250) {
          last_print = e.ms;
          if (e.kind == Kind::TurnSlip)
            printf("[Slip] t=%.2fs turn: wheels turned the robot %.1f in further than the IMU saw\n", e.ms / 1000.0,
                   e.inches);
          else if (e.kind == Kind::WheelSpin)
            printf("[Slip] t=%.2fs %swheels spun %.1f in more than the robot moved\n", e.ms / 1000.0,
                   side_name(e.side), e.inches);
          else
            printf("[Slip] t=%.2fs pushed: robot moved %.1f in more than the %swheels turned\n", e.ms / 1000.0,
                   e.inches, side_name(e.side));
        }
      }
    } else {
      detector.reset();
    }
    pros::delay(20);
  }
}
}  // namespace

bool wheel_travel(double& left, double& right) {
  if (!drive) return false;
  return side_average(drive->left_motors, left) && side_average(drive->right_motors, right);
}

bool start(ez::Drive& chassis) {
  if (worker) return true;
  if (!st::ENABLED) return false;
  drive = &chassis;
  // Nothing to compare the motors against: no tracking wheel and no drive width.
  if (!chassis.odom_tracker_left && !chassis.odom_tracker_right && chassis.drive_width_get() <= 0) return false;
  worker = pros::c::task_create(run, nullptr, TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "Reaper Slip");
  return worker != nullptr;
}

bool available() { return worker != nullptr; }

bool slipping() {
  const std::uint32_t at = last_ms.load();
  return at != 0 && pros::millis() - at < st::HOLD_MS;
}

Event last() {
  ez::KillSafeGuard<pros::Mutex> guard(mutex);
  return last_event;
}

unsigned count() { return events.load(); }
void count_reset() { events.store(0); }

double take_unaccounted() {
  ez::KillSafeGuard<pros::Mutex> guard(mutex);
  const double out = unaccounted;
  unaccounted = 0;
  return out;
}

const char* kind_name(Kind kind) {
  switch (kind) {
    case Kind::WheelSpin: return "wheel spin";
    case Kind::Pushed: return "pushed";
    case Kind::TurnSlip: return "turn slip";
    default: return "none";
  }
}

}  // namespace slip
