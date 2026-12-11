// [Reaper] Slip detection task.

#include "Reaper-Template/slip.hpp"

#include <atomic>
#include <cmath>
#include <cstdio>

#include "main.h"
#include "reaper/lock.hpp"

namespace slip {
namespace {
namespace st = settings;

reaper::Drive* drive = nullptr;
pros::task_t worker = nullptr;
reaper::Lock<pros::Mutex> mutex;
Event last_event;
std::atomic<unsigned> events{0};
std::atomic<std::uint32_t> last_ms{0};
double unaccounted = 0;  // under mutex


bool route_running() {
  return pros::competition::is_autonomous() || reaper::routes::running();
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
      if (auto* t = drive->left_tracker()) {
        in.tracker_left = true;
        in.track_left = t->inches();
      }
      if (auto* t = drive->right_tracker()) {
        in.tracker_right = true;
        in.track_right = t->inches();
      }
      in.imu_deg = drive->imu_heading();
      in.width = drive->track_width();
      const Event e = detector.update(in, lim);
      if (e.kind != Kind::None) {
        {
          reaper::KillSafeGuard<pros::Mutex> guard(mutex);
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
  return drive->motor_travel(left, right);
}

bool start(reaper::Drive& chassis) {
  if (worker) return true;
  if (!st::ENABLED) return false;
  drive = &chassis;
  // Nothing to compare the motors against: no tracking wheel and no drive width.
  if (!chassis.left_tracker() && !chassis.right_tracker() && chassis.track_width() <= 0) return false;
  worker = pros::c::task_create(run, nullptr, TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "Reaper Slip");
  return worker != nullptr;
}

bool available() { return worker != nullptr; }

bool slipping() {
  const std::uint32_t at = last_ms.load();
  return at != 0 && pros::millis() - at < st::HOLD_MS;
}

Event last() {
  reaper::KillSafeGuard<pros::Mutex> guard(mutex);
  return last_event;
}

unsigned count() { return events.load(); }
void count_reset() { events.store(0); }

double take_unaccounted() {
  reaper::KillSafeGuard<pros::Mutex> guard(mutex);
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
