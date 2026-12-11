// [Reaper] Motor monitor task.

#include "main.h"

namespace motor_monitor {
namespace {
std::vector<reaper::MotorStatus> configured, published;
pros::Mutex mutex;
pros::task_t worker = nullptr;
std::uint32_t sampled_at = 0;
bool sampled = false;

std::vector<reaper::MotorStatus> inventory() {
  std::vector<reaper::MotorStatus> entries;
  int i = 0;
  for (int port : hardware.DRIVE_LEFT)
    entries.push_back({"Drive L" + std::to_string(++i), port});
  i = 0;
  for (int port : hardware.DRIVE_RIGHT)
    entries.push_back({"Drive R" + std::to_string(++i), port});
  entries.push_back({"Lift L", hardware.LIFT_LEFT});
  entries.push_back({"Lift R", hardware.LIFT_RIGHT});
  entries.push_back({"Claw", hardware.CLAW_MOTOR});
  entries.push_back({"Roller", hardware.ROLLER_MOTOR});
  std::vector<int> sensors{hardware.IMU_1, hardware.IMU_2,
    hardware.LIFT_IMU, hardware.DISTANCE_FRONT.port,
    hardware.DISTANCE_RIGHT.port, hardware.DISTANCE_BACK.port,
    hardware.DISTANCE_LEFT.port, hardware.ROLLER_OPTICAL,
    hardware.CLAW_DISTANCE, hardware.CLAW_PISTON_EXPANDER};
  for (const auto& tracker : {hardware.LEFT_TRACKER, hardware.RIGHT_TRACKER})
    if (tracker.used() && tracker.type != reaper::TrackerSetup::Type::ADI)
      sensors.push_back(tracker.smart_port);
  return reaper::configured_motors(std::move(entries), sensors);
}

void run(void*) {
  while (true) {
    auto next = configured;
    for (auto& entry : next) {
      if (reaper::motor_configuration_error(entry.state)) continue;
      const auto device = pros::c::get_plugged_type(entry.port);
      const bool motor = device == pros::c::E_DEVICE_MOTOR;
      entry.temperature = motor ? pros::c::motor_get_temperature(entry.port) : NAN;
      entry.state = reaper::motor_reading_state(motor, device == pros::c::E_DEVICE_NONE, entry.temperature);
    }
    // Device I/O never holds the publication lock or runs in the LVGL thread.
    if (mutex.take(10)) {
      published = std::move(next);
      sampled_at = pros::millis();
      sampled = true;
      mutex.give();
    }
    pros::delay(500);
  }
}
}
bool start() {
  if (worker) return true;
  configured = inventory();
  published = configured;
  worker = pros::c::task_create(run, nullptr, TASK_PRIORITY_DEFAULT - 1,
      TASK_STACK_DEPTH_DEFAULT, "Motor monitor");
  return worker != nullptr;
}
std::vector<reaper::MotorStatus> snapshot() {
  if (!mutex.take(0)) {
    auto result = configured;
    reaper::mark_motor_snapshot_stale(result);
    return result;
  }
  auto result = published;
  const bool stale = !sampled || pros::millis() - sampled_at > 1500;
  mutex.give();
  if (stale) reaper::mark_motor_snapshot_stale(result);
  return result;
}
}
