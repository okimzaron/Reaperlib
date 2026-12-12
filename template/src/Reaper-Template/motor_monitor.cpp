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
  for (const auto& tracker : {hardware.VERTICAL_TRACKER, hardware.VERTICAL_TRACKER_2, hardware.HORIZONTAL_TRACKER})
    if (tracker.used() && tracker.type != reaper::TrackerSetup::Type::ADI)
      sensors.push_back(tracker.smart_port);
  return reaper::configured_motors(std::move(entries), sensors);
}

void run(void*) {
  std::vector<double> peak(configured.size(), NAN);
  std::vector<std::uint32_t> limited_at(configured.size(), 0);
  std::vector<bool> was_hot(configured.size(), false), was_limited(configured.size(), false);
  while (true) {
    auto next = configured;
    const std::uint32_t now = pros::millis();
    for (std::size_t i = 0; i < next.size(); ++i) {
      auto& entry = next[i];
      if (reaper::motor_configuration_error(entry.state)) continue;
      const auto device = pros::c::get_plugged_type(entry.port);
      const bool motor = device == pros::c::E_DEVICE_MOTOR;
      entry.temperature = motor ? pros::c::motor_get_temperature(entry.port) : NAN;
      entry.state = reaper::motor_reading_state(motor, device == pros::c::E_DEVICE_NONE, entry.temperature);
      if (entry.state != reaper::MotorConnection::Connected) continue;
      if (!(peak[i] >= entry.temperature)) peak[i] = entry.temperature;
      entry.peak = peak[i];
      entry.over_temp = pros::c::motor_is_over_temp(entry.port) == 1;
      const bool over_current = pros::c::motor_is_over_current(entry.port) == 1;
      if (over_current) limited_at[i] = now;
      entry.limited = limited_at[i] != 0 && now - limited_at[i] < reaper::MOTOR_LIMIT_SHOW_MS;
      const auto ma = pros::c::motor_get_current_draw(entry.port);
      entry.current_ma = ma == PROS_ERR ? 0 : static_cast<int>(ma);
      // Tell the terminal once each time a motor starts overheating or current limiting.
      if (entry.over_temp && !was_hot[i])
        printf("[Motors] %s (port %d) is too hot (%.0f C) and is cutting its own power.\n", entry.name.c_str(),
               entry.port, entry.temperature);
      if (over_current && !was_limited[i])
        printf("[Motors] %s (port %d) hit its current limit (%d mA): stalled or pushing.\n", entry.name.c_str(),
               entry.port, entry.current_ma);
      was_hot[i] = entry.over_temp;
      was_limited[i] = over_current;
    }
    // Device I/O never holds the publication lock or runs in the LVGL thread.
    if (mutex.take(10)) {
      published = std::move(next);
      sampled_at = pros::millis();
      sampled = true;
      mutex.give();
    }
    pros::delay(250);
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
