#pragma once

// [Reaper] Motor monitor: connection, temperature, overheating and current limiting for every motor.
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

// ============================================================================================================
// Motor data and the checks behind the Motors page colors (port conflicts, wrong device)
// ============================================================================================================
namespace reaper {
enum class MotorConnection { Pending, Connected, Disconnected, WrongDevice, ReadError, InvalidPort, Conflict, Stale };
struct MotorStatus {
  std::string name;
  int port = 0;
  MotorConnection state = MotorConnection::Pending;
  double temperature = NAN;   // what the motor reports now (it reports in 5 C steps)
  double peak = NAN;          // hottest reading since the robot turned on
  bool over_temp = false;     // the motor says it is too hot and is cutting its own power
  bool limited = false;       // the motor hit its current limit in the last few seconds (pushing, stalled)
  int current_ma = 0;         // current it is drawing now
};

// Temperatures for the Motors page colours. V5 motors start cutting their own power at 55 C.
inline constexpr double MOTOR_WARM_C = 45;
inline constexpr double MOTOR_HOT_C = 55;
inline constexpr std::uint32_t MOTOR_LIMIT_SHOW_MS = 3000;  // how long a current-limit hit stays on screen
inline int physical_motor_port(int port) { return port >= -21 && port < 0 ? -port : port; }
inline std::vector<MotorStatus> configured_motors(std::vector<MotorStatus> entries,
                                               const std::vector<int>& sensor_ports = {}) {
  std::vector<MotorStatus> result;
  for (auto entry : entries) {
    if (entry.port == 0) continue;
    entry.port = physical_motor_port(entry.port);
    if (entry.port < 1 || entry.port > 21) entry.state = MotorConnection::InvalidPort;
    bool duplicate = false;
    for (auto& existing : result) {
      if (existing.port == entry.port) {
        existing.name += "/" + entry.name;
        existing.state = MotorConnection::Conflict;
        duplicate = true;
        break;
      }
    }
    if (!duplicate) result.push_back(entry);
  }
  for (auto& entry : result)
    for (int port : sensor_ports)
      if (port != 0 && physical_motor_port(port) == entry.port)
        entry.state = MotorConnection::Conflict;
  return result;
}
inline bool motor_configuration_error(MotorConnection state) {
  return state == MotorConnection::InvalidPort || state == MotorConnection::Conflict;
}
inline MotorConnection motor_reading_state(bool is_motor, bool empty_port, double temperature) {
  if (!is_motor) return empty_port ? MotorConnection::Disconnected : MotorConnection::WrongDevice;
  return std::isfinite(temperature) && temperature >= 0 && temperature <= 150
      ? MotorConnection::Connected : MotorConnection::ReadError;
}
inline void mark_motor_snapshot_stale(std::vector<MotorStatus>& entries) {
  for (auto& entry : entries) if (!motor_configuration_error(entry.state)) {
    entry.state = MotorConnection::Stale;
    entry.temperature = NAN;
  }
}
}

// ============================================================================================================
// WHAT YOU CALL
// ============================================================================================================
namespace motor_monitor {
bool start();
std::vector<reaper::MotorStatus> snapshot();
}
