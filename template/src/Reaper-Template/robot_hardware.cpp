// [Reaper] Builds the devices from robot_hardware.hpp and checks those settings when you build.

#include "main.h"

#include <cstdlib>

RobotHardware robot;

namespace {
constexpr const Hardware& h = hardware;
constexpr int port_of(int p) { return p < 0 ? -p : p; }
constexpr bool smart(int p) { return p >= 0 && p <= 21; }        // 0 or 1-21
constexpr bool motor(int p) { return p >= -21 && p <= 21; }      // 0 or +/-1-21
constexpr bool three_wire(int p) { return p == 0 || (p >= 1 && p <= 8) || (p >= 'A' && p <= 'H') || (p >= 'a' && p <= 'h'); }
constexpr bool tracker_ok(const reaper::TrackerSetup& t) {
  using T = reaper::TrackerSetup::Type;
  if (!t.used()) return true;
  if (!(t.wheel > 0) || t.ratio == 0) return false;
  if (t.type == T::Rotation) return t.smart_port >= 1 && t.smart_port <= 21;
  const bool pair = t.adi_ports[0] != 0 && t.adi_ports[1] != 0 && three_wire(t.adi_ports[0]) && three_wire(t.adi_ports[1]);
  return t.type == T::ADI ? pair : pair && t.smart_port >= 1 && t.smart_port <= 21;
}
constexpr bool drive_ports_ok() {
  for (int p : h.DRIVE_LEFT) if (!motor(p)) return false;
  for (int p : h.DRIVE_RIGHT) if (!motor(p)) return false;
  return true;
}
}  // namespace

// ---- Checks on robot_hardware.hpp (the build stops with these messages) ----
static_assert(drive_ports_ok(), "robot_hardware.hpp: drive ports must be 0 or +/-1..21.");
static_assert(smart(h.IMU_1) && smart(h.IMU_2) && smart(h.LIFT_IMU), "robot_hardware.hpp: IMU ports must be 0 or 1..21.");
static_assert(h.IMU_1 == 0 || h.IMU_1 != h.IMU_2, "robot_hardware.hpp: IMU_1 and IMU_2 need different ports.");
static_assert(motor(h.LIFT_LEFT) && motor(h.LIFT_RIGHT) && motor(h.CLAW_MOTOR) && motor(h.ROLLER_MOTOR),
              "robot_hardware.hpp: motor ports must be 0 or +/-1..21.");
static_assert(smart(h.LIFT_ROTATION) && smart(h.CLAW_DISTANCE) && smart(h.ROLLER_OPTICAL) &&
                  smart(h.CLAW_PISTON_EXPANDER),
              "robot_hardware.hpp: sensor ports must be 0 or 1..21.");
static_assert(h.ROLLER_OPTICAL == 0 || h.ROLLER_OPTICAL != port_of(h.ROLLER_MOTOR),
              "robot_hardware.hpp: the roller motor and its optical sensor need different ports.");
static_assert(h.CLAW_DISTANCE == 0 || h.CLAW_DISTANCE != port_of(h.CLAW_MOTOR),
              "robot_hardware.hpp: the claw motor and its distance sensor need different ports.");
static_assert(three_wire(h.CLAW_PISTON), "robot_hardware.hpp: CLAW_PISTON must be 0 or a 3-wire port 'A'..'H'.");
static_assert(h.ROLLER_COLOR_POWER >= 1 && h.ROLLER_COLOR_POWER <= 127,
              "robot_hardware.hpp: ROLLER_COLOR_POWER must be 1..127.");
static_assert(tracker_ok(h.VERTICAL_TRACKER) && tracker_ok(h.VERTICAL_TRACKER_2) && tracker_ok(h.HORIZONTAL_TRACKER),
              "robot_hardware.hpp: a tracking wheel needs a valid port (1..21 or 'A'..'H'), a wheel size and a ratio.");
static_assert(h.WHEEL_SIZE > 0 && h.WHEEL_RPM > 0, "robot_hardware.hpp: WHEEL_SIZE and WHEEL_RPM must be above 0.");
static_assert(h.TRACK_WIDTH >= 0, "robot_hardware.hpp: TRACK_WIDTH can't be negative.");

std::vector<int> RobotHardware::imu_ports() {
  std::vector<int> ports;
  if (h.IMU_1 != 0) ports.push_back(h.IMU_1);
  if (h.IMU_2 != 0) ports.push_back(h.IMU_2);
  return ports;
}

std::array<int, 3> RobotHardware::vmp_ports() { return {h.IMU_1, h.IMU_2, h.LIFT_IMU}; }

localization::Config RobotHardware::localization_config() {
  localization::Config config;
  config.sensors = {h.DISTANCE_FRONT, h.DISTANCE_RIGHT, h.DISTANCE_BACK, h.DISTANCE_LEFT};
  config.field_half_size = h.FIELD_HALF_SIZE;
  config.sensor_delay_ms = h.DISTANCE_DELAY_MS;
  config.reset_max_jump = h.DISTANCE_MAX_JUMP;
  config.min_confidence = h.DISTANCE_MIN_CONFIDENCE;
  config.field_map = field_map::obstacles();  // include/field_map.hpp
  return config;
}

namespace {
std::unique_ptr<reaper::Tracker> make_tracker(const reaper::TrackerSetup& t) {
  using T = reaper::TrackerSetup::Type;
  if (!t.used()) return nullptr;
  const auto type = t.type == T::Rotation      ? reaper::Tracker::Type::Rotation
                    : t.type == T::ExpanderADI ? reaper::Tracker::Type::ExpanderADI
                                               : reaper::Tracker::Type::ADI;
  return std::make_unique<reaper::Tracker>(type, t.smart_port, t.adi_ports, t.wheel, t.offset, t.ratio);
}
}  // namespace

void RobotHardware::configure_devices() {
  if (configured_) return;
  vertical_tracker = make_tracker(h.VERTICAL_TRACKER);
  vertical_tracker_2 = make_tracker(h.VERTICAL_TRACKER_2);
  horizontal_tracker = make_tracker(h.HORIZONTAL_TRACKER);
  chassis.trackers_set(vertical_tracker.get(), vertical_tracker_2.get(), horizontal_tracker.get());
  roller::initialize({h.ROLLER_MOTOR, h.ROLLER_OPTICAL, h.ROLLER_COLOR_POWER});
  if (h.CLAW_PISTON != 0)  // reversed = extending opens, so set(true) always means closed
    claw_piston = std::make_unique<reaper::Piston>(h.CLAW_PISTON, h.CLAW_PISTON_EXPANDER, !h.CLAW_EXTEND_CLOSES);
  configured_ = true;
}

// The optional lift sensor must not steal another smart device's port.
bool RobotHardware::lift_rotation_port_available() {
  const int requested = h.LIFT_ROTATION;
  if (requested < 1 || requested > 21) return false;
  std::vector<int> used = h.DRIVE_LEFT.list();
  for (int p : h.DRIVE_RIGHT) used.push_back(p);
  for (int p : {h.LIFT_LEFT, h.LIFT_RIGHT, h.CLAW_MOTOR, h.CLAW_DISTANCE, h.CLAW_PISTON_EXPANDER, h.IMU_1, h.IMU_2,
                h.LIFT_IMU, h.ROLLER_MOTOR, h.ROLLER_OPTICAL})
    used.push_back(p);
  for (const auto& m : {h.DISTANCE_FRONT, h.DISTANCE_RIGHT, h.DISTANCE_BACK, h.DISTANCE_LEFT}) used.push_back(m.port);
  for (const auto& t : {h.VERTICAL_TRACKER, h.VERTICAL_TRACKER_2, h.HORIZONTAL_TRACKER})
    if (t.used() && t.type != reaper::TrackerSetup::Type::ADI) used.push_back(t.smart_port);
  for (int p : used)
    if (std::abs(p) == requested) return false;
  return true;
}
