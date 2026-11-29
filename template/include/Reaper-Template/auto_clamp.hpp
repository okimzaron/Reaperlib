#pragma once

// [Reaper] Auto clamp: a distance sensor in the claw closes it on a pin / cup and holds it until the driver
// opens. Settings in auto_clamp_settings.hpp, sensor port CLAW_DISTANCE_PORT in robot_hardware.hpp.
#include "auto_clamp_core.hpp"

namespace auto_clamp {

/// Call once per driver loop with the two claw buttons; returns the power for lift::claw_driver_update().
/// With the feature off or no sensor it returns exactly what the buttons alone would.
int driver_power(bool forward_held, bool reverse_held);

/// Turns auto clamping on / off during driver control (AUTO_CLAMP_TOGGLE in robot_controls.hpp).
/// Turning it off while holding lets go of the grip power; the claw then stays where it is.
void toggle();
bool enabled();

/// True when a sensor port is set and ENABLED is on in the settings.
bool available();
State state();
const char* state_name(State state);
/// Live sensor reading in mm, or -1 with no sensor / nothing in range. Safe from any task.
double distance_mm();

}  // namespace auto_clamp
