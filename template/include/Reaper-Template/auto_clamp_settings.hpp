#pragma once

// [Reaper] Auto clamp settings (yours to edit). The sensor port is CLAW_DISTANCE_PORT in robot_hardware.hpp,
// the buttons are in robot_controls.hpp.
//
// A distance sensor looks into the claw. When a pin / cup sits in front of it, the claw closes by itself,
// then keeps a light grip until you press the open button. After opening it won't grab again until the
// object has left the sensor (so dropping something doesn't re-grab it). Driver control only.
//
// Setting it up:
//   1. Mount the sensor so it looks straight into the claw. Plug it in, set CLAW_DISTANCE_PORT.
//   2. Put a pin / cup where it should be grabbed and read the distance on the brain's Motors page (bottom
//      line, "Claw 38mm"). Set DETECT_MM a little above that, CLEAR_MM a bit higher still.
//   3. Check CLOSE_IS_FORWARD: true if CLAW_FORWARD (R1 by default) closes the claw.
namespace auto_clamp::settings {

// ========================== SETTINGS ==========================
constexpr bool ENABLED = true;        // false = claw buttons work exactly as before
constexpr bool CLOSE_IS_FORWARD = true;  // true: CLAW_FORWARD closes. false: CLAW_REVERSE closes

constexpr double DETECT_MM = 50;      // something closer than this is in the claw
constexpr unsigned DETECT_MS = 40;    // ... for this long (stops a passing object from triggering it)
constexpr double CLEAR_MM = 100;      // farther than this = the object has gone
constexpr unsigned CLEAR_MS = 300;    // ... for this long before it can grab again

constexpr int CLOSE_POWER = 127;      // 0-127, closing on the object
constexpr int HOLD_POWER = 15;        // 0-127, grip kept while holding. Higher grips harder but heats the motor
constexpr unsigned CLOSE_MAX_MS = 600;  // longest it closes at full power before switching to the grip
constexpr double STALL_RPM = 10;      // claw motor slower than this = it has closed on the object

constexpr bool RUMBLE_ON_GRAB = true; // one short rumble when it grabs by itself
constexpr bool PRINT = true;          // print grabs and releases to the terminal
// ======================== END SETTINGS ========================

static_assert(DETECT_MM > 0 && CLEAR_MM > DETECT_MM, "auto_clamp_settings.hpp: CLEAR_MM must be above DETECT_MM.");
static_assert(CLOSE_POWER >= 0 && CLOSE_POWER <= 127 && HOLD_POWER >= 0 && HOLD_POWER <= 127,
              "auto_clamp_settings.hpp: powers must be 0..127.");

}  // namespace auto_clamp::settings
