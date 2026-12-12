# Changelog

## In development

**Latest**
- New verbs: `turn_left_to`, `turn_right_to`, `turn_long_to`, `Way::` for swings and arcs, `arc_left` / `arc_right`,
  `swing_left_face` / `swing_right_face`, `curve` / `curve_back` (rounded corners), `chain()` (no stop between moves),
  and run-an-action-at-a-point forms of `drive_to`, `back_to` and `path`.
- Tracking wheels are `VERTICAL_TRACKER` and `HORIZONTAL_TRACKER`; the horizontal wheel counts sideways slides.
- A short IMU dropout pauses the move and resumes with the right heading; with nothing measuring heading, field
  moves stop (`NoHeading`) instead of steering blind.
- Match slots 11-14 come set up as the auto-tuners (drive, heading, turn, swing).

**Core** (`include/reaper/`, `src/reaper/`; no EZ-Template or RW-Template code)

**New core**
- Own drivetrain, PID, odometry (1-2 IMUs, optional tracking wheels), slew, kS feedforward, battery compensation
  and exit conditions (small / big / stall / timeout).
- Field moves: `drive_to` (with boomerang heading), `back_to`, `face`, `face_back`, `path` / `path_back` (pure pursuit).
- Route verbs: `start_at`, `drive`, `turn_to`, `turn_by`, `swing_left/right`, `push`, `pause`, `lift_to`, `lift_wait`,
  `claw_close`, `claw_open`, `roller_for`, `roller_spin`, `roller_stop`, `roller_to_color`. Blue flips automatically.
- Own particle filter and wall-reset maths for localization.
- Routes are `reaper::Route`; all 15 match + 3 skills slots are registered in `register_routes()`.

**Simpler settings files**
- `robot_controls.hpp` and `robot_hardware.hpp` are now short one-line-per-setting lists; the checks moved to the
  `.cpp` files and name the setting that's wrong.
- Renames: `CLAW_TOGGLE` -> `CLAW`, `AUTO_CLAMP_TOGGLE` -> `AUTO_CLAMP`, one `CLAW_POWER`, ports lose `_PORT`
  (`DRIVE_LEFT`, `IMU_1`, `LIFT_LEFT`, `CLAW_MOTOR`, `ROLLER_MOTOR` ...), hardware `ROLLER_POWER` -> `ROLLER_COLOR_POWER`.

**Roller**
- Works with no optical sensor: `ROLLER_FORWARD` / `ROLLER_REVERSE` buttons and timed `roller_for` in routes.

**Motors page**
- Shows the hottest reading since boot next to the current temperature, `HOT` when the motor reports it is
  overheating (or 55 C+), and `LIMIT` when it hit its current limit in the last 3 s. Checks 4x a second.
  The terminal prints `[Motors] ... is too hot` and `... hit its current limit` once per event.

**Fixes**
- Tracking wheels: the sideways offset keeps its sign, so a left wheel at -4 in is no longer treated as +4 in.
- Motor claw on a robot with no lift now moves (it used to wait for a lift task that never started).

## Unreleased

**Fixes**
- Down + B test autons: a route that finishes on its own no longer freezes the lift, so a lift move started
  near the end of the route still reaches its target (as in a real match). Cancelling still stops it.
- Lift: motor direction is now set once, by the port signs in `robot_hardware.hpp`
  (as the docs always said). The code no longer reverses the right motor a second
  time, which made the two motors fight when the ports had opposite signs.
- Lift: R2/L2 jog slowly until `max_height` is set, even with
  `full_power_manual_jog` on, so calibration never runs at full power with no limit.
- Down + B test auton: the auton task no longer deletes itself, so its handle is
  never read after being freed (that could leave driver control locked out). A
  manual run is also ended when the robot is disabled.
- Boot: EZ-Template's LLEMU screen no longer flashes before the Reaper splash; the
  legacy EZ brain-page task is removed. The PID tuner hands the screen back to the
  dashboard when it closes.

**Roller**
- Rebuilt as an independent subsystem with its own task. Any task can call
  `spin`, `stop`, `seek`, `wait`, `roll_to_target`, `maintain`, `maintain_for`.
- Recognises red, yellow and blue; rolls to the alliance color, never stops on yellow.
- Hold **X** in driver control. Live optical readout on the Motors page and
  `[Roller] Sees ...` in the terminal. Thresholds at the top of `roller.hpp`.

**Removed**
- The two "toggle" motors (`TOGGLE_LEFT_PORT`, `TOGGLE_RIGHT_PORT`, `ToggleL`,
  `ToggleR`). They were a stand-in for the roller, which now does that job on **A**.

**Team branding**
- New `src/team/` folder holding everything team-specific: `team_theme.hpp` (team
  name, logo, every dashboard color) and the logo image. Ships filled in for 4588G
  Gambit as an example. The Reaper splash is unchanged. The logo is centered
  whatever its size, and the two-tone Gambit logo follows the theme colors.
  Guide: https://reaperlib.online/docs/#brain-screen
- The first match route is a plain `match_01` placeholder again.

**Controls**
- New `include/robot_controls.hpp`: every driver button, claw/toggle power, drive
  style, joystick-curve and PID-tuner button in one place. Two driver actions on the
  same button fail the build; curve-button overlaps are printed at startup.

**Auto-tuner** (new, not yet tested on a robot)
- `autotune::drive()`, `heading()`, `turn()` and `swing()` in `autotune.hpp`. Put one in an
  empty route and run it with **Down + B**. Raises kP until the robot overshoots, finds the
  smallest kD that stops it, then pushes kP while the score keeps improving.
- Each run is graphed on the brain against its target; the controller shows the run, kP and
  kD. The result is applied live and printed as a line to paste into `default_constants()`.
- Refuses to run with a field controller connected. Cancelling with **Down + B** puts the
  old constants back.
- Search from LightLib, score and "good enough" stop from RW-Template (see CREDITS.md).
- `controller_ui::override_set()` / `override_clear()` to show other text on the controller.

**Files: one per feature** (where things moved)
- Each Reaper feature is now a single header that reads top to bottom: SETTINGS (yours to edit), WHAT YOU
  CALL, HOW IT WORKS. Function and setting names are unchanged except the start-position check settings
  (below). Code that includes `main.h` needs no changes.

  | Was | Now |
  |---|---|
  | `lift_settings.hpp`, `lift_core.hpp`, `sequence_core.hpp` | `lift.hpp` |
  | `roller_settings.hpp`, `roller_core.hpp` | `roller.hpp` |
  | `vmp_settings.hpp`, `vmp_core.hpp` | `vmp.hpp` |
  | `slip_settings.hpp`, `slip_core.hpp` | `slip.hpp` |
  | `auto_clamp_settings.hpp`, `auto_clamp_core.hpp` | `auto_clamp.hpp` |
  | `localization_core.hpp`, `field_map_core.hpp` | `localization.hpp` |
  | `start_check_core.hpp`, start-check half of `field_settings.hpp` | `start_check.hpp` |
  | `alliance.cpp`, `FIELD_SYMMETRY` half of `field_settings.hpp` | `alliance.hpp` (header only) |
  | `motor_status.hpp` | `motor_monitor.hpp` |
  | `reaper_splash_assets.hpp` | `reaper_splash.hpp` |
  | `autotune_screen.hpp` / `.cpp` | `autotune.hpp` / `autotune.cpp` |
  | `subsystems.hpp` (`chassis`, `claw`, ... short names) | bottom of `robot_hardware.hpp` |
  | `rw/mcl.*`, `rw/utils.*` | `rw_mcl.*`, `rw_utils.*` (RW-Template credit at the top of each) |
- Start-position check settings moved from `field_settings::START_*` to `start_check::settings::*` without
  the prefix (`START_CHECK` is now `ENABLED`).

**Auto clamp** (new, not yet tested on a robot)
- A distance sensor looking into the claw (`CLAW_DISTANCE_PORT` in `robot_hardware.hpp`). When a pin / cup
  sits in front of it, the claw closes by itself until it stalls on it, then keeps a light grip
  (`HOLD_POWER`) until you press open. One rumble when it grabs.
- After opening it won't grab again until the object has left the sensor, so dropping something doesn't
  re-grab it. Closing by hand on an object also turns into a hold when you let go.
- Works with a motor claw (`CLAW_PORT`), a pneumatic claw (`CLAW_PISTON_PORT`, new, with
  `CLAW_PISTON_EXPANDER` and `CLAW_PISTON_EXTENDED_CLOSES`) or both. R1 / L1 close and open a pneumatic claw
  too; a piston claw closes the moment it sees something, with no stall to wait for.
- `CLAW_TOGGLE` in `robot_controls.hpp`: one button that opens / closes a pneumatic claw each press
  (unbound by default; R1 / L1 still work).
- Driver control only. Settings at the top of `auto_clamp.hpp`; live reading on the Motors page
  ("Claw 38mm [ready]"). Optional on/off button `AUTO_CLAMP_TOGGLE` in `robot_controls.hpp`. With no sensor
  the claw buttons work exactly as before.

**Start-position check** (new, not yet tested on a robot)
- Routes can carry a start pose: `{"Match 01", "Left side", {-36, -60, 0}, [] { ... }}`
  (field inches from the centre, heading clockwise from +Y, written for red).
- Before the match the distance sensors measure where the robot sits. The Home page and the
  controller say which way to move it ("R 1.2  B 0.4 in") until it shows placed, with one
  rumble when it gets there.
- `autonomous()` puts odometry on the start pose, or on the measured pose when the robot is a
  little off (2 in / 3 deg by default), so a slightly-off placement doesn't cost points.
- Heading is only measured when the sensors are spread along a wall; otherwise it shows
  "heading: n/a" and a physical aligner covers it. Settings at the top of `start_check.hpp`.

**Alliance**
- The RED/BLUE button is the one alliance setting: roller colour plus route flipping.
- `FIELD_SYMMETRY` at the top of `alliance.hpp` (this game: `ROTATE_180`, so routes run unchanged).
  For mirrored fields, `alliance::x()`, `heading()` and `swing()` flip numbers when blue is
  picked, and start poses flip automatically.

**Slip detection** (new, not yet tested on a robot)
- Compares the drive motors with a parallel tracking wheel (wheel spin, being shoved), and the
  wheel-measured turn with the IMU (needs `chassis.drive_width_set()`).
- Prints each slip during a route; localization trusts odometry less until a reading
  confirms the position. `slip::slipping()`, `slip::last()`, `slip::count()`.
- Settings at the top of `slip.hpp`. Off by itself with no tracking wheel and no drive width.

**Localization**
- `localization::confident()` and `localization::lost()`, so routes can wall-reset only when
  they need to.
- `localization::contact_reset(field_map::GOAL_1)` (new, not yet tested on a robot): with the
  aligner on a goal or the robot against a match loader, waits for the bounce to settle, then
  snaps odometry to that contact's known pose. Wipes out drift and counts a sprung tracking
  wheel gained or lost on impact. Pick which axes (and optionally heading) each contact pins.
  Contacts go in `include/field_map.hpp`; no distance sensors needed.

**Feedforward** (new, not yet tested on a robot)
- `chassis.drive_feedforward_set(ks_drive, ks_turn)`: adds the power it takes to get moving to
  autonomous PID motions. Never above the motion's speed, never in driver control. Off (0, 0)
  by default.
- `chassis.drive_battery_compensation_set(true)`: only raises output when the battery is below
  12 V, so a fresh battery drives exactly as before. Off by default.
- `feedforward::measure()` finds kS (drive and turn) and kV on the robot and prints the line to
  paste. Run it on a full and a tired battery to see whether compensation is needed.
- `controller_ui::rumble()` for rumbling from any task without clashing with the screen.

**VMP**
- Brain **Sensors** page (S): per-IMU state, shake, rotation jitter, windowed peak,
  hit count and tilt, plus a Zero tilt button.
- `vmp::wait_quiet()` / `is_quiet()` for waiting until the robot is really still.
- `vmp::settle(ms)`: `chassis.pid_wait()` and `wait_quiet()` in one call, for wall resets.
- IMU ports renamed to `IMU_1_PORT` / `IMU_2_PORT` (chassis) and `LIFT_IMU_PORT`. The
  Sensors page only shows IMUs that have a port, one wide card or two/three side by side.
- Hit detection: `vmp::impact_since()`, `vmp::last_impact()`. The peak reading is now
  "biggest jolt in the last 2 s" instead of growing forever.
- Tipping (IMU 1 / IMU 2, mount-independent tilt) and lift-sway (lift IMU) warnings:
  controller rumble, `!TIPPING` / `!LIFT SWAY` on the controller, optional drive
  speed cap. Localization pauses corrections briefly after a hit.
- All thresholds at the top of `vmp.hpp`.

**From LemLib**
- Swing to face a point: `pid_swing_set(ez::LEFT_SWING, {x, y}, ez::fwd, speed)`. It
  aims from the pivot wheel, so the robot's center lines up with the point.
- Robot speed and prediction: `odom_velocity_get()`, `odom_velocity_local_get()`,
  `odom_pose_estimate(ms)`.
- Joystick minimum output (`DRIVE_MIN_OUTPUT`) and deadband (`DRIVE_DEADBAND`) in
  `robot_controls.hpp`.
- Measured omni wheel diameters, `ez::wheel::NEW_325` etc. (`wheel_sizes.hpp`). The
  drive and tracking-wheel defaults now use them.

**Localization (ideas from RCL-Tracking)**
- Distance readings the sensor rates as low-confidence are ignored
  (`DISTANCE_MIN_CONFIDENCE`, default 60), in the filter and in wall resets.
- Averaged wall resets: `localization::distance_reset(sensor, 150)` takes the median
  of the readings, and refuses if they're unsteady or the robot moved.
- `localization::last_reset_result()` says why a reset was refused.
- Field map (`include/field_map.hpp`): circles and segments for goals, loaders and
  barriers. Sensors whose beam would pass one before the wall are skipped by the
  filter and by wall resets (`Blocked`). Ships empty; fill it in for your game.

**Docs**
- The guides moved to the website, https://reaperlib.online/docs/. The `docs/` folder is gone and every
  link in the template points to the matching section there.

**Code**
- Reformatted the lift, localization, VMP and piston-group code for readability
  (new `.clang-format`, 110 columns).

## 1.0 beta

First public beta of Reaper, built on EZ-Template 4.0.0-beta.4 and PROS 4.2.2.

**Features**
- One-file hardware configuration (`robot_hardware.hpp`) with port checks
- Lift controller: travel limits, presets, optional rotation sensor, gravity
  compensation, gain scheduling, encoder disagreement faults
- Non-blocking lift / claw / pneumatic / wait sequences
- `ez::PistonGroup`
- Distance-sensor localization using RW-Template's particle filter, plus wall resets
- VMP IMU motion monitor with optional CSV logging
- Motor monitor and Motors dashboard page
- Scythe splash animation during IMU calibration
- Touch dashboard: Home, Routes (15 match + 3 skills, red/blue alliance), Motors
- Controller screen: pose, heading, lift position, lift startup errors
- Down + B manual auton runner
- Kill-safe locking so mode changes can't freeze the drive task
- Reworked stuck detection in drive exit conditions
- Optional color roller

**Package cleanup**
- All mechanism ports reset to `0` (disabled), including the lift
- Removed build caches, the compile database and machine-specific editor settings
- Removed the old GitHub Pages docs workflow and the old upgrade notes, replaced by
  the `docs/` guides
- Version numbers unified to 1.0 beta; added `reaper_version.hpp`
- Added `CREDITS.md` and license files for every project Reaper builds on
