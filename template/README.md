# Reaper 2 (in development)

Reaper is a VEX V5 code template for PROS with its own drivetrain core. Reaper 1 was built on
[EZ-Template](https://ez-robotics.github.io/EZ-Template/); Reaper 2 is rewritten from it with no
EZ-Template code left, and adds the things a competition robot needs past the drivetrain: a lift controller, mechanism sequences,
a colour roller, distance-sensor localization, IMU motion monitoring, a touch-screen
dashboard, a controller readout and startup safety checks.

Built for the 2026–27 VEX V5 season, **Override**.

Created by Za'Ron Lee, 4588G Gambit.

> **In development:** Reaper 2 lives on the `reaper-2` branch and every feature is still being tested. Test
> each setting on your own robot before you compete with it. Every port ships set to
> `0` (disabled), so nothing moves until you configure it.

## Features

| Area | What you get |
| --- | --- |
| Drivetrain | Reaper's own: PID drive / turn / swing, odometry with one or two IMUs and optional tracking wheels, `drive_to` with boomerang curves, `path` (pure pursuit), slew, kS feedforward and battery compensation, and exit conditions that catch a robot that's stuck or pushed. |
| Routes | Written in plain verbs: `drive(24_in)`, `turn_to(90_deg)`, `drive_to(24_in, 48_in, 90_deg)`, `path({...})`, `lift_to("High")`, `claw_close()`. Blue mirrors automatically. |
| Setup | All ports and sensor positions in one file, [`include/robot_hardware.hpp`](include/robot_hardware.hpp). All driver buttons in another, [`include/robot_controls.hpp`](include/robot_controls.hpp). Duplicate buttons fail the build. |
| Lift | One background controller with travel limits, named presets, optional rotation sensor, gravity compensation, gain scheduling and fault detection. |
| Sequences | Lift, claw, pneumatic and wait steps that run in order without blocking your code. |
| Auto clamp | A distance sensor in the claw closes it on a pin or cup and holds it until you press open. |
| Pneumatics | `reaper::Piston` plus `reaper::PistonGroup` for pistons that fire together. A pneumatic claw (`CLAW_PISTON_PORT`) works with the claw buttons, a one-press `CLAW_TOGGLE` and the auto clamp. |
| Roller | One motor and an optical sensor. Rolls to your alliance colour (red or blue) and never stops on yellow. |
| Localization | Up to four distance sensors correct the robot's X/Y position against the field walls, using Reaper's own particle filter. Averaged wall resets, a sensor confidence check and a field map of obstacles. |
| IMUs | IMU 1 gives the heading; an optional IMU 2 takes over if IMU 1 fails. An optional lift IMU watches for lift sway. One IMU is all you need. |
| Brain screen | An animated scythe splash during calibration, then a touch dashboard with Home, Routes (15 match + 3 skills slots, red/blue alliance), Motors (every configured motor) and Sensors (every configured IMU). Your team's name, logo and colours in one file. |
| Controller | Live X/Y, heading and lift position on the controller screen, plus tipping and lift-sway warnings. |
| Auto-tuner | `autotune::drive()`, `heading()`, `turn()` and `swing()` find kP and kD by driving back and forth, with each run graphed on the brain and kP / kD on the controller. Builds on LightLib's search and RW-Template's scoring. |
| Start-position check | Give a route a start pose and the distance sensors say how to move the robot onto it before the match (brain and controller), then autonomous starts from the measured pose when it's slightly off. |
| Alliance | The red/blue button sets the roller colour and, on a mirrored field, flips routes. |
| Slip detection | Drive wheels against tracking wheels and the IMU; slips are printed and make localization trust odometry less. |
| Feedforward | Optional kS and battery compensation for autonomous motions, measured on the robot with `feedforward::measure()`. Driver control is never changed. |
| Testing | **Down + B** runs the selected auton when no field is connected. Press it again to cancel. |
| Diagnostics | Motor monitor, IMU motion monitor (VMP: still / hit / tip / lift-sway detection) and clear startup messages. |

## Quick start

1. Install [PROS](https://pros.cs.purdue.edu/) (the VS Code extension is easiest).
2. Download Reaper from [GitHub](https://github.com/okimzaron/Reaperlib) (Code > Download ZIP) and unzip it.
3. In VS Code, open the `template` folder (the one with `project.pros` in it).
4. Set your ports in `include/robot_hardware.hpp` and your buttons in `include/robot_controls.hpp`.
5. Tune your PID constants in `src/autons.cpp` (they ship at `0`; see [Tuning](https://reaperlib.online/docs/#tuning)).
6. Write your autons in `src/routes/match_routes.cpp` and `src/routes/skills_routes.cpp`.
7. Build and upload: `pros mu`.

The full walkthrough is in [Installation](https://reaperlib.online/docs/#installation) on the website.

## Documentation

The guides live on the website: **<https://reaperlib.online/docs/>**

| Guide | Covers |
| --- | --- |
| [Installation](https://reaperlib.online/docs/#installation) | Install, build, upload |
| [First boot checklist](https://reaperlib.online/docs/#first-boot) | What to check the first time you power up |
| [Hardware configuration](https://reaperlib.online/docs/#hardware) | Every setting in `robot_hardware.hpp` |
| [Driver controls](https://reaperlib.online/docs/#controls) | Button map (`robot_controls.hpp`), the controller screen, Down + B testing |
| [Brain screen](https://reaperlib.online/docs/#brain-screen) | Splash, dashboard pages, your team's name, logo and colors (`src/team/`) |
| [Writing autons](https://reaperlib.online/docs/#autons) | Routes, the selector, motions |
| [Example auton](https://reaperlib.online/docs/#example-auton) | A full route: start pose, odometry, a swing, lift and claw |
| [Start position check](https://reaperlib.online/docs/#start-check) / [Alliance](https://reaperlib.online/docs/#alliance) | Placement guidance before the match, red / blue field flipping |
| [Tuning](https://reaperlib.online/docs/#tuning) | How to tune drive, turn and swing PID step by step |
| [Auto-tuner](https://reaperlib.online/docs/#autotune) / [Feedforward](https://reaperlib.online/docs/#feedforward) | Finding kP / kD and kS on the robot |
| [Lift](https://reaperlib.online/docs/#lift) | Calibration, presets, tuning the lift PID, gravity compensation, gain scheduling |
| [Claw & pistons](https://reaperlib.online/docs/#pistons) / [Sequences](https://reaperlib.online/docs/#sequences) / [Roller](https://reaperlib.online/docs/#roller) / [Auto clamp](https://reaperlib.online/docs/#auto-clamp) | Mechanisms |
| [Localization](https://reaperlib.online/docs/#localization) | Distance sensors, [wall resets and `vmp::settle()`](https://reaperlib.online/docs/#wall-resets), the [field map](https://reaperlib.online/docs/#field-map) |
| [Contact resets](https://reaperlib.online/docs/#contact-resets) / [Slip & confidence](https://reaperlib.online/docs/#slip) | Snapping to a goal or loader, slip detection, `confident()` / `lost()` |
| [VMP](https://reaperlib.online/docs/#vmp) | IMU stillness, hit detection, tipping and lift-sway warnings, the Sensors page |
| [Terminal & motor monitor](https://reaperlib.online/docs/#diagnostics) | Motor monitor, console messages |
| [Troubleshooting](https://reaperlib.online/docs/#troubleshooting) | Common problems and fixes |

Drive motions and route verbs are listed at the top of
[`include/reaper/route_verbs.hpp`](include/reaper/route_verbs.hpp).

## Project layout

```
include/robot_hardware.hpp      <- your ports and sensor positions
include/robot_controls.hpp      <- your controller buttons and drive style
include/field_map.hpp           <- field elements that block distance sensors (per game)
include/reaper/                 <- Reaper's core: units, PID, drivetrain, route verbs, particle filter, walls
include/Reaper-Template/        <- template headers, one file per feature. Each Reaper feature file opens with
                                   a SETTINGS section that is yours to edit (lift, roller, auto_clamp, vmp,
                                   slip, start_check, alliance), then WHAT YOU CALL, then HOW IT WORKS
src/main.cpp                    <- initialize, autonomous, opcontrol
src/autons.cpp                  <- PID constants and motion defaults
src/routes/                     <- your match and skills routes
src/team/                       <- your team name, logo and dashboard colors (4588G example)
src/Reaper-Template/            <- template source
licenses/                       <- licenses for everything Reaper builds on
```

## Reading the code

Every file Reaper wrote starts with a `// [Reaper]` comment saying what it does. Search the
project for `[Reaper` to see all of Reaper's work (handy for an engineering notebook).
Code without the tag is PROS or LVGL, left as it was.

## Versions

| | |
| --- | --- |
| Reaper | 2 (in development) |
| PROS kernel | 4.2.2 |

## Credits and license

Reaper is released under the Mozilla Public License 2.0 ([LICENSE.md](LICENSE.md)).
It grew out of EZ-Robotics' EZ-Template (Reaper 1's base), runs on Purdue SIGBots' PROS
with LVGL, and uses ideas from RW-Template, OkapiLib, LemLib, LightLib and RCL-Tracking. See [CREDITS.md](CREDITS.md) for exactly
what came from where, and [`licenses/`](licenses/) for the license texts.
