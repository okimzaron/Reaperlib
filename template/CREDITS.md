# Credits

Reaper is created and maintained by **Za'Ron Lee** (4588G Gambit).

Reaper would not exist without these open-source projects. Each one keeps its own
license. The full texts are in [`licenses/`](licenses/).

| Project | Author | License | What Reaper uses |
| --- | --- | --- | --- |
| [EZ-Template](https://github.com/EZ-Robotics/EZ-Template) | EZ-Robotics | MPL-2.0 | Where Reaper started. Reaper 1 was built on EZ-Template 4.0.0-beta.4; Reaper 2 grew out of it and was rewritten as its own core with no EZ-Template code left. Ideas carried over: exit conditions, `turn_by` relative to the last target, the auton selector layout, unit literals (EZ-Units). → [`licenses/EZ-Template.txt`](licenses/EZ-Template.txt) |
| RW-Template | Richard Wang | MIT | Ideas rewritten for Reaper (no code copied): the particle filter's overall design in `reaper/particles` (scatter on move, beam scoring with a blocked-reading term, recovery when lost) and the wall-reset maths in `reaper/walls`. Ideas for the auto-tuner (`autotune.cpp`): its score, stopping once the values are good enough, and showing kP / kD live on the controller and brain. → [`licenses/RW-Template.txt`](licenses/RW-Template.txt) |
| [PROS](https://github.com/purduesigbots/pros) | Purdue SIGBots | MPL-2.0 | The kernel 4.2.2: `include/pros/`, `firmware/`, `common.mk`. Includes FreeRTOS (MIT). → [`licenses/PROS.txt`](licenses/PROS.txt) |
| [OkapiLib](https://github.com/purduesigbots/OkapiLib) | Purdue SIGBots | MPL-2.0 | The units idea (typed lengths, angles and times) that EZ-Units and Reaper's `reaper/units.hpp` follow. |
| [LVGL](https://github.com/lvgl/lvgl) | LVGL Kft | MIT | Graphics library behind the brain screen splash and dashboard. → [`licenses/LVGL.txt`](licenses/LVGL.txt) |
| [LemLib](https://github.com/LemLib/LemLib) | Liam Teale and LemLib contributors | MIT | Ideas rewritten for Reaper: measured wheel sizes (`wheel_sizes.hpp`), odometry velocity, swing to a point and joystick minimum output. Marked `[Reaper, idea from LemLib]` in the code. → [`licenses/LemLib.txt`](licenses/LemLib.txt) |
| [LightLib](https://github.com/AlexBryan1/LightLib) | AlexBryan1 and contributors | MPL-2.0 | Ideas rewritten for Reaper: the auto-tuner's three-step search (kP, then kD, then a speed push), runs that alternate direction, and the heading score from the left/right voltage difference. Marked `[Reaper, idea from LightLib and RW-Template]` in `autotune.hpp` and `autotune.cpp`. |
| [RCL-Tracking](https://github.com/jiazegao/RCL-Tracking) | jiazegao | - | Ideas rewritten for Reaper (no code copied): the distance sensor confidence check, averaged wall resets and the field map of obstacles. |

## Reaper's own work

Reaper 2's core is Reaper's own: units, PID, the drivetrain (odometry, drive / turn / swing, `drive_to`,
boomerang, `path`), route verbs, the particle filter and wall maths, pistons, the route list and kill-safe
locks, all under `reaper/`. On top of that sit the features carried over from Reaper 1: the hardware configuration
system, the lift controller and sequences, piston groups, localization integration,
VMP, the motor monitor, the controller screen, the scythe splash animation, the
touch dashboard, the manual auton runner, the PID auto-tuner, the start-position check, slip detection,
feedforward measurement, the kill-safe locking rules, the colour roller and the reworked stuck detection.

**Finding Reaper's code:** every file Reaper wrote starts with a `// [Reaper]` comment
that says what it does. Search the project for `[Reaper` to see all of it. Everything
without the tag is PROS or LVGL code.

The scythe splash art and the 4588G Gambit logo belong to 4588G Gambit. If you use
Reaper for your own team, swap in your own logo (see
[Brain screen](https://reaperlib.online/docs/#brain-screen)).

## How licensing works here

- **MPL-2.0 is per file.** A file that came from PROS keeps its
  MPL-2.0 header, stays under MPL-2.0 if you change it, and its source has to stay
  available to anyone you share your code with. Your own new files can use any
  license, but Reaper ships everything under MPL-2.0 for simplicity.
- **MIT code** (LVGL) can be used freely, as long as its
  copyright notice and license text stay with it.
- **If you fork Reaper,** keep `LICENSE.md`, `CREDITS.md`, the `licenses/` folder
  and the license header at the top of each file.

This is a plain-language summary, not legal advice. The license texts are the final word.
