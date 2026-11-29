# Credits

Reaper is created and maintained by **Za'Ron Lee** (4588G Gambit).

Reaper would not exist without these open-source projects. Each one keeps its own
license. The full texts are in [`licenses/`](licenses/).

| Project | Author | License | What Reaper uses |
| --- | --- | --- | --- |
| [EZ-Template](https://github.com/EZ-Robotics/EZ-Template) | EZ-Robotics | MPL-2.0 | The base of the template (version 4.0.0-beta.4): drive, PID, odometry, pure pursuit, exit conditions, auton selector, pistons, SD card and utilities under `Reaper-Template/`. Reaper's changes are applied on top. → [`licenses/EZ-Template.txt`](licenses/EZ-Template.txt) |
| EZ-Units | EZ-Robotics, from Benjamin Jurke's 2015 work and OkapiLib | MPL-2.0 | Unit types (`_in`, `_deg`, `_ms`) in `include/EZ-Units/`. → [`licenses/EZ-Units.txt`](licenses/EZ-Units.txt) |
| RW-Template | Richard Wang | MIT | The particle filter (Monte Carlo localization) and distance reset math in `rw_mcl` and `rw_utils` (`.hpp` / `.cpp`). Ideas for the auto-tuner (`autotune.cpp`): its score, stopping once the values are good enough, and showing kP / kD live on the controller and brain. → [`licenses/RW-Template.txt`](licenses/RW-Template.txt) |
| [PROS](https://github.com/purduesigbots/pros) | Purdue SIGBots | MPL-2.0 | The kernel 4.2.2: `include/pros/`, `firmware/`, `common.mk`. Includes FreeRTOS (MIT). → [`licenses/PROS.txt`](licenses/PROS.txt) |
| [OkapiLib](https://github.com/purduesigbots/OkapiLib) | Purdue SIGBots | MPL-2.0 | The units design EZ-Units is derived from. |
| [LVGL](https://github.com/lvgl/lvgl) | LVGL Kft | MIT | Graphics library behind the brain screen splash and dashboard. → [`licenses/LVGL.txt`](licenses/LVGL.txt) |
| [LemLib](https://github.com/LemLib/LemLib) | Liam Teale and LemLib contributors | MIT | Ideas rewritten for Reaper: measured wheel sizes (`wheel_sizes.hpp`), odometry velocity, swing to a point and joystick minimum output. Marked `[Reaper, idea from LemLib]` in the code. → [`licenses/LemLib.txt`](licenses/LemLib.txt) |
| [LightLib](https://github.com/AlexBryan1/LightLib) | AlexBryan1 and contributors | MPL-2.0 | Ideas rewritten for Reaper: the auto-tuner's three-step search (kP, then kD, then a speed push), runs that alternate direction, and the heading score from the left/right voltage difference. Marked `[Reaper, idea from LightLib and RW-Template]` in `autotune.hpp` and `autotune.cpp`. |
| [RCL-Tracking](https://github.com/jiazegao/RCL-Tracking) | jiazegao | - | Ideas rewritten for Reaper (no code copied): the distance sensor confidence check, averaged wall resets and the field map of obstacles. |

## Reaper's own work

Reaper's additions on top of EZ-Template include: the hardware configuration
system, the lift controller and sequences, piston groups, localization integration,
VMP, the motor monitor, the controller screen, the scythe splash animation, the
touch dashboard, the manual auton runner, the PID auto-tuner, the start-position check, slip detection,
feedforward measurement, the kill-safe locking rules, the colour roller and the reworked stuck detection.

**Finding Reaper's code:** every file Reaper wrote starts with a `// [Reaper]` comment
that says what it does, and Reaper's additions inside EZ-Template files are marked
the same way. Search the project for `[Reaper` to see all of it. Everything without
the tag is the original EZ-Template, RW-Template, PROS or LVGL code.

The scythe splash art and the 4588G Gambit logo belong to 4588G Gambit. If you use
Reaper for your own team, swap in your own logo (see
[Brain screen](https://reaperlib.online/docs/#brain-screen)).

## How licensing works here

- **MPL-2.0 is per file.** A file that came from EZ-Template or PROS keeps its
  MPL-2.0 header, stays under MPL-2.0 if you change it, and its source has to stay
  available to anyone you share your code with. Your own new files can use any
  license, but Reaper ships everything under MPL-2.0 for simplicity.
- **MIT code** (RW-Template, LVGL, LemLib) can be used freely, as long as its
  copyright notice and license text stay with it.
- **If you fork Reaper,** keep `LICENSE.md`, `CREDITS.md`, the `licenses/` folder
  and the license header at the top of each file.

This is a plain-language summary, not legal advice. The license texts are the final word.
