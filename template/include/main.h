/**
 * \file main.h
 *
 * Contains common definitions and header files used throughout your PROS
 * project.
 *
 * Copyright (c) 2017-2021, Purdue University ACM SIGBots.
 * All rights reserved.
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 */

#ifndef _PROS_MAIN_H_
#define _PROS_MAIN_H_

#define PROS_USE_SIMPLE_NAMES

#define PROS_USE_LITERALS

#include <atomic>
#include <cmath>
#include <cstdint>

#include "api.h"

#include "Reaper-Template/reaper_version.hpp"
#include "reaper/lock.hpp"
#include "reaper/units.hpp"
#include "reaper/pid.hpp"
#include "reaper/piston.hpp"
#include "reaper/drive.hpp"
#include "reaper/routes.hpp"
#include "reaper/route_verbs.hpp"
#include "reaper/dashboard.hpp"
#include "Reaper-Template/controller_ui.hpp"
#include "Reaper-Template/autotune.hpp"
#include "Reaper-Template/alliance.hpp"
#include "Reaper-Template/start_check.hpp"
#include "Reaper-Template/slip.hpp"
#include "Reaper-Template/auto_clamp.hpp"
#include "Reaper-Template/feedforward.hpp"
#include "Reaper-Template/reaper_splash.hpp"
#include "Reaper-Template/localization.hpp"
#include "Reaper-Template/roller.hpp"
#include "Reaper-Template/vmp.hpp"

#include "robot_hardware.hpp"
#include "robot_controls.hpp"
#include "Reaper-Template/lift.hpp"
#include "Reaper-Template/motor_monitor.hpp"
#include "team_theme.hpp"
#include "autons.hpp"

using namespace reaper::literals;  // 24_in, 90_deg, 500_ms
using namespace reaper::verbs;     // drive(), turn_to(), swing_left(), ... (route_verbs.hpp)

#ifdef __cplusplus
extern "C" {
#endif
void autonomous(void);
void initialize(void);
void disabled(void);
void competition_initialize(void);
void opcontrol(void);
#ifdef __cplusplus
}
#endif



#endif  // _PROS_MAIN_H_
