/*
This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <functional>
#include <string>

namespace ez {
// [Reaper] Where a route starts on the field: inches from the field centre (+X right, +Y forward) and the
// heading in degrees clockwise from +Y, written for red (see alliance.hpp). With a start pose, autonomous()
// puts odometry there before the route runs, and the start-position check (field_settings.hpp) shows how
// to place the robot on it.
struct StartPose {
  double x = 0, y = 0, theta = 0;
};

class Auton {
 public:
  Auton();

  // Backwards-compatible constructor. If the display string contains newlines,
  // the first line becomes the title and the remaining text becomes the
  // description used by the touch selector.
  Auton(std::string display, std::function<void()> callback);

  // Preferred constructor for the Reaper touch selector.
  Auton(std::string name, std::string description, std::function<void()> callback);

  // [Reaper] Same, with a start pose: {"Match 01", "Left side", {-36, -60, 0}, [] { ... }}
  Auton(std::string name, std::string description, StartPose start, std::function<void()> callback);

  std::string Name;
  std::string Description;
  std::function<void()> auton_call;
  bool has_start = false;  // [Reaper]
  StartPose start;         // [Reaper] only used when has_start
};
}  // namespace ez
