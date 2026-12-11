// [Reaper] Button helpers and the build-time checks for robot_controls.hpp.

#include "main.h"

namespace reaper {

bool held(Button button) { return button != ControllerNames::NONE && master.get_digital(button) == 1; }
bool pressed(Button button) { return button != ControllerNames::NONE && master.get_digital_new_press(button) == 1; }

const char* button_name(Button button) {
  using N = ControllerNames;
  switch (button) {
    case N::L1: return "L1";
    case N::L2: return "L2";
    case N::R1: return "R1";
    case N::R2: return "R2";
    case N::UP: return "Up";
    case N::DOWN: return "Down";
    case N::LEFT: return "Left";
    case N::RIGHT: return "Right";
    case N::X: return "X";
    case N::B: return "B";
    case N::Y: return "Y";
    case N::A: return "A";
    default: return "none";
  }
}

}  // namespace reaper

// ---- Checks on robot_controls.hpp (the build stops with these messages) ----
namespace {
constexpr bool buttons_unique() {
  constexpr Controls c = controls;
  const reaper::Button all[] = {c.LIFT_UP,        c.LIFT_DOWN,      c.LIFT_RETURN,     c.CLAW,
                                c.CLAW_FORWARD,   c.CLAW_REVERSE,   c.AUTO_CLAMP,      c.ROLLER_FORWARD,
                                c.ROLLER_REVERSE, c.ROLLER_TO_COLOR, c.TEST_AUTON_1,   c.TEST_AUTON_2};
  constexpr int n = sizeof(all) / sizeof(all[0]);
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j)
      if (all[i] != Controls::NONE && all[i] == all[j]) return false;
  return true;
}
}  // namespace
static_assert(buttons_unique(), "robot_controls.hpp: two actions use the same button.");
static_assert(controls.CLAW_POWER >= 0 && controls.CLAW_POWER <= 127, "robot_controls.hpp: CLAW_POWER must be 0-127.");
static_assert(controls.ROLLER_POWER >= 0 && controls.ROLLER_POWER <= 127,
              "robot_controls.hpp: ROLLER_POWER must be 0-127.");
static_assert(controls.DEADBAND >= 0 && controls.DEADBAND <= 127, "robot_controls.hpp: DEADBAND must be 0-127.");
static_assert(controls.MIN_OUTPUT >= 0 && controls.MIN_OUTPUT <= 126, "robot_controls.hpp: MIN_OUTPUT must be 0-126.");
static_assert(controls.CURVE >= 0.0 && controls.CURVE <= 1.0, "robot_controls.hpp: CURVE must be 0.0-1.0.");
static_assert(controls.TEST_AUTON_1 != Controls::NONE && controls.TEST_AUTON_2 != Controls::NONE,
              "robot_controls.hpp: the test auton needs two buttons.");
