#pragma once

// [Reaper] The route list: match and skills routes, which one is picked, and running it.
#include <functional>
#include <string>
#include <vector>

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
namespace reaper::routes::settings {
inline constexpr int MAX_MATCH = 15;  // the dashboard shows a 5 x 3 grid
inline constexpr int MAX_SKILLS = 3;
}  // namespace reaper::routes::settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
namespace reaper {

// Where a route starts: inches from the field centre (+X right, +Y away from the audience) and the heading
// in degrees clockwise from +Y, written for red. autonomous() puts odometry there before the route runs.
struct StartPose {
  double x = 0, y = 0, theta = 0;
};

struct Route {
  std::string name, description;
  std::function<void()> run;
  bool has_start = false;
  StartPose start;

  Route() = default;
  Route(std::string name, std::string description, std::function<void()> run);
  // {"Match 01", "Left side", {-36, -60, 0}, [] { ... }}
  Route(std::string name, std::string description, StartPose start, std::function<void()> run);
};

namespace routes {

void set(std::vector<Route> match, std::vector<Route> skills);  // once, in register_routes()

int match_count();
int skills_count();
const Route* match(int i);   // nullptr if out of range
const Route* skills(int i);

// The picked route. Picking is ignored while a route runs or a field controller has the robot enabled.
bool is_skills();
int picked();                // index inside its own list (match or skills)
void pick(bool skills, int i);
const Route* selected();     // nullptr if nothing is registered
bool can_pick();

void run_selected();         // runs the picked route; running() is true until it returns
bool running();
void running_set(bool on);   // the test-auton runner clears this if it stops a route early

unsigned revision();         // goes up whenever the list, the pick or running changes (for the screen)

}  // namespace routes
}  // namespace reaper

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// The lists are filled once at start-up and never change after, so reading them needs no lock. The pick and
// the running flag are atomics, because the screen, the controller and the auton task all read them.
// Nothing is saved: the robot boots on Match 01 every time, so you pick on the brain before each match.
