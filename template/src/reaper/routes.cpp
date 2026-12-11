// [Reaper] The route list. See include/reaper/routes.hpp.
#include "reaper/routes.hpp"

#include <algorithm>
#include <atomic>

#include "pros/misc.hpp"

namespace reaper {

Route::Route(std::string n, std::string d, std::function<void()> r)
    : name(std::move(n)), description(std::move(d)), run(std::move(r)) {}

Route::Route(std::string n, std::string d, StartPose s, std::function<void()> r)
    : name(std::move(n)), description(std::move(d)), run(std::move(r)), has_start(true), start(s) {}

namespace routes {
namespace {
std::vector<Route> match_list, skills_list;
std::atomic<bool> skills_picked{false};
std::atomic<int> picked_index{0};
std::atomic<bool> is_running{false};
std::atomic<unsigned> rev{0};

const Route* at(const std::vector<Route>& list, int i) {
  return i >= 0 && i < static_cast<int>(list.size()) ? &list[i] : nullptr;
}
}  // namespace

void set(std::vector<Route> match, std::vector<Route> skills) {
  if (match.size() > settings::MAX_MATCH) match.resize(settings::MAX_MATCH);
  if (skills.size() > settings::MAX_SKILLS) skills.resize(settings::MAX_SKILLS);
  match_list = std::move(match);
  skills_list = std::move(skills);
  skills_picked = match_list.empty() && !skills_list.empty();
  picked_index = 0;
  ++rev;
}

int match_count() { return static_cast<int>(match_list.size()); }
int skills_count() { return static_cast<int>(skills_list.size()); }
const Route* match(int i) { return at(match_list, i); }
const Route* skills(int i) { return at(skills_list, i); }

bool is_skills() { return skills_picked; }
int picked() { return picked_index; }

bool can_pick() {
  return !is_running && !(pros::competition::is_connected() && !pros::competition::is_disabled());
}

void pick(bool use_skills, int i) {
  if (!can_pick()) return;
  const int count = use_skills ? skills_count() : match_count();
  if (count <= 0) return;
  skills_picked = use_skills;
  picked_index = std::clamp(i, 0, count - 1);
  ++rev;
}

const Route* selected() { return skills_picked ? skills(picked_index) : match(picked_index); }

void run_selected() {
  const Route* route = selected();
  running_set(true);
  if (route && route->run) route->run();
  running_set(false);
}

bool running() { return is_running; }
void running_set(bool on) {
  is_running = on;
  ++rev;
}

unsigned revision() { return rev; }

}  // namespace routes
}  // namespace reaper
