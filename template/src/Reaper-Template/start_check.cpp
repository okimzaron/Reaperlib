// [Reaper] Start-position check task. See start_check.hpp.
//
// Threading: the task owns the sensor history. The result is copied in and out under a short lock (never
// held across a delay or a device call), so the brain screen, the controller task and autonomous() can all
// read it.

#include "Reaper-Template/start_check.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "main.h"
#include "Reaper-Template/alliance.hpp"
#include "Reaper-Template/field_settings.hpp"
#include "Reaper-Template/lock.hpp"
#include "pros/distance.h"

namespace start_check {
namespace {
namespace fs = field_settings;

localization::Config config;
pros::task_t worker = nullptr;
ez::Lock<pros::Mutex> mutex;
Status latest;

// Median of the last few readings per sensor: one bad reading can't move the result.
constexpr int SAMPLES = 5;
std::array<std::array<double, SAMPLES>, 4> history{};
int head = 0;

// Same rules as localization's reader: inches, or -1 for no usable reading.
double read(int i) {
  const int port = config.sensors[i].port;
  if (port < 1 || port > 21) return -1;
  const auto mm = pros::c::distance_get(port);
  if (mm <= 0 || mm > 2000) return -1;
  if (config.min_confidence > 0 && mm > 200) {
    const auto confidence = pros::c::distance_get_confidence(port);
    if (confidence == PROS_ERR || confidence < config.min_confidence) return -1;
  }
  return mm / 25.4;
}

double median(const std::array<double, SAMPLES>& h) {
  double good[SAMPLES];
  int n = 0;
  for (double v : h)
    if (v >= 0) good[n++] = v;
  if (n < 3) return -1;  // mostly failing: don't trust it
  std::sort(good, good + n);
  return n % 2 ? good[n / 2] : (good[n / 2 - 1] + good[n / 2]) / 2;
}

bool any_sensor() {
  for (const auto& m : config.sensors)
    if (m.port) return true;
  return false;
}

// The selected route's start pose, flipped for blue on a mirrored field.
bool route_start(Pose& out) {
  const ez::Auton* route = ez::as::auton_selector.selected_auton();
  if (!route || !route->has_start) return false;
  out = {route->start.x, route->start.y, route->start.theta};
  alliance::pose(out.x, out.y, out.theta);
  return true;
}

bool same_pose(const Pose& a, const Pose& b) {
  return std::fabs(a.x - b.x) < 1e-6 && std::fabs(a.y - b.y) < 1e-6 && std::fabs(a.theta - b.theta) < 1e-6;
}

bool drive_still() {
  return std::abs(chassis.drive_velocity_left()) < 5 && std::abs(chassis.drive_velocity_right()) < 5;
}

void controller_lines(const Status& s, char (&l)[3][16]) {
  const char side = s.move.right_in >= 0 ? 'R' : 'L';
  const char along = s.move.forward_in >= 0 ? 'F' : 'B';
  if (s.state == State::CantSee) {
    std::snprintf(l[0], 16, "START: ?");
    std::snprintf(l[1], 16, "no walls seen");
    std::snprintf(l[2], 16, "check sensors");
    return;
  }
  std::snprintf(l[0], 16, "%s", s.state == State::Placed ? "START: PLACED" : "START: MOVE");
  if (s.state == State::Placed)
    std::snprintf(l[1], 16, "off %.1f in", s.off_in);
  else
    std::snprintf(l[1], 16, "%c%.1f %c%.1f in", side, std::fabs(s.move.right_in), along,
                  std::fabs(s.move.forward_in));
  if (!s.theta)
    std::snprintf(l[2], 16, "heading: n/a");
  else if (std::fabs(s.move.turn_deg) <= fs::START_OK_HEADING_DEG)
    std::snprintf(l[2], 16, "heading ok");
  else
    std::snprintf(l[2], 16, "turn %s %.1f", s.move.turn_deg > 0 ? "CW" : "CCW", std::fabs(s.move.turn_deg));
}

void run(void*) {
  for (auto& h : history) h.fill(-1);
  bool was_showing = false;
  bool placed = false;  // with a little hysteresis, so the rumble doesn't repeat on the edge
  while (true) {
    for (int i = 0; i < 4; ++i) history[i][head] = read(i);
    head = (head + 1) % SAMPLES;

    // Nothing to do while a route (or a test auton / auto-tune) is moving the robot.
    const bool busy =
        pros::competition::is_autonomous() || ez::as::auton_selector.running() || autotune::running();
    if (!busy) {
      Status s;
      s.ms = pros::millis();
      Pose expected;
      if (!fs::START_CHECK) {
        s.state = State::Off;
      } else if (!route_start(expected)) {
        s.state = State::NoRoute;
      } else if (!any_sensor()) {
        s.state = State::NoSensors;
        s.expected = expected;
      } else {
        s.expected = expected;
        std::array<double, 4> readings;
        for (int i = 0; i < 4; ++i) readings[i] = median(history[i]);
        Limits lim;
        lim.heading_trust_deg = fs::START_HEADING_TRUST_DEG;
        const Fix fix = measure(config, expected, readings, lim);
        if (!fix.valid) {
          s.state = State::CantSee;
        } else {
          s.measured = fix.pose;
          s.x = fix.x;
          s.y = fix.y;
          s.theta = fix.theta;
          s.move = guidance(expected, fix.pose);
          s.off_in = std::hypot(s.move.right_in, s.move.forward_in);
          const double grow = placed ? 1.5 : 1.0;
          placed = s.off_in <= fs::START_OK_DISTANCE_IN * grow &&
                   (!s.theta || std::fabs(s.move.turn_deg) <= fs::START_OK_HEADING_DEG * grow);
          s.state = placed ? State::Placed : State::Adjust;
        }
      }
      if (s.state != State::Placed) placed = false;
      {
        ez::KillSafeGuard<pros::Mutex> guard(mutex);
        latest = s;
      }

      // Controller: always while waiting for a match; at practice only while the robot is being placed.
      const bool measured = s.state == State::Adjust || s.state == State::Placed;
      const bool match_wait = pros::competition::is_connected() && pros::competition::is_disabled();
      const bool placing = !pros::competition::is_connected() && measured && drive_still() &&
                           s.off_in <= fs::START_PLACING_RANGE_IN;
      const bool show = fs::START_CHECK && fs::START_CONTROLLER_GUIDANCE &&
                        (match_wait ? (measured || s.state == State::CantSee) : placing);
      if (show) {
        char lines[3][16];
        controller_lines(s, lines);
        controller_ui::override_set(lines[0], lines[1], lines[2], 400);
      }
      static State last_shown = State::Off;
      if (show && was_showing && s.state == State::Placed && last_shown == State::Adjust &&
          fs::START_RUMBLE_WHEN_PLACED)
        controller_ui::rumble(".");
      last_shown = show ? s.state : State::Off;
      was_showing = show;
    }
    pros::delay(50);
  }
}
}  // namespace

bool start(const localization::Config& requested) {
  if (worker) return true;
  config = requested;
  worker = pros::c::task_create(run, nullptr, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT,
                                "Reaper Start Check");
  return worker != nullptr;
}

Status status() {
  ez::KillSafeGuard<pros::Mutex> guard(mutex);
  return latest;
}

void describe(const Status& s, char* out, unsigned size) {
  if (!out || size == 0) return;
  const char side = s.move.right_in >= 0 ? 'R' : 'L';
  const char along = s.move.forward_in >= 0 ? 'F' : 'B';
  char turn[32] = "";
  if (s.theta && std::fabs(s.move.turn_deg) > fs::START_OK_HEADING_DEG)
    std::snprintf(turn, sizeof(turn), "  turn %s %.1f", s.move.turn_deg > 0 ? "CW" : "CCW",
                  std::fabs(s.move.turn_deg));
  const char* only = s.x && !s.y ? " (X only)" : (!s.x && s.y ? " (Y only)" : "");
  switch (s.state) {
    case State::Off: std::snprintf(out, size, "START  check off"); break;
    case State::NoRoute: std::snprintf(out, size, "START  no start pose on this route"); break;
    case State::NoSensors: std::snprintf(out, size, "START  no distance sensors"); break;
    case State::CantSee: std::snprintf(out, size, "START  can't see the walls (robot far off?)"); break;
    case State::Adjust:
      std::snprintf(out, size, "START  move %c %.1f  %c %.1f in%s%s", side, std::fabs(s.move.right_in), along,
                    std::fabs(s.move.forward_in), turn, only);
      break;
    case State::Placed: std::snprintf(out, size, "START  placed (%.1f in off)%s", s.off_in, only); break;
  }
}

void apply_at_auton_start() {
  Pose expected;
  if (!route_start(expected)) {
    chassis.odom_xyt_set(0.0, 0.0, 0.0);
    return;
  }
  Pose use = expected;
  const Status s = status();
  const bool fresh = s.ms != 0 && pros::millis() - s.ms < 500 && same_pose(s.expected, expected);
  if (fs::START_CHECK && fresh && (s.state == State::Adjust || s.state == State::Placed)) {
    const double turn = s.theta ? std::fabs(s.move.turn_deg) : 0.0;
    if (!fs::START_AUTO_CORRECT) {
      if (s.state == State::Adjust) printf("[Start] robot was %.1f in off the start pose (auto-correct is off)\n", s.off_in);
    } else if (s.off_in <= fs::START_MAX_CORRECT_IN && turn <= fs::START_MAX_CORRECT_DEG) {
      use = s.measured;
      printf("[Start] corrected for placement: %.2f in, %.1f deg off the start pose\n", s.off_in, turn);
    } else {
      printf("[Start] robot was %.1f in / %.1f deg off: too far to correct, using the route's start pose\n",
             s.off_in, turn);
    }
  } else if (fs::START_CHECK && fresh && s.state == State::CantSee) {
    printf("[Start] the sensors couldn't confirm the placement; using the route's start pose\n");
  }
  chassis.odom_xyt_set(use.x, use.y, use.theta);
  // The first straight drive holds the heading the route meant, so a robot placed a little crooked
  // straightens out instead of carrying the error.
  chassis.headingPID.target_set(expected.theta);
}

}  // namespace start_check
