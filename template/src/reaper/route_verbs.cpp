// [Reaper] Route verbs. See include/reaper/route_verbs.hpp.
#include "main.h"

namespace reaper::verbs {

namespace {
int ms(Time t) { return t.ms() > 0 ? static_cast<int>(t.ms()) : 0; }
}  // namespace

void start_at(Length x, Length y, Angle heading) {
  double px = x.in(), py = y.in(), ph = heading.deg();
  alliance::pose(px, py, ph);
  chassis.pose_set({px, py, ph});
}

void drive(Length distance, int speed, Time timeout) {
  chassis.move_drive(distance.in(), speed, ms(timeout));
  chassis.wait();
}

void drive(Length distance, Length at, const std::function<void()>& action, int speed, Time timeout) {
  chassis.move_drive(distance.in(), speed, ms(timeout));
  if (chassis.wait_until(at.in()) && action) action();
  chassis.wait();
}

void turn_to(Angle heading, int speed, Time timeout) {
  chassis.move_turn_to(alliance::heading(heading.deg()), speed, ms(timeout));
  chassis.wait();
}

void turn_by(Angle amount, int speed, Time timeout) {
  chassis.move_turn_by(alliance::flipped() ? -amount.deg() : amount.deg(), speed, ms(timeout));
  chassis.wait();
}

void swing_left(Angle heading, int speed, Time timeout) {
  chassis.move_swing(alliance::swing(Swing::Left), alliance::heading(heading.deg()), speed, ms(timeout));
  chassis.wait();
}

void swing_right(Angle heading, int speed, Time timeout) {
  chassis.move_swing(alliance::swing(Swing::Right), alliance::heading(heading.deg()), speed, ms(timeout));
  chassis.wait();
}

namespace {
Way side_way(Way way) {  // blue mirrors the field, so left and right swap like the headings do
  if (!alliance::flipped() || way == Way::Shortest || way == Way::Long) return way;
  return way == Way::Left ? Way::Right : Way::Left;
}
}  // namespace

void swing_left(Angle heading, Way way, int speed, Time timeout) {
  chassis.move_swing(alliance::swing(Swing::Left), alliance::heading(heading.deg()), speed, ms(timeout), side_way(way));
  chassis.wait();
}
void swing_right(Angle heading, Way way, int speed, Time timeout) {
  chassis.move_swing(alliance::swing(Swing::Right), alliance::heading(heading.deg()), speed, ms(timeout), side_way(way));
  chassis.wait();
}

void turn_left_to(Angle heading, int speed, Time timeout) {
  chassis.move_turn_to(alliance::heading(heading.deg()), speed, ms(timeout), side_way(Way::Left));
  chassis.wait();
}
void turn_right_to(Angle heading, int speed, Time timeout) {
  chassis.move_turn_to(alliance::heading(heading.deg()), speed, ms(timeout), side_way(Way::Right));
  chassis.wait();
}
void turn_long_to(Angle heading, int speed, Time timeout) {
  chassis.move_turn_to(alliance::heading(heading.deg()), speed, ms(timeout), Way::Long);
  chassis.wait();
}

void arc_left(Angle heading, int other_speed, Way way, int speed, Time timeout) {
  chassis.move_arc(alliance::swing(Swing::Left), alliance::heading(heading.deg()), speed, other_speed, ms(timeout),
                   side_way(way));
  chassis.wait();
}
void arc_right(Angle heading, int other_speed, Way way, int speed, Time timeout) {
  chassis.move_arc(alliance::swing(Swing::Right), alliance::heading(heading.deg()), speed, other_speed, ms(timeout),
                   side_way(way));
  chassis.wait();
}
void arc_left(Angle heading, int other_speed, int speed, Time timeout) {
  arc_left(heading, other_speed, Way::Shortest, speed, timeout);
}
void arc_right(Angle heading, int other_speed, int speed, Time timeout) {
  arc_right(heading, other_speed, Way::Shortest, speed, timeout);
}

void chain() { chassis.chain_next(); }

void push(Time time, int power) {
  chassis.move_raw(power, power);
  pros::delay(ms(time));
  chassis.cancel();
}

void pause(Time time) { pros::delay(ms(time)); }

// ---- Field moves ----
namespace {
void field(Length x, Length y, double& fx, double& fy) {
  double h = 0;
  fx = x.in();
  fy = y.in();
  alliance::pose(fx, fy, h);
}
double field_heading(Angle a) {
  double x = 0, y = 0, h = a.deg();
  alliance::pose(x, y, h);
  return h;
}
void point(Length x, Length y, bool has_heading, Angle heading, bool reverse, int speed, Time timeout) {
  double fx, fy;
  field(x, y, fx, fy);
  if (has_heading)
    chassis.move_drive_to_pose(fx, fy, field_heading(heading), speed, reverse, ms(timeout));
  else
    chassis.move_drive_to(fx, fy, speed, reverse, ms(timeout));
  chassis.wait();
}
// drive_to / back_to with an action: run it once the robot is within `within` of the spot.
void point_then(Length x, Length y, Length within, const std::function<void()>& action, bool reverse, int speed,
                Time timeout) {
  double fx, fy;
  field(x, y, fx, fy);
  chassis.move_drive_to(fx, fy, speed, reverse, ms(timeout));
  auto near = [&] {
    const Pose p = chassis.pose();
    return std::hypot(p.x - fx, p.y - fy) <= within.in();
  };
  bool reached = false;
  while (chassis.moving() && !(reached = near())) pros::delay(LOOP_MS);
  if (reached || near()) {
    if (action) action();
  }
  chassis.wait();
}
std::vector<Point> field_points(std::initializer_list<Spot> spots) {
  std::vector<Point> points;
  points.reserve(spots.size());
  for (const auto& s : spots) {
    double fx, fy;
    field(s.x, s.y, fx, fy);
    points.push_back({fx, fy});
  }
  return points;
}
// Rounds the corners of robot -> spots by cutting each one at 1/4 and 3/4 (Chaikin), keeping both ends.
std::vector<Point> smooth(std::vector<Point> points) {
  if (points.empty()) return points;
  const Pose p = chassis.pose();
  points.insert(points.begin(), Point{p.x, p.y});
  for (int pass = 0; pass < 3 && points.size() >= 3; ++pass) {
    if (2 * points.size() - 3 > static_cast<std::size_t>(drive_settings::MAX_PATH_POINTS)) break;
    std::vector<Point> out{points.front()};
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
      const Point a = points[i], b = points[i + 1];
      if (i > 0) out.push_back({0.75 * a.x + 0.25 * b.x, 0.75 * a.y + 0.25 * b.y});
      if (i + 2 < points.size()) out.push_back({0.25 * a.x + 0.75 * b.x, 0.25 * a.y + 0.75 * b.y});
    }
    out.push_back(points.back());
    points = out;
  }
  points.erase(points.begin());  // the robot's own spot
  return points;
}
void follow(std::initializer_list<Spot> spots, bool reverse, bool round, int at_spot,
            const std::function<void()>& action, int speed, Time timeout) {
  std::vector<Point> points = field_points(spots);
  if (round) points = smooth(points);
  chassis.move_path(points, speed, reverse, ms(timeout));
  if (action && at_spot > 0) {
    while (chassis.moving() && chassis.path_point() < at_spot) pros::delay(LOOP_MS);
    if (chassis.path_point() >= at_spot) action();
  }
  chassis.wait();
}
void claw_motor(int sign) {
  const std::uint32_t until = pros::millis() + settings::CLAW_MS;
  while (pros::millis() < until) {
    lift::claw_driver_update(sign * settings::CLAW_POWER);
    pros::delay(20);
  }
  lift::claw_driver_update(0);
}
}  // namespace

void drive_to(Length x, Length y, Length within, const std::function<void()>& action, int speed, Time timeout) {
  point_then(x, y, within, action, false, speed, timeout);
}
void back_to(Length x, Length y, Length within, const std::function<void()>& action, int speed, Time timeout) {
  point_then(x, y, within, action, true, speed, timeout);
}
void drive_to(Length x, Length y, int speed, Time timeout) { point(x, y, false, Angle{0}, false, speed, timeout); }
void drive_to(Length x, Length y, Angle heading, int speed, Time timeout) {
  point(x, y, true, heading, false, speed, timeout);
}
void back_to(Length x, Length y, int speed, Time timeout) { point(x, y, false, Angle{0}, true, speed, timeout); }
void back_to(Length x, Length y, Angle heading, int speed, Time timeout) {
  point(x, y, true, heading, true, speed, timeout);
}

void face(Length x, Length y, int speed, Time timeout) {
  double fx, fy;
  field(x, y, fx, fy);
  chassis.move_turn_to_point(fx, fy, speed, false, ms(timeout));
  chassis.wait();
}
void face_back(Length x, Length y, int speed, Time timeout) {
  double fx, fy;
  field(x, y, fx, fy);
  chassis.move_turn_to_point(fx, fy, speed, true, ms(timeout));
  chassis.wait();
}

void swing_left_face(Length x, Length y, int speed, Time timeout) {
  double fx, fy;
  field(x, y, fx, fy);
  chassis.move_swing_to_point(alliance::swing(Swing::Left), fx, fy, speed, false, ms(timeout));
  chassis.wait();
}
void swing_right_face(Length x, Length y, int speed, Time timeout) {
  double fx, fy;
  field(x, y, fx, fy);
  chassis.move_swing_to_point(alliance::swing(Swing::Right), fx, fy, speed, false, ms(timeout));
  chassis.wait();
}

void path(std::initializer_list<Spot> spots, int speed, Time timeout) {
  follow(spots, false, false, 0, nullptr, speed, timeout);
}
void path_back(std::initializer_list<Spot> spots, int speed, Time timeout) {
  follow(spots, true, false, 0, nullptr, speed, timeout);
}
void path(std::initializer_list<Spot> spots, int at_spot, const std::function<void()>& action, int speed, Time timeout) {
  follow(spots, false, false, at_spot, action, speed, timeout);
}
void path_back(std::initializer_list<Spot> spots, int at_spot, const std::function<void()>& action, int speed,
               Time timeout) {
  follow(spots, true, false, at_spot, action, speed, timeout);
}
void curve(std::initializer_list<Spot> spots, int speed, Time timeout) {
  follow(spots, false, true, 0, nullptr, speed, timeout);
}
void curve_back(std::initializer_list<Spot> spots, int speed, Time timeout) {
  follow(spots, true, true, 0, nullptr, speed, timeout);
}

// ---- Mechanisms ----
bool lift_to(const char* preset) { return preset && lift::move_to(std::string(preset)); }
bool lift_wait() { return lift::wait_until_settled(settings::LIFT_WAIT_MS); }

void claw_close() {
  if (robot.claw_piston) robot.claw_piston->set(true);
  if (hardware.CLAW_MOTOR) claw_motor(auto_clamp::settings::CLOSE_IS_FORWARD ? 1 : -1);
}
void roller_for(Time time, int power) { roller::spin_for(power, static_cast<std::uint32_t>(ms(time))); }
void roller_spin(int power) { roller::spin(power); }
void roller_stop() { roller::stop(); }
bool roller_to_color(Time timeout) { return roller::roll_to_target(static_cast<std::uint32_t>(ms(timeout))); }

void claw_open() {
  if (robot.claw_piston) robot.claw_piston->set(false);
  if (hardware.CLAW_MOTOR) claw_motor(auto_clamp::settings::CLOSE_IS_FORWARD ? -1 : 1);
}

}  // namespace reaper::verbs
