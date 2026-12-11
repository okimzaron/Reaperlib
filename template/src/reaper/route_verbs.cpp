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
  chassis.wait_until(at.in());
  if (action) action();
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
void follow(std::initializer_list<Spot> spots, bool reverse, int speed, Time timeout) {
  std::vector<Point> points;
  points.reserve(spots.size());
  for (const auto& s : spots) {
    double fx, fy;
    field(s.x, s.y, fx, fy);
    points.push_back({fx, fy});
  }
  chassis.move_path(points, speed, reverse, ms(timeout));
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

void path(std::initializer_list<Spot> spots, int speed, Time timeout) { follow(spots, false, speed, timeout); }
void path_back(std::initializer_list<Spot> spots, int speed, Time timeout) { follow(spots, true, speed, timeout); }

// ---- Mechanisms ----
bool lift_to(const char* preset) { return preset && lift::move_to(std::string(preset)); }
bool lift_wait() { return lift::wait_until_settled(settings::LIFT_WAIT_MS); }

void claw_close() {
  if (robot.claw_piston) robot.claw_piston->set(true);
  if (RobotHardware::CLAW_PORT) claw_motor(auto_clamp::settings::CLOSE_IS_FORWARD ? 1 : -1);
}
void roller_for(Time time, int power) { roller::spin_for(power, static_cast<std::uint32_t>(ms(time))); }
void roller_spin(int power) { roller::spin(power); }
void roller_stop() { roller::stop(); }
bool roller_to_color(Time timeout) { return roller::roll_to_target(static_cast<std::uint32_t>(ms(timeout))); }

void claw_open() {
  if (robot.claw_piston) robot.claw_piston->set(false);
  if (RobotHardware::CLAW_PORT) claw_motor(auto_clamp::settings::CLOSE_IS_FORWARD ? -1 : 1);
}

}  // namespace reaper::verbs
