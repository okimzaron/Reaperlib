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

}  // namespace reaper::verbs
