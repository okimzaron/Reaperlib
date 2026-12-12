// [Reaper] The drivetrain. See include/reaper/drive.hpp.

#include "reaper/drive.hpp"
#include <algorithm>
#include <cmath>

#include "reaper/lock.hpp"

namespace reaper {

namespace {
using Hold = KillSafeGuard<pros::Mutex>;
constexpr double PI = 3.14159265358979323846;
constexpr double DEG = PI / 180.0;


std::vector<pros::Motor> make_motors(const std::vector<int>& ports) {
  std::vector<pros::Motor> motors;
  for (int port : ports)
    if (port != 0) motors.emplace_back(static_cast<std::int8_t>(port));
  return motors;
}

bool usable(double v) { return std::isfinite(v); }  // PROS reports a failed read as infinity

int index(Move m) { return static_cast<int>(m); }
}  // namespace

// ---------------------------------------------------------------------------------------------------------
// Tracking wheel
// ---------------------------------------------------------------------------------------------------------
Tracker::Tracker(Type type, int smart_port, std::array<int, 2> adi, double diameter, double offset, double ratio)
    : inches_per_degree_(PI * diameter / 360.0 * ratio), offset_(std::isfinite(offset) ? offset : 0.0) {
  switch (type) {
    case Type::Rotation:
      rotation_ = std::make_unique<pros::Rotation>(static_cast<std::int8_t>(smart_port));
      break;
    case Type::ExpanderADI:
      encoder_ = std::make_unique<pros::adi::Encoder>(
          pros::adi::ext_adi_port_tuple_t{static_cast<std::uint8_t>(smart_port), static_cast<std::uint8_t>(adi[0]),
                                          static_cast<std::uint8_t>(adi[1])});
      break;
    case Type::ADI:
    default:
      encoder_ = std::make_unique<pros::adi::Encoder>(static_cast<std::uint8_t>(adi[0]),
                                                      static_cast<std::uint8_t>(adi[1]));
      break;
  }
}

double Tracker::inches() {
  if (rotation_) {
    const std::int32_t centideg = rotation_->get_position();
    return centideg == PROS_ERR ? NAN : centideg / 100.0 * inches_per_degree_;
  }
  if (encoder_) {
    const std::int32_t deg = encoder_->get_value();
    return deg == PROS_ERR ? NAN : deg * inches_per_degree_;
  }
  return NAN;
}

// ---------------------------------------------------------------------------------------------------------
// Start-up
// ---------------------------------------------------------------------------------------------------------
Drive::Drive(const std::vector<int>& left_ports, const std::vector<int>& right_ports,
             const std::vector<int>& imu_ports, double wheel_diameter, double wheel_rpm, double track_width)
    : left_(make_motors(left_ports)),
      right_(make_motors(right_ports)),
      wheel_diameter_(wheel_diameter),
      wheel_rpm_(wheel_rpm),
      track_width_(track_width > 0 ? track_width : 0) {
  for (int port : imu_ports)
    if (port != 0 && imus_.size() < 2) imus_.push_back(std::make_unique<pros::Imu>(static_cast<std::int8_t>(port)));
  imu_offset_.assign(imus_.size(), 0.0);
  imu_raw_.assign(imus_.size(), NAN);
  imu_good_.assign(imus_.size(), 0);
  imu_prev_.assign(imus_.size(), NAN);
  imu_disagree_.assign(imus_.size(), 0.0);
}

void Drive::trackers_set(Tracker* vertical, Tracker* vertical_2, Tracker* horizontal) {
  // The forward maths only needs each vertical wheel's offset; keep the further-left one first.
  if (!vertical) std::swap(vertical, vertical_2);
  if (vertical && vertical_2 && vertical_2->offset() < vertical->offset()) std::swap(vertical, vertical_2);
  if (vertical && !vertical_2 && vertical->offset() > 0) {
    left_tracker_ = nullptr;
    right_tracker_ = vertical;
  } else {
    left_tracker_ = vertical;
    right_tracker_ = vertical_2;
  }
  horizontal_tracker_ = horizontal;
}

bool Drive::initialize() {
  if (task_) return imu_ok_;

  // Motor degrees -> inches. The cartridge says how fast the motor shaft spins; wheel_rpm says the wheel.
  auto ratios = [this](std::vector<pros::Motor>& motors) {
    std::vector<double> out;
    for (auto& m : motors) {
      m.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
      const auto gear = m.get_gearing();
      const double cartridge = gear == pros::MotorGears::red ? 100 : gear == pros::MotorGears::green ? 200 : 600;
      out.push_back(wheel_rpm_ / cartridge * PI * wheel_diameter_ / 360.0);
    }
    return out;
  };
  left_ratio_ = ratios(left_);
  right_ratio_ = ratios(right_);

  // Calibrate every IMU at once, then start at heading 0.
  for (auto& imu : imus_) imu->reset(false);
  const std::uint32_t begun = pros::millis();
  pros::delay(100);  // the "calibrating" flag takes a moment to come on
  auto calibrating = [this] {
    for (auto& imu : imus_)
      if (imu->is_calibrating()) return true;
    return false;
  };
  while (calibrating() && pros::millis() - begun < drive_settings::IMU_CALIBRATE_MS) pros::delay(LOOP_MS);
  for (std::size_t i = 0; i < imus_.size(); ++i) {
    const double raw = imus_[i]->get_rotation();
    if (usable(raw) && !imus_[i]->is_calibrating()) {
      imu_raw_[i] = raw;
      imu_prev_[i] = raw;
      imu_good_[i] = drive_settings::IMU_REACQUIRE_LOOPS;
      imu_offset_[i] = -raw;
      if (imu_active_ < 0) imu_active_ = static_cast<int>(i);
    }
  }
  imu_ok_ = imu_active_ >= 0;
  source_ = imu_ok_ ? HeadingSource::Imu : HeadingSource::None;

  task_ = std::make_unique<pros::Task>([this] { loop(); }, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT,
                                       "Reaper Drive");
  return imu_ok_;
}

// ---------------------------------------------------------------------------------------------------------
// Driver control
// ---------------------------------------------------------------------------------------------------------
double Drive::shape(double stick, const DriverConfig& c) {
  const double size = std::fabs(stick);
  if (size < c.deadband || size == 0) return 0;
  const double sign = stick > 0 ? 1 : -1;

  // How far past the deadband the stick is, 0..1.
  const double deadband = std::clamp(c.deadband, 0, 126);
  const double x = (std::min(size, 127.0) - deadband) / (127.0 - deadband);
  const double curve = std::clamp(c.curve, 0.0, 1.0);
  const double curved = x * ((1 - curve) + curve * x * x);  // still 0..1, and 1 stays 1

  const double min = std::clamp(c.min_output, 0, 126);
  return sign * (min + curved * (127 - min));
}

void Drive::driver(pros::Controller& controller, const DriverConfig& c) {
  const double ly = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
  const double lx = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);
  const double ry = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
  const double rx = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

  double left = 0, right = 0;
  if (c.style == DriveStyle::Tank) {
    left = shape(ly, c);
    right = shape(ry, c);
  } else {
    double forward = 0, turn = 0;
    switch (c.style) {
      case DriveStyle::SingleArcade:        forward = ly; turn = lx; break;
      case DriveStyle::FlippedSplitArcade:  forward = ry; turn = lx; break;
      case DriveStyle::FlippedSingleArcade: forward = ry; turn = rx; break;
      case DriveStyle::SplitArcade:
      default:                              forward = ly; turn = rx; break;
    }
    forward = shape(forward, c);
    turn = shape(turn, c);
    left = forward + turn;
    right = forward - turn;
    const double biggest = std::max(std::fabs(left), std::fabs(right));
    if (biggest > 127) {
      left *= 127 / biggest;
      right *= 127 / biggest;
    }
  }

  const double cap = speed_max_ / 127.0;
  set(left * cap, right * cap);
}

void Drive::driver_speed_max_set(int max) { speed_max_ = std::clamp(max, 0, 127); }

// ---------------------------------------------------------------------------------------------------------
// Motors
// ---------------------------------------------------------------------------------------------------------
void Drive::set(double left, double right) {
  const auto l = static_cast<std::int32_t>(std::lround(std::clamp(left, -127.0, 127.0)));
  const auto r = static_cast<std::int32_t>(std::lround(std::clamp(right, -127.0, 127.0)));
  for (auto& m : left_) m.move(l);
  for (auto& m : right_) m.move(r);
}

void Drive::brake_set(pros::motor_brake_mode_e_t mode) {
  brake_ = mode;
  for (auto& m : left_) m.set_brake_mode(mode);
  for (auto& m : right_) m.set_brake_mode(mode);
}

// ---------------------------------------------------------------------------------------------------------
// Sensors and odometry
// ---------------------------------------------------------------------------------------------------------
double Drive::side_inches(std::vector<pros::Motor>& motors, const std::vector<double>& ratio) {
  double sum = 0;
  int n = 0;
  for (std::size_t i = 0; i < motors.size() && i < ratio.size(); ++i) {
    const double deg = motors[i].get_position();
    if (!usable(deg)) return NAN;  // never change the encoder average membership mid-delta
    sum += deg * ratio[i];
    ++n;
  }
  return n ? sum / n : NAN;
}

void Drive::loop() {
  std::uint32_t wake = pros::millis();
  while (true) {
    step();
    pros::Task::delay_until(&wake, LOOP_MS);
  }
}

void Drive::step() {
  // 1. Read every device (outside the lock: device calls can block).
  const bool trackers = left_tracker_ || right_tracker_;
  double l = trackers ? (left_tracker_ ? left_tracker_->inches() : NAN) : side_inches(left_, left_ratio_);
  double r = trackers ? (right_tracker_ ? right_tracker_->inches() : NAN) : side_inches(right_, right_ratio_);
  const double side = horizontal_tracker_ ? horizontal_tracker_->inches() : NAN;
  // IMUs (at most two: a fixed array, no allocation per loop). Each is also asked whether it is calibrating: a
  // rebooted IMU can give finite numbers before it is ready.
  const std::size_t n_imu = std::min<std::size_t>(imus_.size(), 2);
  std::array<double, 2> raws{NAN, NAN};
  std::array<bool, 2> calibrating{false, false};
  for (std::size_t i = 0; i < n_imu; ++i) {
    raws[i] = imus_[i]->get_rotation();
    if (usable(raws[i])) calibrating[i] = imus_[i]->is_calibrating();
  }
  // How far an IMU may honestly move since the last loop: its top rate times the real time between loops (at
  // least one LOOP_MS, at most 250 ms), so a late loop during a fast turn isn't mistaken for a junk reading.
  const std::uint32_t now_ms = pros::millis();
  const double dt_s = std::clamp((last_step_ms_ ? now_ms - last_step_ms_ : LOOP_MS) / 1000.0, LOOP_MS / 1000.0, 0.25);
  last_step_ms_ = now_ms;
  const double max_step = drive_settings::IMU_MAX_RATE_DPS * dt_s;
  // Drive-motor travel, so the heading can fall back to the drive when trackers can't measure both sides.
  const double ml = trackers ? side_inches(left_, left_ratio_) : l;
  const double mr = trackers ? side_inches(right_, right_ratio_) : r;
  const double lrpm = left_.empty() ? 0 : left_.front().get_actual_velocity();
  const double rrpm = right_.empty() ? 0 : right_.front().get_actual_velocity();
  double volts = 0;
  if (battery_on_) volts = pros::c::battery_get_voltage() / 1000.0;

  bool write = false;
  double write_left = 0, write_right = 0;
  {
    Hold lock(lock_);

    // 2. Heading source, part 1: drop the active IMU on its first bad reading (failed read, calibrating, or a jump
    // no robot can make in one loop, e.g. a reboot to a new zero) and fall over to a spare that has been proven
    // (read well and agreed with the heading for IMU_REACQUIRE_LOOPS loops). No jump: the spare is offset so it
    // continues from the last heading.
    for (std::size_t i = 0; i < n_imu; ++i) imu_raw_[i] = raws[i];
    const auto implausible = [&](int i) {
      if (!usable(imu_prev_[i])) return false;
      const double delta = raws[i] - imu_prev_[i];
      const bool reversal = dt_s <= 0.015 && std::fabs(previous_yaw_rate_) > 100.0 &&
          delta * previous_yaw_rate_ < 0 && std::fabs(delta) > drive_settings::IMU_REVERSAL_DPS * dt_s;
      return std::fabs(delta) > max_step || reversal;
    };
    if (imu_active_ >= 0 &&
        (!usable(raws[imu_active_]) || calibrating[imu_active_] ||
         implausible(imu_active_))) {
      // A plain failed read (not calibrating, not a jump) may be a comms gap: the IMU keeps integrating, so
      // if it comes back soon and continuous, its old offset is still right. Anything else is a fresh start.
      const bool plain_gap = !usable(raws[imu_active_]) && usable(imu_prev_[imu_active_]);
      gap_imu_ = plain_gap ? imu_active_ : -1;
      gap_raw_ = plain_gap ? imu_prev_[imu_active_] : 0;
      gap_start_ms_ = now_ms;
      gap_back_ = false;
      gap_lost_ref_ = !lost_reference_;
      imu_good_[imu_active_] = 0;
      imu_disagree_[imu_active_] = 0;
      imu_active_ = -1;
      for (std::size_t i = 0; i < n_imu; ++i)
        if (imu_good_[i] >= drive_settings::IMU_REACQUIRE_LOOPS && usable(raws[i]) && !calibrating[i] &&
            usable(imu_prev_[i]) && !implausible(i) &&
            std::fabs(imu_disagree_[i]) <= drive_settings::IMU_AGREE_DEG) {
          imu_active_ = static_cast<int>(i);
          imu_offset_[i] = last_heading_ - raws[i];
          gap_imu_ = -1;
          break;
        }
    }

    // Each side's sideways position (+ = right of the turning centre). With trackers, only the sides that have one
    // are used; without any, the drive motors are used and sit half the track width either side.
    const double xl = left_tracker_ ? left_tracker_->offset() : -track_width_ / 2;
    const double xr = right_tracker_ ? right_tracker_->offset() : track_width_ / 2;
    // Only consecutive real samples form a delta. A held reading is display-only.
    const bool left_ok = usable(l), right_ok = usable(r);
    const bool left_delta = left_ok && valid_left_, right_delta = right_ok && valid_right_;
    valid_left_ = left_ok;
    valid_right_ = right_ok;
    if (!left_ok) l = last_left_;
    if (!usable(r)) r = last_right_;
    if (!have_last_) {
      last_left_ = l;
      last_right_ = r;
      have_last_ = true;
    }
    const double dl = left_delta ? l - last_left_ : 0, dr = right_delta ? r - last_right_ : 0;
    last_left_ = l;
    last_right_ = r;
    left_in_ = l;
    right_in_ = r;
    left_rpm_ = lrpm;
    right_rpm_ = rrpm;
    // Horizontal wheel this loop (same rule: only two real readings in a row make a delta).
    const bool side_ok = usable(side), side_delta = side_ok && valid_side_;
    const double ds = side_delta ? side - last_side_ : 0;
    valid_side_ = side_ok;
    if (side_ok) last_side_ = side_in_ = side;

    // Motor travel this loop (wheel-heading fallback when trackers can't measure both sides).
    double mdl = 0, mdr = 0;
    const bool motors_ok = usable(ml) && usable(mr);
    const bool motor_delta = motors_ok && have_motor_last_;
    if (!motors_ok) have_motor_last_ = false;
    if (motors_ok) {
      if (!have_motor_last_) {
        last_ml_ = ml;
        last_mr_ = mr;
        have_motor_last_ = true;
      }
      mdl = ml - last_ml_;
      mdr = mr - last_mr_;
      last_ml_ = ml;
      last_mr_ = mr;
    }

    // Heading source, part 2: IMU, else wheels (only when BOTH sides are measured), else frozen (None).
    const bool had_heading = source_ != HeadingSource::None;
    double heading = last_heading_;
    if (imu_active_ >= 0) {
      imu_heading_ = raws[imu_active_] + imu_offset_[imu_active_];
      heading = imu_heading_;
      source_ = HeadingSource::Imu;
    } else {
      imu_heading_ = NAN;
      if (left_tracker_ && right_tracker_ && left_delta && right_delta && xr - xl > 0.1) {
        heading = last_heading_ + (dl - dr) / (xr - xl) / DEG;
        source_ = HeadingSource::Wheels;
      } else if (track_width_ > 0.1 && motor_delta) {
        heading = last_heading_ + (mdl - mdr) / track_width_ / DEG;
        source_ = HeadingSource::Wheels;
      } else {
        source_ = HeadingSource::None;
      }
    }
    if (source_ == HeadingSource::None && (had_heading || m_.mode != Mode::Idle)) lost_reference_ = true;
    wheel_heading_ = heading;  // kept in step, so any fallback continues from the last good heading

    // Heading source, part 3: watch every IMU that isn't in use. It is proven once it has read well (finite,
    // not calibrating, no impossible jumps) for IMU_REACQUIRE_LOOPS loops and turned the same way as the
    // current heading (smoothed difference under IMU_AGREE_DEG). With nothing to compare against (heading
    // frozen) only the first two checks apply.
    const double dref = heading - last_heading_;
    for (std::size_t i = 0; i < n_imu; ++i) {
      if (static_cast<int>(i) == imu_active_) {
        imu_prev_[i] = raws[i];
        continue;
      }
      const bool fine = usable(raws[i]) && !calibrating[i];
      const double step = fine && usable(imu_prev_[i]) ? raws[i] - imu_prev_[i] : 0.0;
      if (!fine || implausible(i)) {
        imu_good_[i] = 0;
        imu_disagree_[i] = 0;
      } else {
        if (imu_good_[i] > 0 && source_ != HeadingSource::None)
          imu_disagree_[i] = imu_disagree_[i] * 0.98 + (step - dref);  // about a 0.5 s memory
        imu_good_[i] = std::min(imu_good_[i] + 1, 1 << 20);
      }
      imu_prev_[i] = raws[i];
    }
    bool restored = false;
    if (gap_imu_ >= 0 && imu_active_ < 0) {
      const int g = gap_imu_;
      const double gap_s = (now_ms - gap_start_ms_) / 1000.0;
      if (calibrating[g] || source_ != HeadingSource::None) {
        // It rebooted (new zero, old offset wrong), or there is another heading source to check it against: then
        // the normal path (IMU_REACQUIRE_LOOPS + agreement) brings it back. The fast path is only for when
        // nothing else measures heading, which is when waiting would cost the rest of the route.
        gap_imu_ = -1;
      } else if (!gap_back_) {
        if (usable(raws[g])) {
          // First answer after the gap: soon enough to rule out a reboot, and no further than it could have turned.
          if (gap_s * 1000 <= drive_settings::IMU_GAP_MS &&
              std::fabs(raws[g] - gap_raw_) <= drive_settings::IMU_MAX_RATE_DPS * std::max(gap_s, dt_s))
            gap_back_ = true;
          else
            gap_imu_ = -1;
        } else if (gap_s * 1000 > drive_settings::IMU_GAP_MS) {
          gap_imu_ = -1;
        }
      }
      if (gap_imu_ >= 0 && gap_back_ && imu_good_[g] >= drive_settings::IMU_GAP_LOOPS) {
        imu_active_ = g;  // same session: keep its offset, so the turn made during the gap is counted
        heading = raws[g] + imu_offset_[g];
        imu_heading_ = heading;
        source_ = HeadingSource::Imu;
        if (gap_lost_ref_) lost_reference_ = false;
        restored = true;
        gap_imu_ = -1;
      }
    }
    if (imu_active_ < 0)
      for (std::size_t i = 0; i < n_imu; ++i)
        if (imu_good_[i] >= drive_settings::IMU_REACQUIRE_LOOPS &&
            std::fabs(imu_disagree_[i]) <= drive_settings::IMU_AGREE_DEG) {
          imu_active_ = static_cast<int>(i);
          imu_offset_[i] = heading - raws[i];
          imu_heading_ = heading;
          source_ = HeadingSource::Imu;
          break;
        }
    imu_ok_ = imu_active_ >= 0;
    // (after a gap restore the heading steps by the turn made during the gap: that's not a yaw rate)
    previous_yaw_rate_ = restored ? 0 : (heading - last_heading_) / dt_s;
    const double dtheta = (heading - last_heading_) * DEG;

    // 3. Centre arc -> chord -> field X/Y.
    const bool use_l = left_delta, use_r = right_delta;
    double arc = 0;
    int n = 0;
    if (use_l) { arc += dl + xl * dtheta; ++n; }
    if (use_r) { arc += dr + xr * dtheta; ++n; }
    arc = n ? arc / n : (motor_delta ? (mdl + mdr) / 2 : 0);
    // Sideways: what the horizontal wheel rolled, minus what turning alone rolls a wheel that far from the centre.
    const double slide = side_delta ? ds - horizontal_tracker_->offset() * dtheta : 0;
    const bool straight = std::fabs(dtheta) < 1e-9;  // arc -> chord
    const double forward = straight ? arc : 2 * std::sin(dtheta / 2) * arc / dtheta;
    const double sideways = straight ? slide : 2 * std::sin(dtheta / 2) * slide / dtheta;
    const double mid = (last_heading_ * DEG) + dtheta / 2;
    const double dx = forward * std::sin(mid) + sideways * std::cos(mid);
    const double dy = forward * std::cos(mid) - sideways * std::sin(mid);
    pose_.x += dx;
    pose_.y += dy;
    pose_.theta = heading;
    motion_x_ += dx;
    motion_y_ += dy;
    travel_ += arc;
    last_heading_ = heading;

    if (battery_on_ && volts > 5.0)
      battery_volts_ = battery_volts_ <= 0.0 ? volts : battery_volts_ + (volts - battery_volts_) * 0.01;

    // 4. The current move. Its output is copied out here so the motors get one consistent pair.
    motion_step();
    write = out_pending_;
    write_left = out_left_;
    write_right = out_right_;
    if (m_.mode == Mode::Idle) out_pending_ = false;  // a finished move sends its zero once
  }

  // 5. Motors (outside the lock: device calls can block).
  if (write) set(write_left, write_right);
}

bool Drive::motor_travel(double& left, double& right) {
  const double l = side_inches(left_, left_ratio_), r = side_inches(right_, right_ratio_);
  if (!usable(l) || !usable(r)) return false;
  left = l;
  right = r;
  return true;
}

double Drive::heading() { Hold lock(lock_); return pose_.theta; }
double Drive::imu_heading() { Hold lock(lock_); return imu_heading_; }
double Drive::left_inches() { Hold lock(lock_); return left_in_; }
double Drive::right_inches() { Hold lock(lock_); return right_in_; }
double Drive::sideways_inches() { Hold lock(lock_); return horizontal_tracker_ ? side_in_ : NAN; }
double Drive::left_rpm() { Hold lock(lock_); return left_rpm_; }
double Drive::right_rpm() { Hold lock(lock_); return right_rpm_; }

Pose Drive::pose() { Hold lock(lock_); return pose_; }

void Drive::pose_set(Pose p) {
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.theta)) return;
  Hold lock(lock_);
  pose_ = p;
  if (source_ != HeadingSource::None) lost_reference_ = false;
  gap_imu_ = -1;
  for (std::size_t i = 0; i < imus_.size(); ++i)
    if (usable(imu_raw_[i])) imu_offset_[i] = p.theta - imu_raw_[i];
  wheel_heading_ = last_heading_ = heading_target_ = p.theta;
  stale_target_ = false;
  ++epoch_;
}

Drive::Sample Drive::sample() {
  Hold lock(lock_);
  return {pose_, motion_x_, motion_y_, epoch_, pros::millis(), task_ != nullptr && have_last_};
}

bool Drive::correct(std::uint32_t epoch, double dx, double dy, bool recenter) {
  if (!std::isfinite(dx) || !std::isfinite(dy)) return false;
  Hold lock(lock_);
  if (epoch != epoch_) return false;
  pose_.x += dx;
  pose_.y += dy;
  epoch_ = epoch + (recenter ? 1u : 0u);
  return true;
}

double Drive::heading_target() { Hold lock(lock_); return heading_target_; }
void Drive::heading_target_set(double degrees) {
  if (!std::isfinite(degrees)) return;
  Hold lock(lock_);
  heading_target_ = degrees;
  stale_target_ = false;
}

// ---------------------------------------------------------------------------------------------------------
// Tuning
// ---------------------------------------------------------------------------------------------------------
void Drive::gains_set(Move move, PID::Gains g) { Hold lock(lock_); pid_[index(move)].gains_set(g); }
PID::Gains Drive::gains(Move move) { Hold lock(lock_); return pid_[index(move)].gains(); }
void Drive::exit_set(Move move, Exit e) { Hold lock(lock_); exit_[index(move)] = e; }
Exit Drive::exit(Move move) { Hold lock(lock_); return exit_[index(move)]; }
void Drive::slew_set(double power_per_loop) { Hold lock(lock_); slew_ = std::max(0.0, power_per_loop); }

void Drive::feedforward_set(double ks_drive, double ks_turn) {
  Hold lock(lock_);
  ks_drive_ = std::isfinite(ks_drive) ? std::clamp(ks_drive, 0.0, 60.0) : 0.0;
  ks_turn_ = std::isfinite(ks_turn) ? std::clamp(ks_turn, 0.0, 60.0) : 0.0;
}

void Drive::odom_set(double look_ahead, double curve_lead, double end_radius) {
  Hold lock(lock_);
  if (std::isfinite(look_ahead) && look_ahead > 0) look_ahead_ = look_ahead;
  if (std::isfinite(curve_lead)) lead_ = std::clamp(curve_lead, 0.0, 1.0);
  if (std::isfinite(end_radius) && end_radius >= 0) end_radius_ = end_radius;
}

void Drive::battery_compensation_set(bool on, double nominal_volts) {
  Hold lock(lock_);
  battery_on_ = on;
  nominal_volts_ = std::isfinite(nominal_volts) && nominal_volts > 6.0 && nominal_volts < 14.0 ? nominal_volts : 12.0;
}

// ---------------------------------------------------------------------------------------------------------
// Moves
// ---------------------------------------------------------------------------------------------------------
void Drive::begin(Mode mode, double target, int speed, int timeout_ms) {
  // Called inside a critical section.
  const bool carried = last_end_ == Ended::Chained && chain_stop_at_ != 0;  // the robot is still moving
  m_ = Motion{};
  m_.mode = mode;
  m_.chain = chain_next_;
  chain_next_ = false;
  chain_stop_at_ = 0;
  if (carried) m_.ramp = 127;  // already at speed: no slew ramp from zero
  m_.target = target;
  const bool travel = mode == Mode::Drive || mode == Mode::Point || mode == Mode::Path;
  m_.start = travel ? travel_ : pose_.theta;
  m_.speed = std::clamp(speed, 0, 127);
  m_.timeout_ms = std::max(0, timeout_ms);
  m_.started = pros::millis();
  m_.by_travel = travel;
  m_.last_error = target - m_.start;
  for (auto& pid : pid_) pid.reset();
  last_end_ = Ended::Running;
  stale_target_ = false;
}

void Drive::move_drive(double inches, int speed, int timeout_ms, bool hold_heading) {
  if (!std::isfinite(inches)) return;
  Hold lock(lock_);
  if (stale_target_) heading_target_ = pose_.theta;
  // After a chained drive / point move the robot is still rolling: carry on from where that one aimed, so the
  // few inches it handed over early aren't lost.
  const bool carry = last_end_ == Ended::Chained && chain_stop_at_ != 0 && m_.by_travel;
  begin(Mode::Drive, (carry ? m_.target : travel_) + inches, speed, timeout_ms);
  m_.hold_heading = hold_heading;
}

namespace {
// The target heading (unwrapped) for reaching `heading` from `from` going round the given way.
double aim(double from, double heading, Way way) {
  double d = std::remainder(heading - from, 360.0);  // shortest: -180..180
  if (std::fabs(d) > drive_settings::WAY_SLACK_DEG) {
    if (way == Way::Left && d > 0) d -= 360;   // counter-clockwise = heading going down
    if (way == Way::Right && d < 0) d += 360;  // clockwise = heading going up
    if (way == Way::Long) d += d > 0 ? -360 : 360;
  }
  return from + d;
}
}  // namespace

void Drive::move_turn_to(double heading, int speed, int timeout_ms, Way way) {
  if (!std::isfinite(heading)) return;
  Hold lock(lock_);
  const double target = aim(pose_.theta, heading, way);
  begin(Mode::Turn, target, speed, timeout_ms);
  heading_target_ = target;
}

void Drive::move_turn_by(double degrees, int speed, int timeout_ms) {
  if (!std::isfinite(degrees)) return;
  Hold lock(lock_);
  if (stale_target_) heading_target_ = pose_.theta;
  const double target = heading_target_ + degrees;
  begin(Mode::Turn, target, speed, timeout_ms);
  heading_target_ = target;
}

void Drive::move_swing(Swing side, double heading, int speed, int timeout_ms, Way way) {
  move_arc(side, heading, speed, 0, timeout_ms, way);
}

void Drive::move_arc(Swing side, double heading, int speed, int other_speed, int timeout_ms, Way way) {
  if (!std::isfinite(heading)) return;
  Hold lock(lock_);
  const double target = aim(pose_.theta, heading, way);
  begin(Mode::Swing, target, speed, timeout_ms);
  m_.side = side;
  // As a share of the driving side. Capped below 1: equal sides would never turn.
  m_.other_ratio = m_.speed > 0 ? std::clamp(other_speed / m_.speed, -1.0, 0.9) : 0.0;
  heading_target_ = target;
}

void Drive::chain_next() { Hold lock(lock_); chain_next_ = true; }

void Drive::move_raw(double left, double right) {
  Hold lock(lock_);
  begin(Mode::Raw, 0, 127, 0);
  m_.raw_left = left;
  m_.raw_right = right;
}

// ---- Point moves ----
namespace {
double heading_to(double fx, double fy, double tx, double ty) {  // degrees clockwise from +Y
  return std::atan2(tx - fx, ty - fy) / DEG;
}
}  // namespace

void Drive::begin_point(double x, double y, int speed, bool reverse, int timeout_ms) {
  // Called inside the lock. Progress (wait_until) counts inches driven, like a straight drive.
  const double dist = std::hypot(x - pose_.x, y - pose_.y);
  begin(Mode::Point, travel_ + (reverse ? -dist : dist), speed, timeout_ms);
  m_.tx = x;
  m_.ty = y;
  m_.reverse = reverse;
}

void Drive::move_drive_to(double x, double y, int speed, bool reverse, int timeout_ms) {
  if (!std::isfinite(x) || !std::isfinite(y)) return;
  Hold lock(lock_);
  begin_point(x, y, speed, reverse, timeout_ms);
}

void Drive::move_drive_to_pose(double x, double y, double heading, int speed, bool reverse, int timeout_ms) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading)) return;
  Hold lock(lock_);
  begin_point(x, y, speed, reverse, timeout_ms);
  m_.has_heading = true;
  m_.final_heading = heading;
}

void Drive::move_turn_to_point(double x, double y, int speed, bool reverse, int timeout_ms) {
  if (!std::isfinite(x) || !std::isfinite(y)) return;
  double facing;
  {
    Hold lock(lock_);
    facing = heading_to(pose_.x, pose_.y, x, y) + (reverse ? 180 : 0);
  }
  move_turn_to(facing, speed, timeout_ms);
}

void Drive::move_swing_to_point(Swing side, double x, double y, int speed, bool reverse, int timeout_ms) {
  if (!std::isfinite(x) || !std::isfinite(y)) return;
  double facing;
  {
    Hold lock(lock_);
    facing = heading_to(pose_.x, pose_.y, x, y) + (reverse ? 180 : 0);
  }
  move_swing(side, facing, speed, timeout_ms);
}

void Drive::move_path(const std::vector<Point>& points, int speed, bool reverse, int timeout_ms) {
  if (points.empty()) return;
  for (const auto& p : points)
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return;
  Hold lock(lock_);
  const int n = std::min<int>(static_cast<int>(points.size()), drive_settings::MAX_PATH_POINTS);
  double length = 0, fx = pose_.x, fy = pose_.y;
  for (int i = 0; i < n; ++i) {
    length += std::hypot(points[i].x - fx, points[i].y - fy);
    fx = points[i].x;
    fy = points[i].y;
  }
  begin(Mode::Path, travel_ + (reverse ? -length : length), speed, timeout_ms);
  m_.reverse = reverse;
  for (int i = 0; i < n; ++i) m_.path[i] = points[i];
  m_.path_count = n;
  m_.path_index = 0;
  m_.tx = points[n - 1].x;
  m_.ty = points[n - 1].y;
}

int Drive::path_point() { Hold lock(lock_); return m_.path_index; }

// One loop of drive_to / path. Called inside the lock. Returns false if the move should end now.
bool Drive::point_step(double& error, double& left, double& right) {
  const double x = pose_.x, y = pose_.y, theta = pose_.theta;
  double aim_x = m_.tx, aim_y = m_.ty;
  bool last_leg = true;
  double remaining = 0;  // path length beyond the aim point

  if (m_.mode == Mode::Path && m_.path_index < m_.path_count) {
    // Passed points: anything within look-ahead (except the last) counts as reached.
    while (m_.path_index < m_.path_count - 1 &&
           std::hypot(m_.path[m_.path_index].x - x, m_.path[m_.path_index].y - y) < look_ahead_)
      ++m_.path_index;
    const int i = m_.path_index;
    last_leg = i == m_.path_count - 1 &&
               std::hypot(m_.path[i].x - x, m_.path[i].y - y) < std::max(look_ahead_, end_radius_);
    if (!last_leg) {
      // Look-ahead point: where a circle of look_ahead around the robot crosses the segment into point i.
      const double ax = i == 0 ? x : m_.path[i - 1].x, ay = i == 0 ? y : m_.path[i - 1].y;
      const double bx = m_.path[i].x, by = m_.path[i].y;
      const double dx = bx - ax, dy = by - ay, fx = ax - x, fy = ay - y;
      const double a = dx * dx + dy * dy, b = 2 * (fx * dx + fy * dy), c = fx * fx + fy * fy - look_ahead_ * look_ahead_;
      const double disc = b * b - 4 * a * c;
      aim_x = bx;
      aim_y = by;
      if (a > 1e-9 && disc >= 0) {
        const double t = (-b + std::sqrt(disc)) / (2 * a);
        if (t >= 0 && t <= 1) {
          aim_x = ax + t * dx;
          aim_y = ay + t * dy;
        }
      }
      remaining = std::hypot(bx - aim_x, by - aim_y);
      for (int k = i + 1; k < m_.path_count; ++k)
        remaining += std::hypot(m_.path[k].x - m_.path[k - 1].x, m_.path[k].y - m_.path[k - 1].y);
    } else {
      m_.path_index = m_.path_count;  // every point reached
      aim_x = m_.tx;
      aim_y = m_.ty;
    }
  }

  const double dist = std::hypot(aim_x - x, aim_y - y);
  const double dir = m_.reverse ? -1 : 1;

  // Boomerang: with a final heading, steer at a carrot behind the point so the robot curves in.
  double carrot_x = aim_x, carrot_y = aim_y;
  if (last_leg && m_.has_heading) {
    const double h = m_.final_heading * DEG;
    // Reduce lead continuously near the endpoint so a lateral miss stays correctable.
    const double blend = std::clamp(dist / std::max(0.1, end_radius_), 0.0, 1.0);
    const double lead = lead_ * blend * blend * (3.0 - 2.0 * blend);
    carrot_x = aim_x - dir * lead * dist * std::sin(h);
    carrot_y = aim_y - dir * lead * dist * std::cos(h);
  }

  // Capture the point before final alignment. Release if momentum carries us outside the inner zone.
  const Exit& window = exit_[index(Move::Drive)];
  const double capture = std::min(end_radius_, 0.70 * (window.small_error > 0 ? window.small_error : window.big_error));
  if (m_.close && dist > capture * 1.35) m_.close = false;
  if (last_leg && !m_.close && dist <= capture) {
    m_.close = true;
    m_.locked_heading = m_.has_heading ? m_.final_heading : theta;
  }

  double steer;
  if (m_.close) {
    steer = std::remainder(m_.locked_heading - theta, 360.0);
  } else {
    const double facing = heading_to(x, y, carrot_x, carrot_y) + (m_.reverse ? 180 : 0);
    steer = std::remainder(facing - theta, 360.0);
  }

  // How far ahead of the robot the point is (negative = behind). Mid-path, the rest of the path counts too.
  const double along = dist * std::cos((heading_to(x, y, aim_x, aim_y) - theta) * DEG) + dir * remaining;
  error = dist + remaining;  // actual distance, even when the target is directly beside us

  double cap = m_.speed;
  if (slew_ > 0) {
    m_.ramp = std::min(m_.speed, m_.ramp + slew_);
    cap = m_.ramp;
  }
  double forward = std::clamp(pid_[index(Move::Drive)].update(along), -cap, cap);
  if (m_.chain && forward != 0)  // chained: don't slow down for the end, the next move carries on
    forward = std::copysign(std::max(std::fabs(forward), std::min(drive_settings::CHAIN_MIN_POWER, cap)), forward);
  if (m_.close) forward = 0;
  else forward *= std::max(0.0, std::cos(steer * DEG));  // slow down while pointing the wrong way
  const double turn = std::clamp(pid_[index(Move::Heading)].update(steer), -static_cast<double>(m_.speed),
                                 static_cast<double>(m_.speed));
  left = auto_output(forward, ks_drive_, m_.speed) + turn;
  right = auto_output(forward, ks_drive_, m_.speed) - turn;
  heading_target_ = m_.close ? m_.locked_heading : theta;  // the next drive() holds where this one ended
  return true;
}

double Drive::auto_output(double out, double ks, double cap) {
  if (ks > 0.0 && std::isfinite(out) && std::fabs(out) >= drive_settings::KS_MIN_OUTPUT) {
    const double size = std::fabs(out);
    out = std::copysign(std::min(size + ks, std::max(size, cap)), out);
  }
  if (battery_on_ && battery_volts_ > 5.0 && battery_volts_ < nominal_volts_)
    out *= std::min(nominal_volts_ / battery_volts_, drive_settings::MAX_BATTERY_BOOST);
  return out;
}

void Drive::motion_step() {
  // Called inside a critical section, once per loop.
  if (m_.mode == Mode::Idle) {
    // A chained move left the motors running for the next one. If none took over in time, stop.
    if (chain_stop_at_ != 0 && static_cast<std::int32_t>(pros::millis() - chain_stop_at_) >= 0) {
      chain_stop_at_ = 0;
      out_left_ = out_right_ = 0;
      out_pending_ = true;
    }
    return;
  }
  if (m_.mode == Mode::Raw) {
    out_left_ = m_.raw_left;
    out_right_ = m_.raw_right;
    out_pending_ = true;
    return;
  }

  // Turns, swings and point / path moves steer by the heading. With nothing measuring it they would spin the
  // robot blind, so they end at once (also mid-move, the loop the source is lost).
  if ((lost_reference_ || source_ == HeadingSource::None) &&
      ((m_.mode == Mode::Drive && m_.hold_heading) || m_.mode == Mode::Turn || m_.mode == Mode::Swing || m_.mode == Mode::Point || m_.mode == Mode::Path)) {
    // A short comms gap may still come back with the right heading: wait with the motors at 0 (nothing steers
    // blind) instead of giving up at once.
    if (gap_imu_ >= 0 && pros::millis() - gap_start_ms_ <= static_cast<std::uint32_t>(drive_settings::HEADING_GRACE_MS)) {
      for (auto& pid : pid_) pid.reset();
      out_left_ = out_right_ = 0;
      out_pending_ = true;
      return;
    }
    return finish(Ended::NoHeading);
  }

  double error = 0, left = 0, right = 0;
  Exit e;
  double stall_step = drive_settings::STALL_DEGREES;
  bool can_settle = true;
  if (m_.mode == Mode::Point || m_.mode == Mode::Path) {
    e = exit_[index(Move::Drive)];
    stall_step = drive_settings::STALL_INCHES;
    point_step(error, left, right);
    can_settle = m_.mode == Mode::Point || m_.path_index >= m_.path_count;
  } else if (m_.mode == Mode::Drive) {
    e = exit_[index(Move::Drive)];
    stall_step = drive_settings::STALL_INCHES;
    error = m_.target - travel_;
    double cap = m_.speed;
    if (slew_ > 0) {
      m_.ramp = std::min(m_.speed, m_.ramp + slew_);
      cap = m_.ramp;
    }
    double d = std::clamp(pid_[index(Move::Drive)].update(error), -cap, cap);
    if (m_.chain && d != 0)  // chained: don't slow down for the end, the next move carries on
      d = std::copysign(std::max(std::fabs(d), std::min(drive_settings::CHAIN_MIN_POWER, cap)), d);
    const double h = m_.hold_heading
                         ? pid_[index(Move::Heading)].update(std::remainder(heading_target_ - pose_.theta, 360.0))
                         : 0;
    left = auto_output(d, ks_drive_, m_.speed) + h;
    right = auto_output(d, ks_drive_, m_.speed) - h;
  } else {
    const bool swing = m_.mode == Mode::Swing;
    e = exit_[index(swing ? Move::Swing : Move::Turn)];
    error = m_.target - pose_.theta;
    const double t = std::clamp(pid_[index(swing ? Move::Swing : Move::Turn)].update(error), -m_.speed, m_.speed);
    const double out = auto_output(t, ks_turn_, m_.speed);
    if (!swing) {
      left = out;
      right = -out;
    } else if (m_.side == Swing::Left) {
      left = out;
      right = out * m_.other_ratio;  // 0 for a swing; an arc's other side follows at its share
    } else {
      right = -out;
      left = -out * m_.other_ratio;
    }
  }
  const double biggest = std::max(std::fabs(left), std::fabs(right));
  if (biggest > 127) {
    left *= 127 / biggest;
    right *= 127 / biggest;
  }
  out_left_ = left;
  out_right_ = right;
  out_pending_ = true;

  // Exit checks.
  const double size = std::fabs(error);
  const int elapsed = static_cast<int>(pros::millis() - m_.started);
  auto window = [&](double limit, int needed, int& timer) {
    if (limit <= 0 || needed <= 0) return false;
    timer = size < limit ? timer + LOOP_MS : 0;
    return timer >= needed;
  };
  const bool field = m_.mode == Mode::Point || m_.mode == Mode::Path;
  // Chained: hand over near the end, still moving, without settling.
  if (m_.chain && can_settle &&
      size < (m_.by_travel ? drive_settings::CHAIN_INCHES : drive_settings::CHAIN_DEGREES))
    return finish(Ended::Chained);
  const double angular = field && m_.has_heading ? std::fabs(std::remainder(m_.final_heading - pose_.theta, 360.0)) : 0;
  const auto& turn_exit = exit_[index(Move::Turn)];
  const bool small_angle = !m_.has_heading || angular < turn_exit.small_error;
  const bool big_angle = !m_.has_heading || angular < turn_exit.big_error;
  if (!can_settle || !small_angle) m_.small_ms = 0;
  if (!can_settle || !big_angle) m_.big_ms = 0;
  if (can_settle && small_angle && window(e.small_error, e.small_ms, m_.small_ms)) return finish(Ended::Small);
  if (can_settle && big_angle && window(e.big_error, e.big_ms, m_.big_ms)) return finish(Ended::Big);
  if (e.stall_ms > 0 && elapsed > drive_settings::STALL_GRACE_MS) {
    const bool rotating = field && std::fabs(pose_.theta - m_.last_theta) >= drive_settings::STALL_DEGREES;
    m_.last_theta = pose_.theta;
    m_.stall_ms = !rotating && std::fabs(error - m_.last_error) < stall_step ? m_.stall_ms + LOOP_MS : 0;
    if (m_.stall_ms >= e.stall_ms) return finish(Ended::Stall);
  }
  m_.last_error = error;
  const int limit = m_.timeout_ms > 0 ? m_.timeout_ms : e.timeout_ms;
  if (limit > 0 && elapsed >= limit) return finish(Ended::Timeout);
}

void Drive::finish(Ended why) {
  // Called inside a critical section.
  const Mode was = m_.mode;
  m_.mode = Mode::Idle;
  // A turn / swing / point move that was cancelled or had no heading never got where it aimed. Holding that aim
  // would make the next drive rotate, so the next drive (or turn_by) starts from where the robot points when it
  // starts, not now: it may still be coasting round. (A turn that ends Small / Big / Stall / Timeout keeps its
  // target on purpose: errors don't stack up turn after turn.)
  if ((why == Ended::Cancelled || why == Ended::NoHeading) &&
      (was == Mode::Turn || was == Mode::Swing || was == Mode::Point || was == Mode::Path))
    stale_target_ = true;
  last_end_ = why;
  if (why == Ended::Chained) {  // keep this loop's power: the next move carries on from it
    chain_stop_at_ = pros::millis() + drive_settings::CHAIN_HOLD_MS;
    if (chain_stop_at_ == 0) chain_stop_at_ = 1;
    return;
  }
  chain_stop_at_ = 0;
  out_left_ = out_right_ = 0;
  out_pending_ = true;
}

Ended Drive::wait() {
  while (moving()) pros::delay(LOOP_MS);
  return last_end();
}

bool Drive::wait_until(double target) {
  const double goal = std::fabs(target);
  while (moving()) {
    if (progress() >= goal) return true;
    pros::delay(LOOP_MS);
  }
  return progress() >= goal;
}

double Drive::progress() {
  Hold lock(lock_);
  const double done = (m_.by_travel ? travel_ : pose_.theta) - m_.start;
  return m_.target >= m_.start ? done : -done;
}

bool Drive::moving() { Hold lock(lock_); return m_.mode != Mode::Idle; }

void Drive::cancel() {
  {
    Hold lock(lock_);
    if (m_.mode != Mode::Idle) finish(Ended::Cancelled);
    chain_next_ = false;
    chain_stop_at_ = 0;
    // The drive task may already be holding this loop's output; make its next write a zero, so a stale
    // power can never be the last thing the motors hear.
    out_left_ = out_right_ = 0;
    out_pending_ = true;
  }
  stop();
}

Ended Drive::last_end() { Hold lock(lock_); return last_end_; }
bool Drive::heading_ready() { Hold lock(lock_); return !lost_reference_ && source_ != HeadingSource::None; }
HeadingSource Drive::heading_source() { Hold lock(lock_); return source_; }

}  // namespace reaper
