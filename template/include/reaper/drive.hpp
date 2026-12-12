#pragma once

// [Reaper] The drivetrain: motors, IMU, tracking wheels, odometry, driver control and autonomous moves.
#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

#include "pros/adi.hpp"
#include "pros/imu.hpp"
#include "pros/misc.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "reaper/lock.hpp"
#include "reaper/pid.hpp"

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
// Ports and sizes come from robot_hardware.hpp, sticks from robot_controls.hpp, gains and exit conditions
// from default_constants() in autons.cpp. These are the few fixed numbers underneath.
namespace reaper {
inline constexpr int LOOP_MS = 10;  // every Reaper loop runs on this; PID gains assume it
namespace drive_settings {
inline constexpr int IMU_CALIBRATE_MS = 3000;   // give up on an IMU that hasn't finished calibrating by then
inline constexpr int STALL_GRACE_MS = 250;      // a move can't count as stalled this early (it's still starting)
inline constexpr double STALL_INCHES = 0.01;    // less progress than this per loop counts as not moving
inline constexpr double STALL_DEGREES = 0.05;
inline constexpr double KS_MIN_OUTPUT = 1.0;    // below this a move is holding, so no kS is added
inline constexpr double MAX_BATTERY_BOOST = 1.25;
inline constexpr int MAX_PATH_POINTS = 64;
inline constexpr double CHAIN_INCHES = 3.0;   // a chained drive / point / path move hands over this close to the end
inline constexpr double CHAIN_DEGREES = 5.0;  // a chained turn / swing / arc hands over this close
inline constexpr double CHAIN_MIN_POWER = 50;  // a chained drive / point / path move keeps at least this power
inline constexpr int CHAIN_HOLD_MS = 100;    // a chained move's last power stops if no move takes over by then
inline constexpr double WAY_SLACK_DEG = 3.0;  // a forced turn direction is ignored when this close (no 357 deg turns)
inline constexpr int IMU_REACQUIRE_LOOPS = 20;        // an IMU must read well this many loops in a row to be used
inline constexpr double IMU_AGREE_DEG = 2.0;          // ... and turn with the current heading source within this
// Reject a single jump strongly opposite the last observed turn. Validate against real logs.
inline constexpr double IMU_REVERSAL_DPS = 500.0;
// A read gap shorter than this can't hide a reboot (a rebooted IMU calibrates for ~2 s first), so an IMU that
// comes back from one, continuous with where it left off, keeps its offset: the turn made during the gap counts.
inline constexpr int IMU_GAP_MS = 400;
inline constexpr int IMU_GAP_LOOPS = 3;        // good reads in a row before a gapped IMU is used again
inline constexpr int HEADING_GRACE_MS = 250;   // a move waits (motors at 0) this long for the heading to come back
inline constexpr double IMU_MAX_RATE_DPS = 1000.0;    // a reading that moves faster than this (the V5 IMU's own range) is junk
}  // namespace drive_settings
}  // namespace reaper

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
// Routes normally use the verbs in route_verbs.hpp (drive, turn_to, swing_left, ...). This is what they call.
namespace reaper {

// Field position: inches from the field centre (+X right, +Y away from the audience), heading in degrees
// clockwise from +Y. theta keeps counting past 360 (it isn't wrapped).
struct Pose {
  double x = 0, y = 0, theta = 0;
};
struct Point {  // a spot on the field, inches
  double x = 0, y = 0;
};

enum class Move { Drive, Heading, Turn, Swing };  // which PID / exit setting
enum class Swing { Left, Right };                 // Left = left side drives, pivoting on the right wheels
enum class Way { Shortest, Left, Right, Long };   // which way a turn / swing goes round. Left = counter-clockwise
enum class DriveStyle {
  SplitArcade,          // left stick forward/back, right stick turn
  SingleArcade,         // left stick does both
  FlippedSplitArcade,   // right stick forward/back, left stick turn
  FlippedSingleArcade,  // right stick does both
  Tank,                 // left stick left side, right stick right side
};

struct DriverConfig {
  DriveStyle style = DriveStyle::SplitArcade;
  int deadband = 3;    // stick values below this (0-127) count as centred
  int min_output = 0;  // smallest power once past the deadband (0-126); full stick is always 127
  double curve = 0.0;  // 0 = straight line, 1 = strongest curve (finer control near the centre)
};

// When a move counts as finished. Errors are inches (drive) or degrees (turn, swing). 0 turns a check off.
struct Exit {
  double small_error = 0;
  int small_ms = 0;    // within small_error for this long: done (the precise finish)
  double big_error = 0;
  int big_ms = 0;      // within big_error for this long: done (good enough, stop waiting)
  int stall_ms = 0;    // no progress for this long: done (pushing on something)
  int timeout_ms = 0;  // hard cap for every move of this kind. A move's own timeout replaces it
};

enum class Ended { None, Running, Small, Big, Stall, Timeout, Cancelled, NoHeading, Chained };
enum class HeadingSource { None, Imu, Wheels };  // None = heading frozen: turns, swings and point moves refuse

class Tracker {  // one tracking wheel
 public:
  enum class Type { Rotation, ADI, ExpanderADI };
  // offset: inches from the turning centre, across the way the wheel rolls. A vertical wheel (rolls forward /
  // back): + = right of centre. A horizontal wheel (rolls sideways): + = in front of centre. ratio: wheel turns
  // per sensor turn; negative reverses (a vertical wheel must count up driving forward, a horizontal one
  // driving right).
  Tracker(Type type, int smart_port, std::array<int, 2> adi_ports, double diameter, double offset, double ratio);
  double inches();  // total travel since boot
  double offset() const { return offset_; }

 private:
  std::unique_ptr<pros::Rotation> rotation_;
  std::unique_ptr<pros::adi::Encoder> encoder_;
  double inches_per_degree_;
  double offset_;
};

class Drive {
 public:
  Drive(const std::vector<int>& left_ports, const std::vector<int>& right_ports, const std::vector<int>& imu_ports,
        double wheel_diameter, double wheel_rpm, double track_width);
  Drive(const Drive&) = delete;
  Drive& operator=(const Drive&) = delete;

  // ---- Start-up ----
  // Before initialize(). nullptr = not fitted. Vertical wheels roll forward / back (one or two); the horizontal
  // wheel rolls sideways.
  void trackers_set(Tracker* vertical, Tracker* vertical_2 = nullptr, Tracker* horizontal = nullptr);
  bool initialize();  // calibrates the IMU (about 2 s), starts odometry. Returns false if no IMU calibrated
  bool imu_ok() const { return imu_ok_; }  // live: an IMU is giving the heading right now
  HeadingSource heading_source();
  bool heading_ready();  // a live source and no unreferenced gap

  // ---- Driver control ----
  void driver(pros::Controller& controller, const DriverConfig& config);  // every 10 ms in opcontrol()
  void driver_speed_max_set(int max);  // 0-127, scales both sides so steering feels the same
  int driver_speed_max() const { return speed_max_; }
  static double shape(double stick, const DriverConfig& config);  // deadband, curve, minimum power

  // ---- Motors ----
  void set(double left, double right);  // raw power, -127..127 each side
  void stop() { set(0, 0); }
  void brake_set(pros::motor_brake_mode_e_t mode);
  pros::motor_brake_mode_e_t brake() const { return brake_; }
  std::vector<pros::Motor>& left_motors() { return left_; }
  std::vector<pros::Motor>& right_motors() { return right_; }

  // ---- Sensors (updated every loop by the odometry task) ----
  double heading();      // degrees clockwise, same as pose().theta
  double imu_heading();  // the IMU alone, degrees clockwise (NAN without a working IMU)
  double left_inches();  // travel of each side: tracking wheel if fitted, else the drive motors
  double right_inches();
  double sideways_inches();  // horizontal tracking wheel's total travel (NAN without one)
  bool motor_travel(double& left, double& right);  // drive motors alone, inches (even with tracking wheels)
  double left_rpm();     // drive motor speed (first motor of each side)
  double right_rpm();
  double track_width() const { return track_width_; }
  Tracker* left_tracker() const { return left_tracker_; }
  Tracker* right_tracker() const { return right_tracker_; }
  Tracker* horizontal_tracker() const { return horizontal_tracker_; }

  // ---- Odometry ----
  Pose pose();
  void pose_set(Pose p);  // also points the heading hold at p.theta
  struct Sample {         // for localization: the pose, total motion so far, and a reset counter
    Pose pose;
    double motion_x, motion_y;
    std::uint32_t epoch, ms;
    bool ready;
  };
  Sample sample();
  // Shifts the pose by dx, dy if no reset happened since `epoch` was read. recenter starts a new epoch.
  bool correct(std::uint32_t epoch, double dx, double dy, bool recenter = false);

  // The heading every drive holds. Turns and swings set it to where they end, so small errors never stack.
  double heading_target();
  void heading_target_set(double degrees);

  // ---- Tuning (set in default_constants()) ----
  void gains_set(Move move, PID::Gains gains);
  PID::Gains gains(Move move);
  void exit_set(Move move, Exit exit);  // Drive, Turn or Swing
  Exit exit(Move move);
  void slew_set(double power_per_loop);  // drives ramp up by this much power per 10 ms. 0 = off
  void feedforward_set(double ks_drive, double ks_turn);  // power added to get moving (0 = off)
  void battery_compensation_set(bool on, double nominal_volts = 12.0);
  // Point moves: how far ahead path() aims (in), how hard drive_to with a heading curves (0-1, higher =
  // wider curve), and how close to the point the robot stops steering and just drives in (in).
  void odom_set(double look_ahead, double curve_lead, double end_radius);

  // ---- Moves: each starts and returns at once. wait() blocks until it ends ----
  void move_drive(double inches, int speed, int timeout_ms = 0, bool hold_heading = true);
  void move_turn_to(double heading, int speed, int timeout_ms = 0, Way way = Way::Shortest);
  void move_turn_by(double degrees, int speed, int timeout_ms = 0);  // from the current heading target
  void move_swing(Swing side, double heading, int speed, int timeout_ms = 0, Way way = Way::Shortest);
  // An arc: like a swing, but the other side runs too, at other_speed (same direction), for a wider curve.
  void move_arc(Swing side, double heading, int speed, int other_speed, int timeout_ms = 0, Way way = Way::Shortest);
  void move_swing_to_point(Swing side, double x, double y, int speed, bool reverse = false, int timeout_ms = 0);
  void chain_next();  // the next move ends early, still moving, so the move after it carries straight on
  void move_raw(double left, double right);  // this power until the next move or cancel()
  // Point moves use odometry. reverse = drive there backwards.
  void move_drive_to(double x, double y, int speed, bool reverse = false, int timeout_ms = 0);
  void move_drive_to_pose(double x, double y, double heading, int speed, bool reverse = false, int timeout_ms = 0);
  void move_turn_to_point(double x, double y, int speed, bool reverse = false, int timeout_ms = 0);
  void move_path(const std::vector<Point>& points, int speed, bool reverse = false, int timeout_ms = 0);
  int path_point();  // how many points of the current (or last) path the robot has passed
  Ended wait();
  bool wait_until(double progress);  // inches / degrees into the move. false if the move ended first
  double progress();                 // how far into the current move, in its own direction
  bool moving();
  void cancel();  // ends any move and stops the motors
  Ended last_end();

 private:
  enum class Mode { Idle, Drive, Turn, Swing, Raw, Point, Path };
  struct Motion {
    Mode mode = Mode::Idle;
    double last_theta = 0;
    double target = 0, start = 0;  // drive: centre travel in inches. turn/swing: heading in degrees
    double speed = 0, ramp = 0;
    int timeout_ms = 0;
    bool hold_heading = true;
    bool by_travel = false;  // progress is measured in inches (drive) rather than degrees
    Swing side = Swing::Left;
    double other_ratio = 0;  // arc: the other side's power as a share of the driving side's (0 = swing)
    bool chain = false;      // end early, still moving (chain_next)
    double raw_left = 0, raw_right = 0;
    std::uint32_t started = 0;
    int small_ms = 0, big_ms = 0, stall_ms = 0;
    double last_error = 0;
    // Point and path moves
    double tx = 0, ty = 0, final_heading = 0, locked_heading = 0;
    bool has_heading = false, reverse = false, close = false;
    std::array<Point, drive_settings::MAX_PATH_POINTS> path{};
    int path_count = 0, path_index = 0;
  };

  void loop();
  void step();
  void motion_step();
  void finish(Ended why);
  double auto_output(double out, double ks, double cap);
  void begin(Mode mode, double target, int speed, int timeout_ms);
  void begin_point(double x, double y, int speed, bool reverse, int timeout_ms);
  bool point_step(double& error, double& left, double& right);
  double side_inches(std::vector<pros::Motor>& motors, const std::vector<double>& ratio);

  std::vector<pros::Motor> left_, right_;
  std::vector<std::unique_ptr<pros::Imu>> imus_;
  double wheel_diameter_, wheel_rpm_, track_width_;
  std::vector<double> left_ratio_, right_ratio_;  // motor degrees -> inches
  Tracker *left_tracker_ = nullptr, *right_tracker_ = nullptr;  // the vertical wheels, sorted by offset
  Tracker* horizontal_tracker_ = nullptr;
  double last_side_ = 0, side_in_ = 0;  // horizontal wheel: last reading, and for display
  bool valid_side_ = false;
  std::unique_ptr<pros::Task> task_;
  Lock<pros::Mutex> lock_;  // guards everything below that the task and route tasks share
  std::atomic<bool> imu_ok_{false};

  int speed_max_ = 127;
  pros::motor_brake_mode_e_t brake_ = pros::E_MOTOR_BRAKE_COAST;

  // Sensor cache and odometry (written by the task, read under a critical section)
  std::vector<double> imu_offset_, imu_raw_;
  std::vector<int> imu_good_;              // loops in a row each IMU has read well (finite, calibrated, sane)
  std::vector<double> imu_prev_, imu_disagree_;  // last raw reading; smoothed disagreement with the heading source
  double previous_yaw_rate_ = 0;
  double last_ml_ = 0, last_mr_ = 0;       // drive-motor travel, for a wheel heading when trackers can't give one
  bool have_motor_last_ = false, valid_left_ = false, valid_right_ = false;
  HeadingSource source_ = HeadingSource::None;
  bool lost_reference_ = false;  // missed rotation requires an explicit pose_set
  bool stale_target_ = false;  // a stopped turn left a target the robot never reached
  std::uint32_t last_step_ms_ = 0;
  int gap_imu_ = -1;                // the IMU that stopped answering (not calibrating, not jumping), or -1
  double gap_raw_ = 0;              // its last good reading (valid while gap_imu_ >= 0)
  std::uint32_t gap_start_ms_ = 0;  // when it stopped
  bool gap_back_ = false;           // it has answered again, continuous with gap_raw_
  bool gap_lost_ref_ = false;       // lost_reference_ was set by this gap alone  // when step() last ran, so the IMU jump check scales with a late loop
  int imu_active_ = -1;
  double imu_heading_ = 0;
  double travel_ = 0;  // total distance the robot's centre has driven along its path
  double left_in_ = 0, right_in_ = 0, left_rpm_ = 0, right_rpm_ = 0;
  double last_left_ = 0, last_right_ = 0, last_heading_ = 0, wheel_heading_ = 0;
  bool have_last_ = false;
  Pose pose_;
  double motion_x_ = 0, motion_y_ = 0;
  std::uint32_t epoch_ = 0;
  double heading_target_ = 0;

  // Moves
  PID pid_[4];
  Exit exit_[4];
  double slew_ = 0, ks_drive_ = 0, ks_turn_ = 0, nominal_volts_ = 12.0, battery_volts_ = 0;
  double look_ahead_ = 7.0, lead_ = 0.6, end_radius_ = 6.0;
  bool battery_on_ = false;
  Motion m_;
  Ended last_end_ = Ended::None;
  double out_left_ = 0, out_right_ = 0;
  bool out_pending_ = false;
  bool chain_next_ = false;           // chain_next() was called; the next move takes it
  std::uint32_t chain_stop_at_ = 0;   // after a chained end: stop the motors then unless a move took over
};

}  // namespace reaper

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// One background task runs every 10 ms: read the sensors, update odometry, run the current move, write the
// motors. Moves only store a target, so a route can do something else and check wait_until() meanwhile.
//
// Odometry: each loop the heading change comes from the IMU (or the wheels and track width if there's no
// IMU). Forward: each vertical wheel's travel (or the drive motors' without one) is turned into how far the
// robot's centre moved along its arc, using the wheel's sideways offset. Sideways: the horizontal wheel's
// travel, minus what the turn alone rolled it (offset x turn), is how far the robot slid or was pushed
// sideways; without one, sideways is taken as 0. Both are turned into a straight chord at the average heading
// and added to the pose.
//
// A drive runs the drive PID on distance left, capped at its speed and ramped up by the slew, plus the
// heading PID steering towards the heading target. A turn runs the turn PID on heading error, a swing the
// swing PID with the other side held still. Each loop the move checks its exit: close enough for long
// enough (small, then big), not moving (stall), or out of time. Then the motors stop and wait() returns.
//
// drive_to steers at the point with the heading PID while the drive PID works on how far ahead of the robot
// the point is, and slows down while it's pointing the wrong way. Inside end_radius it tapers carrot lead toward zero.
// Once captured, it stops translation for final alignment. The approach uses a "carrot"
// behind the point instead (boomerang), so it curves in and arrives facing that way. path() aims at the spot
// look_ahead inches further along the path (pure pursuit) and finishes like drive_to on the last point.
//
// kS (feedforward) is added to any output that's actually trying to move, never beyond the move's speed,
// so only the slow start and the final approach change. Battery compensation scales the output up a little
// on a tired battery (smoothed over about a second).
//
// Shared values are read and written under a kill-safe lock (lock.hpp), so a route task that gets stopped
// mid-call (test auton cancel) can never leave it held. Device reads and motor writes happen outside it.
