#include "main.h"

namespace {
pros::task_t test_auton_task = nullptr;
std::atomic<bool> test_auton_done{false};
bool test_auton_combo_latched = false;
pros::motor_brake_mode_e_t test_auton_previous_brake = MOTOR_BRAKE_COAST;

bool test_auton_is_running() { return test_auton_task != nullptr && !test_auton_done.load(); }

// cancelled = stopped early (Down + B again, disabled, field control). A route that finished on its own leaves
// the lift alone, so a lift move it started still reaches its target, the same as in a real match.
void test_auton_release_robot(bool cancelled) {
  autotune::cancel();  // [Reaper] puts the old PID constants back if a tune was cut short; does nothing otherwise
  if (cancelled) lift::hold_current();
  roller::stop();
  reaper::routes::running_set(false);
  chassis.pid_targets_reset();
  chassis.drive_mode_set(ez::DISABLE, true);
  chassis.drive_set(0, 0);
  chassis.drive_brake_set(test_auton_previous_brake);
}

void test_auton_task_fn(void*) {
  autonomous();
  test_auton_done.store(true);
  while (true) pros::delay(1000);  // never return: test_auton_end() deletes this task
}

// Deletes the auton task (finished or not) and releases the robot. Safe to call at any time.
void test_auton_end(bool cancelled = true) {
  if (test_auton_task == nullptr) return;
  pros::c::task_delete(test_auton_task);
  test_auton_task = nullptr;
  test_auton_release_robot(cancelled);
}

void test_auton_start() {
  if (test_auton_task != nullptr) return;
  roller::stop();
  test_auton_previous_brake = chassis.drive_brake_get();
  test_auton_done.store(false);
  test_auton_task = pros::c::task_create(test_auton_task_fn, nullptr, TASK_PRIORITY_DEFAULT,
                                         TASK_STACK_DEPTH_DEFAULT, "Reaper Test Auton");
  if (test_auton_task == nullptr) {
    printf("[Reaper] Failed to start test auton task.\n");
    test_auton_release_robot(true);
  } else {
    printf("[Reaper] Test auton started. Press %s + %s again to cancel.\n",
           btn::name(RobotControls::TEST_AUTON_1), btn::name(RobotControls::TEST_AUTON_2));
  }
}

void test_auton_shortcut_iterate() {
  // A route that finished on its own: tidy up so driving resumes.
  if (test_auton_task != nullptr && test_auton_done.load()) {
    test_auton_end(false);  // finished, not cancelled: a lift move still in progress carries on
    printf("[Reaper] Test auton finished.\n");
  }

  const bool combo =
      RobotControls::held(RobotControls::TEST_AUTON_1) && RobotControls::held(RobotControls::TEST_AUTON_2);
  if (combo && !test_auton_combo_latched) {
    test_auton_combo_latched = true;
    if (test_auton_task != nullptr) {  // cancellation always wins
      test_auton_end();
      printf("[Reaper] Test auton cancelled.\n");
    } else {
      test_auton_start();
    }
  } else if (!combo) {
    test_auton_combo_latched = false;
  }
}
// Caps driver drive speed while VMP reports tipping or lift sway (limits at the top of vmp.hpp), then puts
// back whatever cap was set before.
void vmp_drive_speed_limit() {
  static bool limited = false;
  static int saved_cap = 127;
  const auto alert = vmp::warning().alert;
  const int cap = alert == vmp::Alert::tipping ? vmp::settings::TIP_DRIVE_SPEED_LIMIT
                  : alert == vmp::Alert::sway  ? vmp::settings::SWAY_DRIVE_SPEED_LIMIT
                                               : 127;
  if (cap < 127) {
    if (!limited) {
      saved_cap = robot.drivetrain.driver_speed_max();
      limited = true;
    }
    robot.drivetrain.driver_speed_max_set(std::min(cap, saved_cap));
  } else if (limited) {
    robot.drivetrain.driver_speed_max_set(saved_cap);
    limited = false;
  }
}
}  // namespace

// ---------------------------------------------------------------------------------------------------------
// Competition entry points
// ---------------------------------------------------------------------------------------------------------
void initialize() {
  register_routes();  // boots on Match 01: pick the route on the brain before each match

  motor_monitor::start();
  reaper::dashboard.dashboard_configure(team_theme::LOGO, motor_monitor::snapshot);  // name/logo/colors: team_theme.hpp
  reaper::dashboard.ui_initialize();
  reaper_splash::start();  // complete swing/strike/shatter in 3 s during calibration
  robot.configure_devices();
  printf("[Reaper] Reaper %s (EZ-Template %s) initializing...\n", REAPER_VERSION_STRING,
         EZ_TEMPLATE_VERSION_STRING);
  lift::initialize();

  default_constants();

  chassis.initialize(false);  // false = skip EZ's IMU loading bar (the Reaper splash replaces it)

  // VMP stage 1 only observes. All-zero assignments leave monitoring disabled.
  if (!vmp::start(RobotHardware::vmp_ports(), RobotHardware::VMP_CONSOLE_CSV))
    printf("[VMP] Invalid/duplicate ports or monitoring already started.\n");

  if (!localization::start(chassis, RobotHardware::localization_config()))
    printf("[Reaper] Localization configuration rejected.\n");
  if (!start_check::start(RobotHardware::localization_config()))  // [Reaper] start-position check
    printf("[Reaper] Start-position check could not start.\n");
  if (!slip::start(chassis))  // [Reaper] slip detection (settings at the top of slip.hpp)
    printf("[Slip] Off: needs a tracking wheel or chassis.drive_width_set() to compare against.\n");

  reaper_splash::finish();  // non-blocking; never starts an additional animation

  master.rumble(chassis.drive_imu_calibrated() ? "." : "---");
  if (!controller_ui::start()) printf("[Controller UI] Could not start display task.\n");
}

void disabled() {
  test_auton_end();  // a manual run must never outlive the robot being disabled
  lift::disable();
  roller::stop();
  reaper::routes::running_set(false);
}

void competition_initialize() {}

void autonomous() {
  chassis.pid_targets_reset();                // Resets PID targets to 0
  chassis.drive_imu_reset();                  // Reset gyro position to 0
  chassis.drive_sensor_reset();               // Reset drive sensors to 0
  start_check::apply_at_auton_start();        // [Reaper] odom = the route's start pose (corrected if slightly off), else 0,0,0
  chassis.drive_brake_set(MOTOR_BRAKE_HOLD);  // Set motors to hold. This helps autonomous consistency

  lift::enable();


  // Pose resets automatically 
  roller::stop();
  reaper::routes::run_selected();
  roller::stop();
}

void opcontrol() {
  chassis.drive_mode_set(ez::DISABLE, true);  // EZ only runs autonomous moves now; driving is Reaper's
  robot.drivetrain.brake_set(MOTOR_BRAKE_COAST);
  lift::enable();

  while (true) {
    if (!pros::competition::is_connected())
      test_auton_shortcut_iterate();
    else
      test_auton_end();  // never let a manual run continue under field control

    // While a manually launched auton is running it owns the robot. Keep looping so the test-auton
    // buttons can cancel it, but send no driver commands that would overwrite the autonomous outputs.
    if (test_auton_is_running()) {
      pros::delay(ez::util::DELAY_TIME);
      continue;
    }

    // Every button below comes from include/robot_controls.hpp -- change bindings there, not here.
    using C = RobotControls;
    vmp_drive_speed_limit();
    C::drive(robot.drivetrain);

    lift::driver_update(C::held(C::LIFT_UP), C::held(C::LIFT_DOWN), C::pressed(C::LIFT_RETURN));

    // [Reaper] Claw buttons (motor and / or pneumatic claw) go through the auto clamp (auto_clamp.hpp).
    if (C::pressed(C::AUTO_CLAMP_TOGGLE)) auto_clamp::toggle();
    auto_clamp::driver_update(C::held(C::CLAW_FORWARD), C::held(C::CLAW_REVERSE), C::pressed(C::CLAW_TOGGLE));

    roller::driver_update(C::held(C::ROLLER_TO_COLOR));

    pros::delay(ez::util::DELAY_TIME);  // This is used for timer calculations! Keep this ez::util::DELAY_TIME
  }
}
