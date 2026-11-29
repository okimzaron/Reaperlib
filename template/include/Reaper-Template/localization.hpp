#pragma once

// [Reaper] Localization: keeps the robot's X/Y honest with distance sensors aimed at the field walls.
// Runs RW-Template's particle filter (rw/mcl.cpp) in a background task and gently nudges EZ's odometry.
// Wall resets (distance_reset) snap one axis to a wall on demand.
// Sensor ports and positions: robot_hardware.hpp. Guide: https://reaperlib.online/docs/#localization
#include "Reaper-Template/localization_core.hpp"
#include "Reaper-Template/drive/drive.hpp"
namespace localization {
// Call once, after chassis.initialize(). Port 0 disables a distance sensor.
bool start(ez::Drive& chassis, const Config& config);
// Reset the actual EZ pose. Filter automatically recenters on the next sample.
void set_pose(Pose pose);
Pose getPose();
Diagnostics diagnostics();

// [Reaper] "Am I sure where I am?" for routes:
//   if (!localization::confident()) localization::distance_reset(localization::Sensor::left, 150);
// confident(): localization is running, the filter's spread is at most max_spread_in on both axes, and it
// isn't lost(). False when no distance sensors are configured (it can't tell).
// lost(): a wheel slip hasn't been confirmed by a reading yet, the filter and odometry disagree by more
// than 4 in, or the spread is over 6 in. A wall reset or a few accepted readings clear it.
bool confident(double max_spread_in = 1.5);
bool lost();

// Snap one axis of the position to a wall seen by `sensor`. The robot must be stopped (vmp::settle() is
// the easy way). False means rejected; last_reset_result() says why.
//
// average_ms = 0 uses a single reading. Above 0, readings are collected for that long (at the sensor's update
// rate, ~35 ms each) and the median is used, which is steadier; 150 is a good value. The reset is refused if
// the readings disagree by more than an inch (something moved in front of the sensor) or the robot moved.
bool distance_reset(Sensor sensor, std::uint32_t average_ms = 0);

enum class ResetResult {
  None,           // no reset attempted yet
  Applied,        // position corrected
  NotRunning,     // localization not started, or no distance sensors configured
  NoReading,      // sensor unplugged, out of range, or every reading failed the confidence check
  TooFewReadings, // averaging got fewer than 3 good readings
  Unsteady,       // averaged readings spread over 1 inch: something moved in front of the sensor
  RobotMoved,     // the robot moved while readings were being collected
  Blocked,        // a field element in include/field_map.hpp is between the sensor and the wall
  Refused,        // reading not square to a wall, robot not settled, or jump over DISTANCE_RESET_MAX_JUMP
  NotSettled,     // [Reaper] contact_reset(): the robot was still moving / bouncing when the wait ran out
};
// [Reaper] Contact reset: snap odometry to a known contact pose (field_map.hpp) while the robot is pressed
// against that element. Call it after pushing in, e.g. with the aligner on a goal or at a match loader:
//   chassis.pid_drive_set(10_in, 60);
//   chassis.pid_wait();
//   localization::contact_reset(field_map::GOAL_1);
// The hit makes the robot, and a sprung tracking wheel, bounce. So it first waits (up to settle_ms) for the
// drive to stop and the IMU to go quiet, then resets. Any drift or bounced counts before that are wiped out.
// Doesn't need distance sensors. False means refused; last_reset_result() says why (NotSettled, or Refused
// when odometry was further than contact.max_jump / max_turn from the contact).
bool contact_reset(const Contact& contact, std::uint32_t settle_ms = 500);

ResetResult last_reset_result();
const char* reset_result_name(ResetResult result);
}  // namespace localization
