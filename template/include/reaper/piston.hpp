#pragma once

// [Reaper] Pistons: one solenoid, or a group that fires together. Brain ports or a 3-wire expander.
#include <cstdint>
#include <initializer_list>
#include <vector>

#include "pros/adi.hpp"
#include "pros/rtos.hpp"

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
namespace reaper::piston_settings {
inline constexpr std::uint32_t DEFAULT_TRAVEL_MS = 250;  // how long a group waits before calling a move done
}  // namespace reaper::piston_settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
// One piston:
//   reaper::Piston clamp{'A'};             // brain port A
//   reaper::Piston wing{'B', 5};           // port B on a 3-wire expander in smart port 5
//   reaper::Piston claw{'C', 0, true};     // reversed: set(true) retracts it
//   clamp.set(true);  clamp.toggle();  clamp.get();
//
// Several pistons as one (used by lift sequences):
//   reaper::PistonGroup both{{&left, &right}, 300};   // 300 ms to finish moving
//   both.set(true);
namespace reaper {

class Piston {
 public:
  explicit Piston(int port, int expander_port = 0, bool reversed = false);

  void set(bool on);  // true = on (extended, unless reversed)
  void toggle() { set(!get()); }
  bool get() const { return on_; }  // the last state sent

  bool command_succeeded() const { return ok_; }  // false if the port refused the last set()
  std::uint32_t revision() const { return revision_; }  // goes up on every set()

 private:
  pros::adi::DigitalOut out_;
  bool reversed_;
  bool on_ = false, ok_ = true;
  std::uint32_t revision_ = 0;
};

class PistonGroup {
 public:
  struct Status {
    std::uint32_t revision;
    bool settled;  // travel time has passed since the last set()
    bool valid;    // every piston took the command and nobody changed one since
  };

  explicit PistonGroup(std::initializer_list<Piston*> pistons,
                       std::uint32_t travel_ms = piston_settings::DEFAULT_TRAVEL_MS);

  std::uint32_t set(bool on);  // returns this command's revision
  Status status();
  std::uint32_t travel_ms() const { return travel_; }
  bool empty() const { return pistons_.empty(); }

 private:
  pros::Mutex lock_;
  std::vector<Piston*> pistons_;
  std::vector<std::uint32_t> sent_;
  const std::uint32_t travel_;
  std::uint32_t started_ = 0, revision_ = 0;
};

}  // namespace reaper

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// A piston has no position sensor, so "done" is a timer: a group calls itself settled once travel_ms has
// passed since the last set(). It also remembers each piston's revision at that moment; if something else
// sets one of them afterwards, the group reports invalid instead of pretending it's still in control.
// The group's lock is taken with a timeout so a task that was stopped mid-call can never freeze it.
