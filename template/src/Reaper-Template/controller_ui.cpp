// [Reaper] Controller screen task. Writes one row at a time (the controller only takes ~1 every 50 ms).

#include "main.h"
#include "Reaper-Template/controller_ui.hpp"
#include "Reaper-Template/vmp_settings.hpp"
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace controller_ui {
namespace {
pros::task_t worker = nullptr;

// Override text. Written by one task at a time (the auto-tuner), read by the display task. A sequence counter
// instead of a lock: it is odd while the text is being written, and the reader skips a pass that saw it change.
std::atomic<unsigned> override_seq{0};
std::atomic<bool> override_on{false};
std::atomic<std::uint32_t> override_until{0};  // pros::millis() deadline, 0 = no deadline
char override_text[3][16] = {};

// Rumble asked for by another task (must point at a string literal). Sent on the next pass.
std::atomic<const char*> pending_rumble{nullptr};

// Copies the override text into out. False when no override is showing or the text was mid-write.
bool override_read(char (&out)[3][16]) {
  if (!override_on.load()) return false;
  const std::uint32_t until = override_until.load();
  if (until != 0 && static_cast<std::int32_t>(pros::millis() - until) >= 0) {
    override_on.store(false);
    return false;
  }
  const unsigned before = override_seq.load();
  if (before & 1u) return false;
  std::memcpy(out, override_text, sizeof(out));
  return override_seq.load() == before;
}


// Exactly 15 visible columns, padded to erase old longer readings. Never
// silently truncate a number: values outside the display range show RANGE.
void line_format(char (&out)[16], int row, const ez::Drive::LocalizationSample& pose,
                 const lift::Status& lift, const vmp::Warning& warning) {
  char text[80] = {};
  if (row == 1 && warning.alert == vmp::Alert::tipping) {
    std::snprintf(text, sizeof(text), "!TIPPING %.0fdeg", warning.tilt_deg);  // replaces the heading line
  } else if (row == 1 && warning.alert == vmp::Alert::sway) {
    std::snprintf(text, sizeof(text), "!LIFT SWAY");
  } else if (row == 0) {
    if (!pose.ready || !std::isfinite(pose.position.x) || !std::isfinite(pose.position.y))
      std::snprintf(text, sizeof(text), "X:--- Y:---");
    else if (pose.position.x < -999.9 || pose.position.x > 999.9 ||
             pose.position.y < -999.9 || pose.position.y > 999.9)
      std::snprintf(text, sizeof(text), "XY: RANGE");
    else std::snprintf(text, sizeof(text), "X%6.1f Y%6.1f", pose.position.x, pose.position.y);
  } else if (row == 1) {
    if (!pose.ready || !std::isfinite(pose.position.theta))
      std::snprintf(text, sizeof(text), "H:--- deg");
    else if (std::abs(pose.position.theta) > 99999.9)
      std::snprintf(text, sizeof(text), "H: RANGE");
    else std::snprintf(text, sizeof(text), "H:%.1f deg", pose.position.theta);
  } else {
    if (const char* error = lift::startup_message()) std::snprintf(text, sizeof(text), "%s", error);
    else if (lift.mode == lift::Mode::Fault || !std::isfinite(lift.position))
      std::snprintf(text, sizeof(text), "L: FAULT");
    else if (std::abs(lift.position) > 99999.9)
      std::snprintf(text, sizeof(text), "L: RANGE");
    else std::snprintf(text, sizeof(text), "L:%.1f mdeg", lift.position);
  }
  std::snprintf(out, sizeof(out), "%-15.15s", text);
}

void run(void*) {
  // One line per 100 ms, so the whole display refreshes about three times/s.
  // Controller I/O stays out of the 10 ms driver and lift control loops.
  char last[3][16] = {};
  uint32_t last_sent[3] = {};
  int row = 0;
  auto pose = chassis.localization_sample();
  auto lift_state = lift::get_status();
  auto warning = vmp::warning();
  vmp::Alert last_alert = vmp::Alert::none;
  while (true) {
    if (master.is_connected() == 1) {
      if (row == 0) {
        pose = chassis.localization_sample(); // coherent locked pose snapshot
        lift_state = lift::get_status();
      }
      warning = vmp::warning();  // every pass, so a tip warning shows within ~100 ms
      // A new tip / sway warning rumbles once. The rumble uses this pass's controller message slot.
      if (warning.alert != vmp::Alert::none && warning.alert != last_alert && vmp::settings::WARN_RUMBLE) {
        last_alert = warning.alert;
        master.rumble(warning.alert == vmp::Alert::tipping ? "---" : "-");
        pros::delay(100);
        continue;
      }
      last_alert = warning.alert;
      if (const char* pattern = pending_rumble.exchange(nullptr)) {
        master.rumble(pattern);
        pros::delay(100);
        continue;
      }
      char text[16];
      char override_lines[3][16];
      if (override_read(override_lines)) std::snprintf(text, sizeof(text), "%-15.15s", override_lines[row]);
      else line_format(text, row, pose, lift_state, warning);
      const auto now = pros::millis();
      if (std::strcmp(text, last[row]) != 0 || now - last_sent[row] >= 1000) {
        if (master.set_text(row, 0, text) == 1) {
          std::memcpy(last[row], text, sizeof(text));
          last_sent[row] = now;
        } // failed writes are retried on the next pass
      }
      row = (row + 1) % 3;
    } else {
      std::memset(last, 0, sizeof(last)); // repaint all lines after reconnect
      row = 0;
    }
    pros::delay(100);
  }
}
}

void override_set(const char* line0, const char* line1, const char* line2, unsigned hold_ms) {
  const char* lines[3] = {line0, line1, line2};
  override_seq.fetch_add(1);  // odd: being written
  for (int i = 0; i < 3; ++i) std::snprintf(override_text[i], sizeof(override_text[i]), "%s", lines[i] ? lines[i] : "");
  override_seq.fetch_add(1);  // even: complete
  override_until.store(hold_ms ? (pros::millis() + hold_ms) | 1u : 0);  // |1 so a deadline is never 0
  override_on.store(true);
}

void override_clear() { override_on.store(false); }

void rumble(const char* pattern) {
  if (pattern) pending_rumble.store(pattern);
}

bool start() {
  if (worker) return true;
  chassis.opcontrol_curve_display_toggle(false);
  worker = pros::c::task_create(run, nullptr, TASK_PRIORITY_DEFAULT,
                               TASK_STACK_DEPTH_DEFAULT, "Controller UI");
  if (!worker) chassis.opcontrol_curve_display_toggle(true);
  return worker != nullptr;
}
}
