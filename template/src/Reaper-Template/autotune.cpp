/*
This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

// [Reaper, idea from LightLib and RW-Template] PID auto-tuner.

#include "main.h"
#include "Reaper-Template/autotune.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "liblvgl/lvgl.h"
#include "pros/rtos.hpp"
#include "team_theme.hpp"

// ============================================================================================================
// TUNER
// ============================================================================================================
namespace autotune {
namespace {

// ---------------------------------------------------------------------------------------------------------
// What differs between drive, heading, turn and swing
// ---------------------------------------------------------------------------------------------------------
struct Motion {
  const char* name;          // "turn"
  const char* setter;        // "pid_turn_constants_set", for the line printed at the end
  const char* unit;          // "in", "deg", "mV"
  double distance, overshoot, kp_max, kp_seed, good_enough;
  int timeout_ms;
  bool magnitude;            // heading: score the size of the reading, there is no target to reach
  void (*set)(const ez::PID::Constants& c);
  ez::PID::Constants (*get)();
  double (*read)();
  void (*move)(double target, double relative, int speed);  // target = start + relative (absolute reading)
};

ez::e_swing swing_side = ez::LEFT_SWING;

double average_voltage(std::vector<pros::Motor>& motors) {
  if (motors.empty()) return 0;
  double sum = 0;
  for (auto& m : motors) sum += m.get_voltage();
  return sum / motors.size();
}

const Motion DRIVE_MOTION = {
    "drive", "pid_drive_constants_set", "in", 24, 0.5, 60, 2, 1.0, 4000, false,
    [](const ez::PID::Constants& c) { chassis.pid_drive_constants_set(c.kp, c.ki, c.kd, c.start_i); },
    [] { return chassis.pid_drive_constants_get(); },
    [] { return (chassis.drive_sensor_left() + chassis.drive_sensor_right()) / 2.0; },
    [](double, double relative, int speed) { chassis.pid_drive_set(relative, speed); }};

const Motion HEADING_MOTION = {
    "heading", "pid_heading_constants_set", "mV", 48, 3000, 40, 1, 0, 8000, true,
    [](const ez::PID::Constants& c) { chassis.pid_heading_constants_set(c.kp, c.ki, c.kd, c.start_i); },
    [] { return chassis.pid_heading_constants_get(); },
    [] { return average_voltage(chassis.left_motors) - average_voltage(chassis.right_motors); },
    [](double, double relative, int speed) { chassis.pid_drive_set(relative, speed, false, true); }};

const Motion TURN_MOTION = {
    "turn", "pid_turn_constants_set", "deg", 90, 2, 20, 0.5, 1.0, 3000, false,
    [](const ez::PID::Constants& c) { chassis.pid_turn_constants_set(c.kp, c.ki, c.kd, c.start_i); },
    [] { return chassis.pid_turn_constants_get(); },
    [] { return chassis.drive_imu_get(); },
    [](double target, double, int speed) { chassis.pid_turn_set(target, speed); }};

const Motion SWING_MOTION = {
    "swing", "pid_swing_constants_set", "deg", 90, 2, 30, 1, 1.5, 3000, false,
    [](const ez::PID::Constants& c) { chassis.pid_swing_constants_set(c.kp, c.ki, c.kd, c.start_i); },
    [] { return chassis.pid_swing_constants_get(); },
    [] { return chassis.drive_imu_get(); },
    [](double target, double, int speed) { chassis.pid_swing_set(swing_side, target, speed); }};

// ---------------------------------------------------------------------------------------------------------
// Sampler: a background task that watches each run every 10 ms
// ---------------------------------------------------------------------------------------------------------
// The tuner fills in the setup fields while `active` is false, then sets it; only the sampler touches the
// result fields until the tuner clears `active` again and `busy` drops.
struct Sampler {
  std::atomic<bool> active{false}, busy{false}, timed_out{false};
  double (*read)() = nullptr;
  double target = 0, start = 0, sign = 1, dead_band = 0;
  bool magnitude = false;
  std::uint32_t t0 = 0, timeout_ms = 0;
  // results
  double overshoot = 0;  // furthest past the target (magnitude mode: largest reading)
  int crossings = 0;     // times it went from one side of the target to the other, past the dead band
  int side = 0;
  int tick = 0;
} sampler;

pros::task_t sampler_task = nullptr;

void sampler_loop(void*) {
  while (true) {
    if (sampler.active.load()) {
      sampler.busy.store(true);
      const double value = sampler.read();
      const double error = value - sampler.target;
      double plot;
      if (sampler.magnitude) {
        sampler.overshoot = std::max(sampler.overshoot, std::abs(error));
        plot = std::abs(error);
      } else {
        sampler.overshoot = std::max(sampler.overshoot, sampler.sign * error);
        plot = sampler.sign * (value - sampler.start);  // progress toward the target, always upward
      }
      const int side = error > sampler.dead_band ? 1 : error < -sampler.dead_band ? -1 : 0;
      if (side != 0) {
        if (sampler.side != 0 && side != sampler.side) ++sampler.crossings;
        sampler.side = side;
      }
      if (++sampler.tick % 2 == 0) screen::sample(plot);
      // A run that never settles (a kP that oscillates forever) would hold pid_wait() up. Disabling the drive
      // makes pid_wait() return, and the run counts as unstable.
      if (!sampler.timed_out.load() && pros::millis() - sampler.t0 > sampler.timeout_ms) {
        sampler.timed_out.store(true);
        chassis.drive_mode_set(ez::DISABLE, true);
      }
      sampler.busy.store(false);
    }
    pros::delay(10);
  }
}

// ---------------------------------------------------------------------------------------------------------
// State for the tune in progress
// ---------------------------------------------------------------------------------------------------------
std::atomic<bool> tuning{false};
Motion motion_copy{};                 // static, not on the tuner's stack: cancel() runs after that task is deleted
const Motion* current = nullptr;
ez::PID::Constants saved{};  // constants from before the tune, put back if it is cancelled
int run_count = 0;
const char* step_text = "";

struct Run {
  double overshoot = 0, final_error = 0, score = 0;
  int crossings = 0, wait_ms = 0;
  bool timed_out = false, oscillates = false, settled = false;
};

void show_status(double kp, double kd, const Run* last) {
  char title[64], status[64], bottom[64], c0[16], c1[16], c2[16];
  std::snprintf(title, sizeof(title), "Auto-tune: %s    run %d", current->name, run_count);
  std::snprintf(status, sizeof(status), "%s    kP %.3f  kD %.3f", step_text, kp, kd);
  if (last && current->magnitude)
    std::snprintf(bottom, sizeof(bottom), "Last run: peak %.0f mV, %d crossings    Tap to hide", last->overshoot,
                  last->crossings);
  else if (last)
    std::snprintf(bottom, sizeof(bottom), "Last: over %.2f  error %.2f  %d ms  score %.2f    Tap to hide",
                  std::max(0.0, last->overshoot), last->final_error, last->wait_ms, last->score);
  else
    std::snprintf(bottom, sizeof(bottom), "Tap to hide");
  screen::text(title, status, bottom);

  std::snprintf(c0, sizeof(c0), "TUNE %s %d", current->name, run_count);
  std::snprintf(c1, sizeof(c1), "P%.2f D%.2f", kp, kd);
  std::snprintf(c2, sizeof(c2), "%s", step_text);
  controller_ui::override_set(c0, c1, c2);
}

// Parks the drive and waits for the robot to stop (vmp::wait_quiet returns at once when there is no IMU).
void park() {
  chassis.drive_mode_set(ez::DISABLE, true);
  pros::delay(80);
  vmp::wait_quiet(500);
}

// One run: apply (kp, kd), move from wherever the robot is, and measure. `sign` alternates between runs so each
// run ends where the next one starts.
Run probe(const Motion& m, double kp, double kd, double sign, int speed) {
  ++run_count;
  m.set({kp, 0, kd, 0});
  show_status(kp, kd, nullptr);
  park();

  const double start = m.read();
  sampler.read = m.read;
  sampler.start = start;
  sampler.sign = sign;
  sampler.magnitude = m.magnitude;
  sampler.target = m.magnitude ? 0 : start + sign * m.distance;
  sampler.dead_band = m.overshoot * 0.3;
  sampler.overshoot = m.magnitude ? 0 : -m.distance;
  sampler.crossings = 0;
  sampler.side = m.magnitude ? 0 : -static_cast<int>(sign);
  sampler.tick = 0;
  sampler.timeout_ms = m.timeout_ms;
  sampler.timed_out.store(false);
  screen::run_begin(m.magnitude ? m.overshoot : m.distance, m.magnitude ? m.overshoot * 2 : m.distance * 1.5);
  sampler.t0 = pros::millis();
  sampler.active.store(true);

  m.move(sampler.target, sign * m.distance, speed);
  chassis.pid_wait();
  Run r;
  r.wait_ms = static_cast<int>(pros::millis() - sampler.t0);
  pros::delay(200);  // keep watching: drift after pid_wait() ends still counts

  sampler.active.store(false);
  for (int i = 0; i < 30 && sampler.busy.load(); ++i) pros::delay(1);

  r.overshoot = sampler.overshoot;
  r.crossings = sampler.crossings;
  r.timed_out = sampler.timed_out.load();
  r.final_error = m.magnitude ? 0 : std::abs(m.read() - sampler.target);
  r.score = 3 * r.final_error + 2 * std::max(0.0, r.overshoot) + 0.001 * r.wait_ms;
  r.oscillates = r.timed_out || r.crossings >= 3 || r.overshoot > m.overshoot;
  r.settled = !r.timed_out && r.final_error <= m.overshoot;
  park();

  if (m.magnitude)
    printf("[Autotune][%s] run %d  kP %.3f kD %.3f | peak %.0f mV, %d crossings%s -> %s\n", m.name, run_count, kp,
           kd, r.overshoot, r.crossings, r.timed_out ? ", timed out" : "", r.oscillates ? "OSCILLATES" : "steady");
  else
    printf("[Autotune][%s] run %d  kP %.3f kD %.3f | over %.2f %s, error %.2f, %d crossings, %d ms, score %.2f%s -> %s\n",
           m.name, run_count, kp, kd, std::max(0.0, r.overshoot), m.unit, r.final_error, r.crossings, r.wait_ms,
           r.score, r.timed_out ? ", timed out" : "", r.oscillates ? "OSCILLATES" : "steady");
  show_status(kp, kd, &r);
  return r;
}

void finish_display(const Motion& m, bool ok, bool good, double kp, double kd) {
  char title[64], status[64], c0[16], c1[16], c2[16];
  std::snprintf(title, sizeof(title), "Auto-tune: %s %s (%d runs)", m.name, ok ? "done" : "stopped", run_count);
  std::snprintf(status, sizeof(status), "%s kP %.3f  kD %.3f  (applied, see terminal)",
                good ? "GOOD VALUES!" : ok ? "Result:" : "Safe value:", kp, kd);
  screen::text(title, status, "Copy the values into default_constants().    Tap to hide");
  std::snprintf(c0, sizeof(c0), "%s", good ? "GOOD VALUES!" : ok ? "TUNE DONE" : "TUNE FAILED");
  std::snprintf(c1, sizeof(c1), "P%.3f", kp);
  std::snprintf(c2, sizeof(c2), "D%.3f", kd);
  controller_ui::override_set(c0, c1, c2, 60000);
}

// ---------------------------------------------------------------------------------------------------------
// The search
// ---------------------------------------------------------------------------------------------------------
Result tune(Motion m, const Options& o) {
  Result result;
  if (pros::competition::is_connected()) {
    printf("[Autotune] Not running: unplug the field controller / competition switch first.\n");
    return result;
  }
  if (tuning.exchange(true)) {
    printf("[Autotune] A tune is already running.\n");
    return result;
  }
  if (o.distance > 0) m.distance = o.distance;
  if (o.overshoot > 0) m.overshoot = o.overshoot;
  if (o.kp_max > 0) m.kp_max = o.kp_max;
  if (o.good_enough > 0) m.good_enough = o.good_enough;
  const int speed = std::clamp(o.speed, 20, 127);
  const int max_runs = std::max(2, o.max_runs);

  if (!sampler_task)
    sampler_task = pros::c::task_create(sampler_loop, nullptr, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT,
                                        "Reaper Autotune");
  if (!sampler_task) {
    printf("[Autotune] Could not start the sampler task.\n");
    tuning.store(false);
    return result;
  }

  motion_copy = m;
  current = &motion_copy;
  saved = m.get();
  run_count = 0;
  screen::show();
  const int battery = static_cast<int>(pros::battery::get_capacity());
  printf("[Autotune][%s] starting from kP %.3f kD %.3f, battery %d%%\n", m.name, saved.kp, saved.kd, battery);
  if (battery < 60) printf("[Autotune][%s] Battery is low: results from a low battery won't match a full one.\n", m.name);

  double kp_start = saved.kp > 0.001 ? saved.kp : m.kp_seed;
  double sign = 1;
  auto run = [&](double kp, double kd) {
    Run r = probe(m, kp, kd, sign, speed);
    sign = -sign;
    return r;
  };
  auto past = [&](const Run& r) { return std::max(0.0, r.overshoot); };

  // ---- Step 1: highest kP (kD = 0) that doesn't overshoot ---------------------------------------------------
  step_text = "Step 1: kP";
  double p_low = 0, p_high = 0, peak_low = 0, peak_high = 0;
  double kp = std::min(kp_start, m.kp_max);
  int runs = 0;
  while (runs < max_runs) {
    Run r = run(kp, 0);
    ++runs;
    if (r.oscillates) {
      p_high = kp;
      peak_high = past(r);
      break;
    }
    p_low = kp;
    peak_low = past(r);
    if (kp >= m.kp_max) {  // never overshot, even at the limit
      p_high = 0;
      break;
    }
    kp = std::min(kp * 2, m.kp_max);
  }
  if (p_low == 0) {  // the very first kP already overshot: search below it (p_high is that kP)
    p_low = p_high * 0.05;
    peak_low = 0;
  }
  // Regula falsi: aim for the kP whose overshoot lands on the limit.
  while (p_high > 0 && runs < max_runs && (p_high - p_low) / p_high > 0.05) {
    double frac = (peak_high - peak_low) > 1e-3 ? (m.overshoot - peak_low) / (peak_high - peak_low) : 0.5;
    frac = std::clamp(frac, 0.15, 0.85);
    kp = p_low + frac * (p_high - p_low);
    Run r = run(kp, 0);
    ++runs;
    if (r.oscillates) {
      p_high = kp;
      peak_high = past(r);
    } else {
      p_low = kp;
      peak_low = past(r);
    }
  }
  const double kp_boundary = p_low;
  const double kp_boosted = std::min(kp_boundary * 1.3, m.kp_max);
  printf("[Autotune][%s] step 1 done: highest kP without overshoot = %.3f\n", m.name, kp_boundary);

  // ---- Step 2: smallest kD that stops the overshoot at kP x 1.3 --------------------------------------------
  step_text = "Step 2: kD";
  const double kd_max = kp_boosted * 25;
  double d_low = 0, d_high = 0, peak_d_low = 0, peak_d_high = 0;
  double kd = saved.kd > 0.01 ? saved.kd : kp_boosted * 0.25;
  runs = 0;
  while (runs < max_runs) {
    Run r = run(kp_boosted, kd);
    ++runs;
    if (!r.oscillates) {
      d_high = kd;
      peak_d_high = past(r);
      break;
    }
    d_low = kd;
    peak_d_low = past(r);
    if (kd >= kd_max) break;
    kd = std::min(kd * 2.5, kd_max);
  }
  // Stop narrowing once the gap is under 5% of the first kD that worked. If step 1 never overshot (kP hit
  // kp_max), any kD works and there is nothing to narrow.
  const double kd_tolerance = kp_boundary < m.kp_max ? d_high * 0.05 : d_high;
  if (d_low == 0) {
    // The first kD already stopped it. kD = 0 at this kP overshoots (step 1 showed that), so search between.
    peak_d_low = std::max(peak_high, m.overshoot * 1.5);
  }
  if (d_high <= 0) {
    m.set({kp_boundary, 0, 0, 0});
    printf("[Autotune][%s] No kD stopped the overshoot at kP %.3f. Left kP at %.3f, kD 0.\n"
           "  Check for a loose wheel or a dragging mechanism, or raise `overshoot` in the Options.\n",
           m.name, kp_boosted, kp_boundary);
    printf("  chassis.%s(%.3f, 0.0, 0.0);\n", m.setter, kp_boundary);
    finish_display(m, false, false, kp_boundary, 0);
    result = {false, kp_boundary, 0, 0, run_count};
    current = nullptr;
    tuning.store(false);
    return result;
  }
  // Regula falsi on kD: overshoot goes down as kD goes up.
  while (runs < max_runs && d_high - d_low > kd_tolerance) {
    double frac = (peak_d_low - peak_d_high) > 1e-3 ? (peak_d_low - m.overshoot) / (peak_d_low - peak_d_high) : 0.5;
    frac = std::clamp(frac, 0.15, 0.85);
    kd = d_low + frac * (d_high - d_low);
    Run r = run(kp_boosted, kd);
    ++runs;
    if (r.oscillates) {
      d_low = kd;
      peak_d_low = past(r);
    } else {
      d_high = kd;
      peak_d_high = past(r);
    }
  }
  double best_kp = kp_boosted, best_kd = d_high, best_score = 0;
  bool good = false;
  printf("[Autotune][%s] step 2 done: kP %.3f kD %.3f\n", m.name, best_kp, best_kd);

  // ---- Step 3: push kP while the score keeps improving (not for heading) -----------------------------------
  if (!m.magnitude) {
    step_text = "Step 3: speed";
    Run base = run(best_kp, best_kd);
    if (base.oscillates || !base.settled) {
      printf("[Autotune][%s] step 3 skipped: the step 2 values didn't settle on a repeat run.\n", m.name);
    } else {
      best_score = base.score;
      good = best_score <= m.good_enough;
      double kp3 = best_kp * 1.15, kd3 = best_kd;
      enum class Pending { none, worse, unstable } pending = Pending::none;
      runs = 0;
      while (!good && runs < max_runs) {
        if (kp3 > m.kp_max || kd3 > kp3 * 25) break;
        Run r = run(kp3, kd3);
        ++runs;
        if (r.oscillates || !r.settled) {
          if (pending != Pending::unstable) {
            pending = Pending::unstable;  // one bad run can be noise: try once more before adding kD
          } else {
            pending = Pending::none;
            kd3 *= 1.25;
          }
          continue;
        }
        if (r.score <= best_score) {
          best_kp = kp3;
          best_kd = kd3;
          best_score = r.score;
          pending = Pending::none;
          good = best_score <= m.good_enough;
          kp3 *= 1.15;
        } else if (pending != Pending::worse) {
          pending = Pending::worse;  // confirm before stopping
        } else {
          break;
        }
      }
    }
  }

  m.set({best_kp, 0, best_kd, 0});
  printf("[Autotune][%s] DONE after %d runs%s. Was kP %.3f kD %.3f. Paste into default_constants():\n", m.name,
         run_count, good ? " (good enough, stopped early)" : "", saved.kp, saved.kd);
  printf("  chassis.%s(%.3f, 0.0, %.3f);\n", m.setter, best_kp, best_kd);
  finish_display(m, true, good, best_kp, best_kd);
  result = {true, best_kp, best_kd, best_score, run_count};
  current = nullptr;
  tuning.store(false);
  return result;
}

}  // namespace

Result drive(const Options& options) { return tune(DRIVE_MOTION, options); }
Result heading(const Options& options) { return tune(HEADING_MOTION, options); }
Result turn(const Options& options) { return tune(TURN_MOTION, options); }
Result swing(ez::e_swing side, const Options& options) {
  swing_side = side;
  return tune(SWING_MOTION, options);
}

bool running() { return tuning.load(); }

void cancel() {
  sampler.active.store(false);
  if (!tuning.exchange(false)) return;
  if (current) {
    current->set(saved);
    printf("[Autotune][%s] Cancelled after %d runs. Put kP %.3f kD %.3f back.\n", current->name, run_count, saved.kp,
           saved.kd);
    current = nullptr;
  }
  screen::text("Auto-tune cancelled", "The constants from before the tune are back.", "Tap to hide");
  controller_ui::override_set("TUNE CANCELLED", "old values", "are back", 5000);
}

}  // namespace autotune

// ============================================================================================================
// BRAIN SCREEN
// ============================================================================================================
// Threading: LVGL may only be touched from the display task (see display.cpp). The tuner never calls LVGL. It
// writes plain values below, and a 100 ms LVGL timer, created once through lv_async_call like the splash and
// dashboard, copies them into the widgets.

namespace autotune::screen {
namespace {
constexpr int POINTS = 200;     // 200 points x 20 ms = 4 s of graph
constexpr int SCALE = 100;      // chart values are integers: store hundredths

// ---- written by the tuner -------------------------------------------------------------------------------
std::atomic<bool> requested{false}, ready{false}, visible{false};
std::atomic<unsigned> text_seq{0};  // odd while text_buf is being written
char text_buf[3][64] = {};
std::atomic<unsigned> run_id{0};
std::atomic<int> target_value{0}, full_scale_value{1};
std::atomic<int> trace_count{0};
std::atomic<int> trace[POINTS];

// ---- display task only ----------------------------------------------------------------------------------
lv_obj_t *root = nullptr, *title_label = nullptr, *status_label = nullptr, *bottom_label = nullptr;
lv_obj_t* chart = nullptr;
lv_chart_series_t *target_series = nullptr, *trace_series = nullptr;
unsigned shown_text_seq = ~0u, shown_run = ~0u;
int drawn = 0;
bool shown = false;

lv_obj_t* label_make(lv_obj_t* parent, int x, int y, int w, const lv_font_t* font, std::uint32_t color) {
  lv_obj_t* label = lv_label_create(parent);
  lv_obj_set_pos(label, x, y);
  lv_obj_set_width(label, w);
  lv_label_set_long_mode(label, LV_LABEL_LONG_CLIP);
  lv_obj_set_style_text_font(label, font, 0);
  lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
  lv_label_set_text(label, "");
  return label;
}

void set_shown(bool on) {
  if (!root || on == shown) return;
  if (on) lv_obj_remove_flag(root, LV_OBJ_FLAG_HIDDEN);
  else lv_obj_add_flag(root, LV_OBJ_FLAG_HIDDEN);
  shown = on;
}

void tap_cb(lv_event_t*) { set_shown(false); }  // hidden until the next run starts

void tick_cb(lv_timer_t*) {
  if (!root) return;
  if (!visible.load()) {
    set_shown(false);
    return;
  }

  const unsigned run = run_id.load();
  if (run != shown_run) {  // new run: clear the graph and show the overlay again
    shown_run = run;
    drawn = 0;
    const int full = std::max(1, full_scale_value.load());
    lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_Y, 0, full);
    lv_chart_set_all_value(chart, trace_series, LV_CHART_POINT_NONE);
    lv_chart_set_all_value(chart, target_series, target_value.load());
    set_shown(true);
  }

  const int count = std::min(trace_count.load(), POINTS);
  if (count > drawn) {
    for (int i = drawn; i < count; ++i) lv_chart_set_value_by_id(chart, trace_series, i, trace[i].load());
    drawn = count;
    lv_chart_refresh(chart);
  }

  const unsigned seq = text_seq.load();
  if (!(seq & 1u) && seq != shown_text_seq) {
    char copy[3][64];
    std::memcpy(copy, text_buf, sizeof(copy));
    if (text_seq.load() == seq) {
      shown_text_seq = seq;
      lv_label_set_text(title_label, copy[0]);
      lv_label_set_text(status_label, copy[1]);
      lv_label_set_text(bottom_label, copy[2]);
    }
  }
}

void build_async(void*) {
  const int w = lv_display_get_horizontal_resolution(nullptr);
  const int h = lv_display_get_vertical_resolution(nullptr);

  root = lv_obj_create(lv_layer_top());
  lv_obj_set_pos(root, 0, 0);
  lv_obj_set_size(root, w, h);
  lv_obj_set_style_pad_all(root, 0, 0);
  lv_obj_set_style_border_width(root, 0, 0);
  lv_obj_set_style_radius(root, 0, 0);
  lv_obj_set_style_bg_color(root, lv_color_hex(team_theme::PAGE), 0);
  lv_obj_set_style_bg_opa(root, LV_OPA_COVER, 0);
  lv_obj_remove_flag(root, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(root, LV_OBJ_FLAG_CLICKABLE);  // blocks the dashboard while shown; a tap hides it
  lv_obj_add_event_cb(root, tap_cb, LV_EVENT_CLICKED, nullptr);

  title_label = label_make(root, 12, 6, w - 24, &lv_font_montserrat_18, team_theme::TEXT);
  status_label = label_make(root, 12, 30, w - 24, &lv_font_montserrat_14, team_theme::TEXT);

  chart = lv_chart_create(root);
  lv_obj_set_pos(chart, 12, 52);
  lv_obj_set_size(chart, w - 24, h - 52 - 34);
  lv_obj_remove_flag(chart, LV_OBJ_FLAG_CLICKABLE);  // taps go to root
  lv_chart_set_type(chart, LV_CHART_TYPE_LINE);
  lv_chart_set_point_count(chart, POINTS);
  lv_chart_set_div_line_count(chart, 4, 0);
  lv_obj_set_style_bg_color(chart, lv_color_hex(team_theme::CARD), 0);
  lv_obj_set_style_border_color(chart, lv_color_hex(team_theme::BORDER), 0);
  lv_obj_set_style_line_color(chart, lv_color_hex(team_theme::BORDER), LV_PART_MAIN);  // grid lines
  lv_obj_set_style_line_opa(chart, LV_OPA_30, LV_PART_MAIN);
  lv_obj_set_style_line_width(chart, 2, LV_PART_ITEMS);
  lv_obj_set_style_size(chart, 0, 0, LV_PART_INDICATOR);  // no dots on the points
  target_series = lv_chart_add_series(chart, lv_color_hex(team_theme::STATUS_CAUTION), LV_CHART_AXIS_PRIMARY_Y);
  trace_series = lv_chart_add_series(chart, lv_color_hex(team_theme::TEXT), LV_CHART_AXIS_PRIMARY_Y);
  lv_chart_set_all_value(chart, trace_series, LV_CHART_POINT_NONE);

  bottom_label = label_make(root, 12, h - 26, w - 24, &lv_font_montserrat_14, team_theme::TEXT);

  lv_obj_add_flag(root, LV_OBJ_FLAG_HIDDEN);
  lv_timer_create(tick_cb, 100, nullptr);
  ready.store(true);
}
}  // namespace

void show() {
  if (!requested.exchange(true)) {
    if (lv_async_call(build_async, nullptr) != LV_RESULT_OK) {
      requested.store(false);  // no screen; the tuner still runs and prints
      return;
    }
    for (int i = 0; i < 100 && !ready.load(); ++i) pros::delay(5);
  }
  visible.store(true);
}

void text(const char* title, const char* status, const char* bottom) {
  const char* lines[3] = {title, status, bottom};
  text_seq.fetch_add(1);
  for (int i = 0; i < 3; ++i)
    if (lines[i]) std::snprintf(text_buf[i], sizeof(text_buf[i]), "%s", lines[i]);
  text_seq.fetch_add(1);
}

void run_begin(double target, double full_scale) {
  trace_count.store(0);
  target_value.store(static_cast<int>(std::lround(target * SCALE)));
  full_scale_value.store(std::max(1, static_cast<int>(std::lround(full_scale * SCALE))));
  run_id.fetch_add(1);
}

void sample(double value) {
  const int i = trace_count.load();
  if (i >= POINTS || !std::isfinite(value)) return;
  trace[i].store(static_cast<int>(std::lround(std::clamp(value, -1e6, 1e6) * SCALE)));
  trace_count.store(i + 1);
}

}  // namespace autotune::screen
