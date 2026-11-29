// [Reaper, idea from RW-Template] Brain screen for the auto-tuner. See autotune_screen.hpp.
//
// Threading: LVGL may only be touched from the display task (see display.cpp). The tuner never calls LVGL. It
// writes plain values below, and a 100 ms LVGL timer, created once through lv_async_call like the splash and
// dashboard, copies them into the widgets.

#include "autotune_screen.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "liblvgl/lvgl.h"
#include "pros/rtos.hpp"
#include "team_theme.hpp"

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
