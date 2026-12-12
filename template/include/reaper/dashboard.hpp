#pragma once

// [Reaper] Touch dashboard: Home, Routes, Motors and Sensors pages. Guide: https://reaperlib.online/docs/#brain-screen
#include <atomic>
#include "Reaper-Template/touch_gate.hpp"
#include <vector>
#include <functional>
#include <array>
#include "Reaper-Template/motor_monitor.hpp"
#include "reaper/routes.hpp"
#include "liblvgl/lvgl.h"

namespace reaper {
class Dashboard {
 public:
  Dashboard() = default;
  // Optional first-load hook runs on the LVGL thread before the screen becomes visible.
  void ui_initialize(void (*before_load)() = nullptr);
  void ui_show();
  bool ui_enabled() const;
  void dashboard_configure(const void* logo, std::function<std::vector<MotorStatus>()> provider);
 private:
  void (*before_load_)() = nullptr;
  detail::TouchGate touch_;
  static void touch_event_cb(lv_event_t* event);
  bool accept_touch(lv_event_t* event);
  enum class View { Home, Routes, Motors, Sensors };
  View view_ = View::Home;
  const void* logo_ = nullptr;
  std::function<std::vector<MotorStatus>()> motor_provider_;
  std::array<lv_obj_t*, 4> nav_{};
  lv_obj_t *home_panel_ = nullptr, *routes_panel_ = nullptr, *motors_panel_ = nullptr;
  // Sensors page (VMP): one card per IMU slot, a warning line and a "zero tilt" button.
  lv_obj_t *sensors_panel_ = nullptr, *sensors_warning_ = nullptr, *tilt_zero_button_ = nullptr;
  struct SensorCard { lv_obj_t *box, *title, *body; };
  std::array<SensorCard, 3> sensor_cards_{};
  std::array<int, 3> sensor_slots_{};  // VMP slot shown on each card (only IMUs with a port get a card)
  int sensor_count_ = 0;
  void build_sensors_page(int width, int height);
  void refresh_sensors();
  static void tilt_zero_cb(lv_event_t* event);
  lv_obj_t *home_status_ = nullptr, *motor_page_label_ = nullptr;
  lv_obj_t* home_start_ = nullptr;  // [Reaper] start-position check line on the Home page
  void refresh_start_check();
  lv_obj_t* roller_label_ = nullptr;  // Motors page: live optical colour readout
  void refresh_roller();
  lv_obj_t *motor_prev_ = nullptr, *motor_next_ = nullptr;
  struct MotorCard { lv_obj_t *box, *icon, *name, *status, *temperature; };
  std::vector<MotorCard> motor_cards_;
  int motor_page_ = 0, motor_pages_ = 1, motor_tick_ = 0;
  void set_view(View view);
  void build_dashboard(int width, int height);
  void refresh_motors();
  static void nav_button_cb(lv_event_t* event);
  static void motor_page_cb(lv_event_t* event);
  int match_selected_ = 0;
  int skills_selected_ = 0;
  bool skills_panel_ = false;
  int grid_width_ = 0;
  int grid_height_ = 0;
  unsigned seen_revision_ = 0;  // routes::revision() last drawn
  std::atomic<bool> ui_requested_{false}, ui_ready_{false}, ui_dirty_{false};
  lv_obj_t *screen_ = nullptr, *list_panel_ = nullptr, *status_label_ = nullptr;
  lv_obj_t *color_button_ = nullptr, *color_label_ = nullptr;
  lv_obj_t *autons_tab_ = nullptr, *skills_tab_ = nullptr;
  lv_timer_t* refresh_timer_ = nullptr;
  std::vector<lv_obj_t*> entry_buttons_;
  bool selection_allowed() const;
  void select(bool skills, int index);
  void set_panel(bool skills);
  void build_ui();
  void rebuild_entry_list();
  void refresh_ui();
  static void build_ui_async(void* context);
  static void show_ui_async(void* context);
  static void refresh_timer_cb(lv_timer_t* timer);
  static void entry_button_cb(lv_event_t* event);
  static void tab_button_cb(lv_event_t* event);
  static void color_button_cb(lv_event_t* event);
};
extern Dashboard dashboard;  // the one brain-screen dashboard
}  // namespace reaper
