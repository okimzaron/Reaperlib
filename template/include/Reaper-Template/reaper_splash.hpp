#pragma once

// [Reaper] Scythe splash animation shown while the IMUs calibrate.
#include <cstdint>
#include "liblvgl/lvgl.h"

// Boot overlay on LVGL's top layer, installed before the first dashboard load.
// The full animation runs on a 3000 ms timeline:
// swing 1400, windup 160, strike 90, crack 350, falling/fading shards 1000.
// Cleanup occurs on the first display timer callback at/after the deadline.
// This visual deadline never cancels or shortens sensor calibration.
namespace reaper_splash {
/// Shows the splash. Repeated calls are ignored. Startup wait is bounded.
void start();
/// Dashboard startup hook. Call only from the LVGL thread.
void start_on_ui_thread();
/// Compatibility notification; returns immediately. The animation completes
/// on its own deadline even if initialization finishes late or never calls this.
void finish();
/// Legacy name: now sets TOTAL animation duration, including the finale.
/// Default 3000 ms; clamped to at least 1620 ms. Call before start().
void min_duration_set(uint32_t ms);
/// True while the overlay is queued or visible.
bool active();
}  // namespace reaper_splash

// ============================================================================================================
// HOW IT WORKS: image data for the splash, in reaper_splash_assets.cpp. Generated from the splash art,
// so don't edit it by hand.
// ============================================================================================================
namespace reaper_splash_assets {
constexpr int SCREEN_W = 480, SCREEN_H = 240;

// Colours are snapped to RGB565 so nothing pops when art swaps in.
constexpr uint32_t BG_HEX = 0x080810;
constexpr uint32_t ART_HEX = 0xEFEBE7;
constexpr uint32_t CRACK_HEX = 0x7B8EAD;
constexpr uint32_t FLASH_HEX = 0xCEE3FF;
constexpr float GRAVITY = 1000.0f;  // px/s^2
constexpr float IMPACT_X = 279.4f, IMPACT_Y = 97.5f;
constexpr float MAX_RADIUS = 313.7f;  // impact -> farthest corner
constexpr uint32_t CRACK_MS = 550, BURST_MS = 1500;
constexpr uint32_t FADE_AFTER_MS = 500, FADE_MS = 600;
constexpr float LOOSEN_PX = 3.0f;

// Full logo (A8 alpha, tint with recolor) and where it sits on screen.
extern const lv_image_dsc_t scythe_full;
constexpr int ART_X = 139, ART_Y = 7;
constexpr int PIVOT_X = 138, PIVOT_Y = 173;  // swing pivot, image coords

struct Shard {
  int16_t v[3][2];       // cracked triangle (slightly inset so gaps read as cracks)
  int16_t vf[3][2];      // full triangle (before it cracks)
  float cx, cy;          // centroid
  float vx, vy;          // launch velocity, px/s
  float spin;            // deg/s
  uint16_t crack_ms;     // when the crack front reaches this shard
  uint16_t delay_ms;     // when this shard lets go during the fall
  int8_t tint[3];        // RGB offset added to the glass body colour
  const lv_image_dsc_t* piece;  // logo alpha clipped to this shard (or nullptr)
  int16_t piece_x, piece_y;     // top-left of the piece at rest (screen px)
};
extern const Shard shards[];
extern const int shard_count;
}  // namespace reaper_splash_assets
