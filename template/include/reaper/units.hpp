#pragma once

// [Reaper] Reaper units: distances, angles and times that can't be mixed up. 24_in, 90_deg, 500_ms.
#include <cmath>

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
namespace reaper::units::settings {
inline constexpr double TILE_INCHES = 24.0;  // one field tile
}  // namespace reaper::units::settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
// Write a number with its unit:
//   distance: 24_in  2_ft  1.5_tile  30_cm  300_mm
//   angle:    90_deg  1.57_rad
//   time:     500_ms  1.5_s
// A distance only goes where a distance is expected, so drive(90_deg) is a build error instead of a bug.
// Read the plain number back with .in() / .deg() / .rad() / .ms() / .s().
namespace reaper {

struct Length {
  double inches = 0;
  constexpr double in() const { return inches; }
  constexpr Length operator-() const { return {-inches}; }
};
struct Angle {
  double degrees = 0;
  constexpr double deg() const { return degrees; }
  constexpr double rad() const { return degrees * 3.14159265358979323846 / 180.0; }
  constexpr Angle operator-() const { return {-degrees}; }
};
struct Time {
  double millis = 0;
  constexpr double ms() const { return millis; }
  constexpr double s() const { return millis / 1000.0; }
};

// Same-unit maths: a + b, a - b, a * 2, a / 2, a / b (a plain ratio), and comparisons.
#define REAPER_UNIT_MATH(T, field)                                                                    \
  constexpr T operator+(T a, T b) { return {a.field + b.field}; }                                    \
  constexpr T operator-(T a, T b) { return {a.field - b.field}; }                                    \
  constexpr T operator*(T a, double k) { return {a.field * k}; }                                     \
  constexpr T operator*(double k, T a) { return {a.field * k}; }                                     \
  constexpr T operator/(T a, double k) { return {a.field / k}; }                                     \
  constexpr double operator/(T a, T b) { return a.field / b.field; }                                 \
  constexpr bool operator<(T a, T b) { return a.field < b.field; }                                   \
  constexpr bool operator>(T a, T b) { return a.field > b.field; }                                   \
  constexpr bool operator<=(T a, T b) { return a.field <= b.field; }                                 \
  constexpr bool operator>=(T a, T b) { return a.field >= b.field; }                                 \
  constexpr bool operator==(T a, T b) { return a.field == b.field; }                                 \
  constexpr bool operator!=(T a, T b) { return a.field != b.field; }
REAPER_UNIT_MATH(Length, inches)
REAPER_UNIT_MATH(Angle, degrees)
REAPER_UNIT_MATH(Time, millis)
#undef REAPER_UNIT_MATH

// Turns any angle into -180..180 (e.g. 270_deg -> -90_deg).
inline Angle wrap(Angle a) { return {std::remainder(a.degrees, 360.0)}; }

namespace literals {
// clang-format off
constexpr Length operator""_in(long double v)         { return {double(v)}; }
constexpr Length operator""_in(unsigned long long v)  { return {double(v)}; }
constexpr Length operator""_ft(long double v)         { return {double(v) * 12.0}; }
constexpr Length operator""_ft(unsigned long long v)  { return {double(v) * 12.0}; }
constexpr Length operator""_tile(long double v)       { return {double(v) * units::settings::TILE_INCHES}; }
constexpr Length operator""_tile(unsigned long long v){ return {double(v) * units::settings::TILE_INCHES}; }
constexpr Length operator""_cm(long double v)         { return {double(v) / 2.54}; }
constexpr Length operator""_cm(unsigned long long v)  { return {double(v) / 2.54}; }
constexpr Length operator""_mm(long double v)         { return {double(v) / 25.4}; }
constexpr Length operator""_mm(unsigned long long v)  { return {double(v) / 25.4}; }
constexpr Angle  operator""_deg(long double v)        { return {double(v)}; }
constexpr Angle  operator""_deg(unsigned long long v) { return {double(v)}; }
constexpr Angle  operator""_rad(long double v)        { return {double(v) * 180.0 / 3.14159265358979323846}; }
constexpr Angle  operator""_rad(unsigned long long v) { return {double(v) * 180.0 / 3.14159265358979323846}; }
constexpr Time   operator""_ms(long double v)         { return {double(v)}; }
constexpr Time   operator""_ms(unsigned long long v)  { return {double(v)}; }
constexpr Time   operator""_s(long double v)          { return {double(v) * 1000.0}; }
constexpr Time   operator""_s(unsigned long long v)   { return {double(v) * 1000.0}; }
// clang-format on
}  // namespace literals
}  // namespace reaper

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// Each unit is a tiny struct holding one number in a fixed base unit (inches, degrees, milliseconds). The
// literals convert on the way in, so 2_ft is stored as 24 inches. Different structs can't be added or
// passed for each other, which is the whole point. There's no generic dimension maths (no inches per
// second types): Reaper never needs it, and leaving it out keeps this file readable.
//
// Week-1 note (Reaper 2 build): the literals live in reaper::literals and are only switched on inside the
// new core. EZ-Template's own _in / _deg are still used by routes until the new motion lands.
