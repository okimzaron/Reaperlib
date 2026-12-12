#pragma once

// [Reaper] Names and small types behind robot_hardware.hpp (Ports, Tracker, Distance, wheel sizes). Nothing to edit.
#include <array>
#include <initializer_list>
#include <vector>

#include "Reaper-Template/localization.hpp"
#include "Reaper-Template/wheel_sizes.hpp"

namespace reaper {

// A list of motor ports, e.g. {1, -2, 3}. Up to 8.
struct Ports {
  std::array<int, 8> port{};
  int count = 0;
  constexpr Ports(std::initializer_list<int> list) {
    for (int p : list)
      if (count < 8) port[count++] = p;
  }
  constexpr const int* begin() const { return port.data(); }
  constexpr const int* end() const { return port.data() + count; }
  std::vector<int> list() const { return {begin(), end()}; }
};

// A tracking wheel setting (the device itself is reaper::Tracker in drive.hpp). Build one with rotation(), adi() or expander() in robot_hardware.hpp.
struct TrackerSetup {
  enum class Type { None, Rotation, ADI, ExpanderADI };
  Type type = Type::None;
  int smart_port = 0;                // rotation sensor, or the 3-wire expander
  std::array<int, 2> adi_ports{};    // encoder's two 3-wire ports, e.g. {'A', 'B'}
  double wheel = 0;                  // wheel diameter (in)
  double offset = 0;                 // in from the turning centre: vertical wheel + = right, horizontal + = in front
  double ratio = 1;                  // wheel turns per sensor turn; negative if it counts backwards
  constexpr bool used() const { return type != Type::None; }
};

using Distance = localization::Mount;  // {port, x, y, facing, scale}

// Everything robot_hardware.hpp can write without a prefix.
struct HardwareNames {
  using Ports = reaper::Ports;
  using Tracker = reaper::TrackerSetup;
  using Distance = reaper::Distance;

  // Measured wheel sizes (wheel_sizes.hpp)
  static constexpr double NEW_2 = wheel::NEW_2, NEW_275 = wheel::NEW_275, OLD_275 = wheel::OLD_275,
                          NEW_325 = wheel::NEW_325, OLD_325 = wheel::OLD_325, NEW_4 = wheel::NEW_4,
                          OLD_4 = wheel::OLD_4, NEW_275_HALF = wheel::NEW_275_HALF,
                          OLD_275_HALF = wheel::OLD_275_HALF, NEW_325_HALF = wheel::NEW_325_HALF,
                          OLD_325_HALF = wheel::OLD_325_HALF, NEW_4_HALF = wheel::NEW_4_HALF,
                          OLD_4_HALF = wheel::OLD_4_HALF;

  static constexpr Tracker NO_TRACKER{};
  static constexpr Tracker rotation(int port, double wheel, double offset, double ratio = 1) {
    return {Tracker::Type::Rotation, port, {0, 0}, wheel, offset, ratio};
  }
  static constexpr Tracker adi(int port_a, int port_b, double wheel, double offset, double ratio = 1) {
    return {Tracker::Type::ADI, 0, {port_a, port_b}, wheel, offset, ratio};
  }
  static constexpr Tracker expander(int smart_port, int port_a, int port_b, double wheel, double offset,
                                    double ratio = 1) {
    return {Tracker::Type::ExpanderADI, smart_port, {port_a, port_b}, wheel, offset, ratio};
  }
};

}  // namespace reaper

// HOW IT WORKS: robot_hardware.hpp's `Hardware` inherits HardwareNames, which is why it can say NEW_325 or
// rotation(13, ...) with no prefix. Reaper-Template/robot.hpp then builds the robot's devices from it, and
// src/Reaper-Template/robot_hardware.cpp checks every port when it builds, so mistakes stop the build.
