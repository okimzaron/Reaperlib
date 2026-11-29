#pragma once

// [Reaper] Feedforward measurement.

namespace feedforward {

struct Options {
  double max_power = 70;  // highest power for the kV runs (0-127). Lower it if you have less than 4 ft of room
};

struct Result {
  bool ok = false;      // false: refused, or the robot never started moving
  double ks_drive = 0;  // output units (0-127)
  double ks_turn = 0;
  double kv = 0;        // output units per inch per second
  double battery_volts = 0;
  int battery_percent = 0;
};

Result measure(const Options& options = {});

}  // namespace feedforward
