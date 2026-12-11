#pragma once

// [Reaper, idea from RW-Template] Particle filter: many guesses of where the robot is, kept honest by distance sensors.
#include <array>
#include <cstdint>

// ============================================================================================================
// 1. SETTINGS
// ============================================================================================================
namespace reaper::particles::settings {
inline constexpr int CAPACITY = 1000;          // most particles a filter can hold
inline constexpr double MOVE_NOISE_BASE = 0.01;   // in of spread added every update, even standing still
inline constexpr double MOVE_NOISE_PER_IN = 0.05; // ... plus this much per inch driven
inline constexpr double MOVE_NOISE_PER_DEG = 0.004;  // ... plus this much per degree turned (turns slip)
inline constexpr double SENSOR_SIGMA = 0.75;      // in: how far off a V5 distance sensor reads up close
inline constexpr double SENSOR_SIGMA_PER_IN = 0.04;  // ... growing by this per inch of range
inline constexpr double MAX_RANGE = 100;          // in: longest believable reading
inline constexpr double RECOVER_SPREAD = 5.0;     // in: spread of fresh guesses when the filter seems lost
inline constexpr double RECOVER_MAX = 0.10;       // at most this fraction of particles replaced per update
}  // namespace reaper::particles::settings

// ============================================================================================================
// 2. WHAT YOU CALL
// ============================================================================================================
//   ParticleFilter f;
//   f.start(200, x, y, 1.0);                 200 guesses around (x, y), spread 1 in
//   f.move(dx, dy, turned_deg);              odometry moved this much since last time
//   f.blur(3.0);                             something went wrong (wheel slip): be less sure
//   f.weigh(heading, readings, n, half, extra_sigma, shift_x, shift_y);   distance sensors had their say
//   Estimate e = f.estimate();               best guess, and how unsure along x and along y
namespace reaper {

class ParticleFilter {
 public:
  struct Reading {
    double sx, sy;   // sensor face on the robot (in, x right, y forward)
    double angle;    // which way it faces on the robot (deg, 0 forward, 90 right)
    double inches;   // what it read
  };
  struct Estimate {
    double x = 0, y = 0;
    double spread_x = 1e9, spread_y = 1e9;  // standard deviation (in); small = confident
  };

  void seed(std::uint32_t seed);
  void start(int count, double x, double y, double spread);
  void move(double dx, double dy, double turned_deg);
  void blur(double sigma);
  // shift_x / shift_y: how far odometry moved since the readings were taken (sensors lag), so each guess is
  // checked against where it was back then. Returns false if the readings couldn't be used.
  bool weigh(double heading_deg, const Reading* readings, int count, double half, double extra_sigma,
             double shift_x = 0, double shift_y = 0);
  Estimate estimate() const;
  int size() const { return count_; }

 private:
  struct Particle {
    double x, y, w;
  };
  double uniform();          // [0, 1)
  double noise(double sigma);  // bell-shaped, mean 0
  void resample();

  std::array<Particle, particles::settings::CAPACITY> p_{};
  std::array<Particle, particles::settings::CAPACITY> spare_{};
  std::array<double, particles::settings::CAPACITY> score_{};
  int count_ = 0;
  std::uint64_t rng_ = 0x853c49e6748fea9bULL;
  double fit_slow_ = 0, fit_fast_ = 0;  // running averages of log(how well the readings fit)
  bool fit_started_ = false;
};

}  // namespace reaper

// ============================================================================================================
// 3. HOW IT WORKS
// ============================================================================================================
// Each particle is one guess at (x, y); heading comes from the IMU, which is far better than anything the
// walls could tell us. Every update:
//   1. move: every guess moves by what odometry measured, plus a little random scatter, so the cloud grows
//      to cover the error odometry might be building up.
//   2. weigh: for every guess, work out what each distance sensor *should* read from there (walls.hpp) and
//      score how close the real reading is. Scores multiply across sensors, so they're added as logs to
//      stay accurate with tiny numbers. A short reading is partly forgiven (a robot or game piece in the
//      way); a long one isn't (the wall can't be farther than it is). Guesses outside the field score zero.
//   3. resample: once most of the weight sits on a few guesses, redraw the cloud from them (systematic
//      resampling), so good guesses multiply and bad ones disappear.
//   4. recover: if readings suddenly fit much worse than they usually do (pushed, big slip), swap a few
//      guesses for fresh ones around the estimate, so the filter can find its way back.
// The estimate is the weighted average guess; its spread along x and y says how sure it is on each axis
// (seeing only one wall makes it sure of one axis and not the other).
