// [Reaper] Particle filter. See include/reaper/particles.hpp.
#include "reaper/particles.hpp"

#include <algorithm>
#include <cmath>

#include "reaper/walls.hpp"

namespace reaper {

namespace S = particles::settings;

void ParticleFilter::seed(std::uint32_t seed) { rng_ = 0x853c49e6748fea9bULL ^ (static_cast<std::uint64_t>(seed) << 17); }

double ParticleFilter::uniform() {
  // 64-bit linear congruential step; the top 24 bits are plenty for scatter.
  rng_ = rng_ * 6364136223846793005ULL + 1442695040888963407ULL;
  return static_cast<double>(rng_ >> 40) * (1.0 / 16777216.0);
}

double ParticleFilter::noise(double sigma) {
  // Four uniforms added up make a near-bell shape with variance 1/3; scale to sigma. No log / sin needed.
  return sigma * 1.7320508 * (uniform() + uniform() + uniform() + uniform() - 2.0);
}

void ParticleFilter::start(int count, double x, double y, double spread) {
  count_ = std::clamp(count, 1, S::CAPACITY);
  for (int i = 0; i < count_; ++i) p_[i] = {x + noise(spread), y + noise(spread), 1.0 / count_};
  fit_started_ = false;
}

void ParticleFilter::move(double dx, double dy, double turned_deg) {
  const double sigma =
      S::MOVE_NOISE_BASE + S::MOVE_NOISE_PER_IN * std::hypot(dx, dy) + S::MOVE_NOISE_PER_DEG * std::fabs(turned_deg);
  for (int i = 0; i < count_; ++i) {
    p_[i].x += dx + noise(sigma);
    p_[i].y += dy + noise(sigma);
  }
}

void ParticleFilter::blur(double sigma) {
  if (!(sigma > 0)) return;
  for (int i = 0; i < count_; ++i) {
    p_[i].x += noise(sigma);
    p_[i].y += noise(sigma);
  }
}

namespace {
// log of how likely `reading` is when the wall is really `expected` away.
double log_fit(double reading, double expected, double sigma) {
  const double e = (reading - expected) / sigma;
  const double on_wall = 0.85 * std::exp(-0.5 * e * e) / (sigma * 2.5066283);
  // Blocked: something in front of the wall gives a short reading, nearer distances more likely.
  const double blocked = reading < expected ? 0.10 * std::exp(-reading / 24.0) / 24.0 : 0.0;
  const double junk = 0.05 / S::MAX_RANGE;
  return std::log(on_wall + blocked + junk);
}
}  // namespace

bool ParticleFilter::weigh(double heading_deg, const Reading* readings, int count, double half, double extra_sigma,
                           double shift_x, double shift_y) {
  if (count <= 0 || count_ <= 0 || !readings) return false;
  constexpr int MAX = 8;
  count = std::min(count, MAX);
  // Sensor offsets and beam directions depend only on the heading, so work them out once.
  walls::Beam beams[MAX];
  for (int r = 0; r < count; ++r)
    beams[r] = walls::beam(-shift_x, -shift_y, heading_deg, readings[r].sx, readings[r].sy, readings[r].angle);

  // Score every guess (as a log, so many small numbers multiply safely).
  auto& score = score_;
  double best = -INFINITY;
  for (int i = 0; i < count_; ++i) {
    double s = -INFINITY;
    if (std::fabs(p_[i].x) < half && std::fabs(p_[i].y) < half && p_[i].w > 0) {
      s = 0;
      for (int r = 0; r < count; ++r) {
        walls::Beam b = beams[r];
        b.x += p_[i].x;
        b.y += p_[i].y;
        const double expected = std::max(0.0, walls::hit(b, half).distance);
        const double sigma = S::SENSOR_SIGMA + S::SENSOR_SIGMA_PER_IN * expected + extra_sigma;
        s += log_fit(readings[r].inches, expected, sigma);
      }
    }
    score[i] = s;
    best = std::max(best, s);
  }
  if (!std::isfinite(best)) return false;  // nothing fits at all: keep the cloud as it was

  // New weights = old weights x fit, scaled by the best fit so nothing underflows.
  double total = 0, fit_sum = 0;
  for (int i = 0; i < count_; ++i) {
    const double f = std::isfinite(score[i]) ? std::exp(score[i] - best) : 0.0;
    fit_sum += f;
    p_[i].w *= f;
    total += p_[i].w;
  }
  if (!(total > 0)) {
    for (int i = 0; i < count_; ++i) p_[i].w = 1.0 / count_;
    return false;
  }
  double squares = 0;
  for (int i = 0; i < count_; ++i) {
    p_[i].w /= total;
    squares += p_[i].w * p_[i].w;
  }

  // How well the readings fit on average (log), tracked slowly and quickly.
  const double fit = best + std::log(fit_sum / count_);
  if (!fit_started_) {
    fit_slow_ = fit_fast_ = fit;
    fit_started_ = true;
  } else {
    fit_slow_ += 0.02 * (fit - fit_slow_);
    fit_fast_ += 0.3 * (fit - fit_fast_);
  }

  if (1.0 / squares < count_ / 2.0) {  // weight bunched on few guesses
    const Estimate e = estimate();
    resample();
    const double lost = 1.0 - std::exp(std::min(0.0, fit_fast_ - fit_slow_));
    const int fresh = static_cast<int>(count_ * std::clamp(lost, 0.0, S::RECOVER_MAX));
    for (int k = 0; k < fresh; ++k) {
      const int i = std::min(count_ - 1, static_cast<int>(uniform() * count_));
      p_[i].x = e.x + noise(S::RECOVER_SPREAD);
      p_[i].y = e.y + noise(S::RECOVER_SPREAD);
    }
  }
  return true;
}

void ParticleFilter::resample() {
  // Systematic: one random start, then evenly spaced picks along the running total of weight.
  const double step = 1.0 / count_;
  double pick = uniform() * step, running = p_[0].w;
  int from = 0;
  for (int i = 0; i < count_; ++i, pick += step) {
    while (pick > running && from < count_ - 1) running += p_[++from].w;
    spare_[i] = {p_[from].x, p_[from].y, step};
  }
  std::copy(spare_.begin(), spare_.begin() + count_, p_.begin());
}

ParticleFilter::Estimate ParticleFilter::estimate() const {
  Estimate e;
  double w = 0, x = 0, y = 0;
  for (int i = 0; i < count_; ++i) {
    w += p_[i].w;
    x += p_[i].w * p_[i].x;
    y += p_[i].w * p_[i].y;
  }
  if (!(w > 0)) return e;
  e.x = x / w;
  e.y = y / w;
  double vx = 0, vy = 0;
  for (int i = 0; i < count_; ++i) {
    vx += p_[i].w * (p_[i].x - e.x) * (p_[i].x - e.x);
    vy += p_[i].w * (p_[i].y - e.y) * (p_[i].y - e.y);
  }
  e.spread_x = std::sqrt(vx / w);
  e.spread_y = std::sqrt(vy / w);
  return e;
}

}  // namespace reaper
