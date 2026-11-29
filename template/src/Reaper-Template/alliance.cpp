// [Reaper] Alliance helpers. See alliance.hpp.

#include "Reaper-Template/alliance.hpp"

#include "Reaper-Template/roller.hpp"

namespace alliance {
namespace {
using field_settings::Symmetry;
constexpr Symmetry SYMMETRY = field_settings::FIELD_SYMMETRY;
}  // namespace

bool red() { return roller::target_get() != roller::Color::Blue; }
bool blue() { return !red(); }
bool flipped() { return blue() && SYMMETRY != Symmetry::ROTATE_180; }

double x(double red_x) { return flipped() && SYMMETRY == Symmetry::MIRROR_X ? -red_x : red_x; }
double y(double red_y) { return flipped() && SYMMETRY == Symmetry::MIRROR_Y ? -red_y : red_y; }

double heading(double red_heading) {
  if (!flipped()) return red_heading;
  // Headings are clockwise from +Y. Mirroring left <-> right turns clockwise into counter-clockwise;
  // mirroring top <-> bottom also points +Y the other way.
  return SYMMETRY == Symmetry::MIRROR_X ? -red_heading : 180.0 - red_heading;
}

ez::e_swing swing(ez::e_swing red_side) {
  if (!flipped()) return red_side;
  return red_side == ez::LEFT_SWING ? ez::RIGHT_SWING : ez::LEFT_SWING;
}

void pose(double& px, double& py, double& ph) {
  px = x(px);
  py = y(py);
  ph = heading(ph);
}

}  // namespace alliance
