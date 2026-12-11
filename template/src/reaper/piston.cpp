// [Reaper] Pistons. See include/reaper/piston.hpp.
#include "reaper/piston.hpp"

#include <algorithm>

namespace reaper {

namespace {
pros::adi::DigitalOut make_out(int port, int expander_port, bool initial) {
  if (expander_port > 0)
    return pros::adi::DigitalOut(pros::adi::ext_adi_port_pair_t{static_cast<std::uint8_t>(expander_port), static_cast<std::uint8_t>(port)}, initial);
  return pros::adi::DigitalOut(static_cast<std::uint8_t>(port), initial);
}
constexpr std::uint32_t LOCK_TIMEOUT_MS = 20;
}  // namespace

Piston::Piston(int port, int expander_port, bool reversed)
    : out_(make_out(port, expander_port, reversed)), reversed_(reversed) {}

void Piston::set(bool on) {
  ok_ = out_.set_value(reversed_ ? !on : on) == 1;
  if (ok_) on_ = on;
  ++revision_;
}

PistonGroup::PistonGroup(std::initializer_list<Piston*> pistons, std::uint32_t travel_ms) : travel_(travel_ms) {
  for (auto* p : pistons)
    if (p && std::find(pistons_.begin(), pistons_.end(), p) == pistons_.end()) pistons_.push_back(p);
}

std::uint32_t PistonGroup::set(bool on) {
  const bool locked = lock_.take(LOCK_TIMEOUT_MS);
  sent_.clear();
  for (auto* p : pistons_) {
    p->set(on);
    sent_.push_back(p->revision());
  }
  started_ = pros::millis();
  const std::uint32_t revision = ++revision_;
  if (locked) lock_.give();
  return revision;
}

PistonGroup::Status PistonGroup::status() {
  const bool locked = lock_.take(LOCK_TIMEOUT_MS);
  bool valid = !pistons_.empty() && sent_.size() == pistons_.size();
  for (std::size_t i = 0; valid && i < pistons_.size(); ++i)
    if (pistons_[i]->revision() != sent_[i] || !pistons_[i]->command_succeeded()) valid = false;
  const Status s{revision_, valid && pros::millis() - started_ >= travel_, valid};
  if (locked) lock_.give();
  return s;
}

}  // namespace reaper
