#include <romujoco/timing.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace romujoco {
PeriodicTrigger::PeriodicTrigger(mjtNum period) : period_(period) {
  if (!std::isfinite(period) || period <= 0) {
    throw std::invalid_argument("PeriodicTrigger period must be finite and positive");
  }
}
void PeriodicTrigger::reset(mjtNum now) noexcept {
  initialized_ = std::isfinite(now);
  phase_ = last_seen_ = now;
  next_index_ = 0;
  fired_ = blocked_ = false;
}
bool PeriodicTrigger::poll_due(mjtNum now) noexcept {
  if (!std::isfinite(now)) {
    return false;
  }
  if (!initialized_) {
    reset(now);
  }
  if (blocked_) {
    return false;
  }
  if (now < last_seen_) {
    blocked_ = true;
    return false;
  }
  last_seen_ = now;
  if (fired_ && now == last_fired_) {
    return false;
  }
  const long double deadline =
      static_cast<long double>(phase_) + next_index_ * static_cast<long double>(period_);
  const long double tolerance =
      std::min(static_cast<long double>(period_) * 1e-6L,
               4 * std::numeric_limits<mjtNum>::epsilon() *
                   std::max({1.L, std::abs(static_cast<long double>(now)), std::abs(deadline)}));
  if (static_cast<long double>(now) + tolerance < deadline) {
    return false;
  }
  const long double elapsed_periods =
      std::floor((static_cast<long double>(now) - phase_) / period_);
  if (!std::isfinite(elapsed_periods) ||
      elapsed_periods >= std::numeric_limits<std::uint64_t>::max() ||
      next_index_ == std::numeric_limits<std::uint64_t>::max()) {
    blocked_ = true;
    return false;
  }
  const auto next =
      std::max(next_index_ + 1, static_cast<std::uint64_t>(std::max(0.L, elapsed_periods)) + 1);
  const auto next_time = static_cast<mjtNum>(static_cast<long double>(phase_) +
                                             next * static_cast<long double>(period_));
  if (!std::isfinite(next_time) || next_time <= now) {
    blocked_ = true;
    return false;
  }
  next_index_ = next;
  last_fired_ = now;
  fired_ = true;
  return true;
}
}  // namespace romujoco
