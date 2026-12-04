#pragma once

#include <mujoco/mujoco.h>

#include <cstdint>

namespace romujoco {
// Simulation-time phase only. Caller chooses a consistent pre/post-step boundary.
class __attribute__((visibility("default"))) PeriodicTrigger {
 public:
  explicit PeriodicTrigger(mjtNum period);
  void reset(mjtNum now) noexcept;
  bool due(mjtNum now) noexcept;

 private:
  mjtNum period_;
  mjtNum phase_ = 0;
  mjtNum last_seen_ = 0;
  mjtNum last_fired_ = 0;
  std::uint64_t next_index_ = 0;
  bool initialized_ = false;
  bool fired_ = false;
  bool blocked_ = false;
};
}  // namespace romujoco
