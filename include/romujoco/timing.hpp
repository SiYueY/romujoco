#pragma once

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>

#include <cstdint>

namespace romujoco {
// Simulation-time phase only. Caller chooses a consistent pre/post-step boundary.
class PeriodicTrigger {
 public:
  ROMUJOCO_PUBLIC explicit PeriodicTrigger(mjtNum period);
  // Reset after simulation-time rollback. poll_due() never replays missed periods.
  ROMUJOCO_PUBLIC void reset(mjtNum now) noexcept;
  ROMUJOCO_PUBLIC bool poll_due(mjtNum now) noexcept;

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
