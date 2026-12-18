#pragma once

#include <mujoco/mujoco.h>

namespace romujoco::viewer::detail {

// A stale/invalid UI key request must never reach native reset or save.
inline bool discard_invalid_keyframe(bool& load, bool& save, int key, mjtSize count) noexcept {
  if ((load || save) && (key < 0 || key >= count)) {
    load = false;
    save = false;
    return true;
  }
  return false;
}

}  // namespace romujoco::viewer::detail
