#pragma once

#include <mujoco/mujoco.h>

#include <cmath>
#include <iostream>
#include <string_view>

namespace romujoco::detail {

// Check the selected initial scalar coordinates, not the dynamic trajectory.
inline bool validate_scalar_qpos(const mjModel& model, const mjtNum* qpos, std::string_view label) {
  bool valid = true;
  for (int i = 0; i < model.njnt; ++i) {
    if (!model.jnt_limited[i] ||
        (model.jnt_type[i] != mjJNT_HINGE && model.jnt_type[i] != mjJNT_SLIDE)) {
      continue;
    }
    const auto value = qpos[model.jnt_qposadr[i]];
    const auto lower = model.jnt_range[2 * i], upper = model.jnt_range[2 * i + 1];
    if (!std::isfinite(value) || !std::isfinite(lower) || !std::isfinite(upper) || lower > upper ||
        value < lower || value > upper) {
      const char* name = mj_id2name(&model, mjOBJ_JOINT, i);
      std::cerr << "error: limited scalar joint " << i << " \"" << (name ? name : "") << "\" "
                << label << " is outside its finite range (value=" << value << ", range=[" << lower
                << ',' << upper << "])\n";
      valid = false;
    }
  }
  return valid;
}

inline void print_keyframes(const mjModel& model) {
  for (int i = 0; i < model.nkey; ++i) {
    if (const char* name = mj_id2name(&model, mjOBJ_KEY, i); name && *name) {
      std::cerr << "  --keyframe " << name << '\n';
    }
  }
}

}  // namespace romujoco::detail
