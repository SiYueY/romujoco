#pragma once

#include <mujoco/mujoco.h>
#include <span>

#include <cstdlib>

namespace romujoco {

// Non-owning binding to this exact data and immutable compiled model layout.
// The data owner must outlive all accesses and returned views. Passing any
// other data object is a contract violation (terminates in every build mode).
class Camera {
 public:
  int id() const noexcept { return id_; }
  std::span<const mjtNum> xpos(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.cam_xpos + 3 * static_cast<mjtSize>(id_), 3};
  }
  std::span<const mjtNum> xmat(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.cam_xmat + 9 * static_cast<mjtSize>(id_), 9};
  }

 private:
  friend class ModelInfo;
  Camera(const mjModel& model, const mjData& data, int id) noexcept;
  const mjData* bound_data_;
  int id_;
};

}  // namespace romujoco
