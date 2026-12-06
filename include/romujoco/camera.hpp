#pragma once

#include <mujoco/mujoco.h>
#include <romujoco/view.hpp>

#include <cassert>

namespace romujoco {

// Non-owning binding to this exact data and immutable compiled model layout.
class Camera {
 public:
  int id() const noexcept { return id_; }
  ArrayView<const mjtNum> xpos(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.cam_xpos + 3 * id_, 3};
  }
  ArrayView<const mjtNum> xmat(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.cam_xmat + 9 * id_, 9};
  }

 private:
  friend class ModelInfo;
  Camera([[maybe_unused]] const mjModel& model, const mjData& data, int id) noexcept
      : bound_data_(&data), id_(id) {
    assert(id >= 0 && id < model.ncam);
  }
  const mjData* bound_data_;
  int id_;
};

}  // namespace romujoco
