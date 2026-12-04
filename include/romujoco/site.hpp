#pragma once

#include <romujoco/view.hpp>
#include <mujoco/mujoco.h>

#include <cassert>

namespace romujoco {

// Non-owning binding to this exact data and immutable compiled model layout.
class Site {
 public:
  int id() const noexcept { return id_; }
  ArrayView<const mjtNum> xpos(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = 3;
    return count ? ArrayView<const mjtNum>(data.site_xpos + 3 * id_, count) : ArrayView<const mjtNum>{};
  }
  ArrayView<const mjtNum> xmat(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = 9;
    return count ? ArrayView<const mjtNum>(data.site_xmat + 9 * id_, count) : ArrayView<const mjtNum>{};
  }

 private:
  friend class ModelInfo;
  Site([[maybe_unused]] const mjModel& model, const mjData& data, int id) noexcept
      : bound_data_(&data), id_(id) {
    assert(id >= 0 && id < model.nsite);

  }
  const mjData* bound_data_;
  int id_;

};

}  // namespace romujoco

