#pragma once

#include <romujoco/view.hpp>
#include <mujoco/mujoco.h>

#include <cassert>

namespace romujoco {

// Non-owning binding to this exact data and immutable compiled model layout.
class Body {
 public:
  int id() const noexcept { return id_; }
  ArrayView<const mjtNum> xpos(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = 3;
    return count ? ArrayView<const mjtNum>(data.xpos + 3 * id_, count) : ArrayView<const mjtNum>{};
  }
  ArrayView<const mjtNum> xquat(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = 4;
    return count ? ArrayView<const mjtNum>(data.xquat + 4 * id_, count) : ArrayView<const mjtNum>{};
  }
  ArrayView<const mjtNum> xmat(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = 9;
    return count ? ArrayView<const mjtNum>(data.xmat + 9 * id_, count) : ArrayView<const mjtNum>{};
  }
  ArrayView<const mjtNum> xfrc_applied(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = 6;
    return count ? ArrayView<const mjtNum>(data.xfrc_applied + 6 * id_, count) : ArrayView<const mjtNum>{};
  }
  ArrayView<mjtNum> xfrc_applied(mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = 6;
    return count ? ArrayView<mjtNum>(data.xfrc_applied + 6 * id_, count) : ArrayView<mjtNum>{};
  }
  ArrayView<const mjtNum> mocap_pos(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = mocap_id_ < 0 ? 0 : 3;
    return count ? ArrayView<const mjtNum>(data.mocap_pos + 3 * mocap_id_, count) : ArrayView<const mjtNum>{};
  }
  ArrayView<mjtNum> mocap_pos(mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = mocap_id_ < 0 ? 0 : 3;
    return count ? ArrayView<mjtNum>(data.mocap_pos + 3 * mocap_id_, count) : ArrayView<mjtNum>{};
  }
  ArrayView<const mjtNum> mocap_quat(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = mocap_id_ < 0 ? 0 : 4;
    return count ? ArrayView<const mjtNum>(data.mocap_quat + 4 * mocap_id_, count) : ArrayView<const mjtNum>{};
  }
  ArrayView<mjtNum> mocap_quat(mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = mocap_id_ < 0 ? 0 : 4;
    return count ? ArrayView<mjtNum>(data.mocap_quat + 4 * mocap_id_, count) : ArrayView<mjtNum>{};
  }

 private:
  friend class ModelInfo;
  Body(const mjModel& model, const mjData& data, int id) noexcept
      : bound_data_(&data), id_(id) {
    assert(id >= 0 && id < model.nbody);
    mocap_id_ = model.body_mocapid[id];
  }
  const mjData* bound_data_;
  int id_;
  int mocap_id_;
};

}  // namespace romujoco

