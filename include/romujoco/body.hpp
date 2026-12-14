#pragma once

#include <mujoco/mujoco.h>
#include <span>

#include <cassert>

namespace romujoco {

// Non-owning binding to this exact data and immutable compiled model layout.
class Body {
 public:
  int id() const noexcept { return id_; }
  std::span<const mjtNum> xpos(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.xpos + 3 * id_, 3};
  }
  std::span<const mjtNum> xquat(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.xquat + 4 * id_, 4};
  }
  std::span<const mjtNum> xmat(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.xmat + 9 * id_, 9};
  }
  std::span<const mjtNum> xfrc_applied(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.xfrc_applied + 6 * id_, 6};
  }
  std::span<mjtNum> xfrc_applied(mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.xfrc_applied + 6 * id_, 6};
  }
  std::span<const mjtNum> mocap_pos(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = mocap_id_ < 0 ? 0 : 3;
    return count ? std::span<const mjtNum>(data.mocap_pos + 3 * mocap_id_, count)
                 : std::span<const mjtNum>{};
  }
  std::span<mjtNum> mocap_pos(mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = mocap_id_ < 0 ? 0 : 3;
    return count ? std::span<mjtNum>(data.mocap_pos + 3 * mocap_id_, count) : std::span<mjtNum>{};
  }
  std::span<const mjtNum> mocap_quat(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = mocap_id_ < 0 ? 0 : 4;
    return count ? std::span<const mjtNum>(data.mocap_quat + 4 * mocap_id_, count)
                 : std::span<const mjtNum>{};
  }
  std::span<mjtNum> mocap_quat(mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = mocap_id_ < 0 ? 0 : 4;
    return count ? std::span<mjtNum>(data.mocap_quat + 4 * mocap_id_, count) : std::span<mjtNum>{};
  }

 private:
  friend class ModelInfo;
  Body(const mjModel& model, const mjData& data, int id) noexcept : bound_data_(&data), id_(id) {
    assert(id >= 0 && id < model.nbody);
    mocap_id_ = model.body_mocapid[id];
  }
  const mjData* bound_data_;
  int id_;
  int mocap_id_;
};

}  // namespace romujoco
