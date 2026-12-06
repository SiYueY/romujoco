#pragma once

#include <mujoco/mujoco.h>
#include <romujoco/view.hpp>

#include <cassert>

namespace romujoco {

// Non-owning binding to this exact data and immutable compiled model layout.
class Joint {
 public:
  int id() const noexcept { return id_; }
  int type() const noexcept { return type_; }
  int qpos_count() const noexcept { return qpos_count_; }
  int dof_count() const noexcept { return dof_count_; }
  ArrayView<const mjtNum> qpos(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = qpos_count_;
    return count ? ArrayView<const mjtNum>(data.qpos + qpos_adr_, count)
                 : ArrayView<const mjtNum>{};
  }
  ArrayView<mjtNum> qpos(mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = qpos_count_;
    return count ? ArrayView<mjtNum>(data.qpos + qpos_adr_, count) : ArrayView<mjtNum>{};
  }
  ArrayView<const mjtNum> qvel(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = dof_count_;
    return count ? ArrayView<const mjtNum>(data.qvel + dof_adr_, count) : ArrayView<const mjtNum>{};
  }
  ArrayView<mjtNum> qvel(mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = dof_count_;
    return count ? ArrayView<mjtNum>(data.qvel + dof_adr_, count) : ArrayView<mjtNum>{};
  }
  ArrayView<const mjtNum> qacc(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = dof_count_;
    return count ? ArrayView<const mjtNum>(data.qacc + dof_adr_, count) : ArrayView<const mjtNum>{};
  }
  ArrayView<const mjtNum> qfrc_bias(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = dof_count_;
    return count ? ArrayView<const mjtNum>(data.qfrc_bias + dof_adr_, count)
                 : ArrayView<const mjtNum>{};
  }
  ArrayView<const mjtNum> qfrc_actuator(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = dof_count_;
    return count ? ArrayView<const mjtNum>(data.qfrc_actuator + dof_adr_, count)
                 : ArrayView<const mjtNum>{};
  }
  ArrayView<const mjtNum> qfrc_applied(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = dof_count_;
    return count ? ArrayView<const mjtNum>(data.qfrc_applied + dof_adr_, count)
                 : ArrayView<const mjtNum>{};
  }
  ArrayView<mjtNum> qfrc_applied(mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = dof_count_;
    return count ? ArrayView<mjtNum>(data.qfrc_applied + dof_adr_, count) : ArrayView<mjtNum>{};
  }

 private:
  friend class ModelInfo;
  Joint(const mjModel& model, const mjData& data, int id) noexcept : bound_data_(&data), id_(id) {
    assert(id >= 0 && id < model.njnt);
    type_ = model.jnt_type[id];
    qpos_adr_ = model.jnt_qposadr[id];
    dof_adr_ = model.jnt_dofadr[id];
    qpos_count_ = type_ == mjJNT_FREE ? 7 : type_ == mjJNT_BALL ? 4 : 1;
    dof_count_ = type_ == mjJNT_FREE ? 6 : type_ == mjJNT_BALL ? 3 : 1;
  }
  const mjData* bound_data_;
  int id_;
  int type_;
  int qpos_adr_, dof_adr_, qpos_count_, dof_count_;
};

// Output is caller-ordered and must not alias native source blocks.
__attribute__((visibility("default"))) bool gather_qpos(ArrayView<const Joint> joints,
                                                        const mjData& data,
                                                        ArrayView<mjtNum> output);
__attribute__((visibility("default"))) bool gather_qvel(ArrayView<const Joint> joints,
                                                        const mjData& data,
                                                        ArrayView<mjtNum> output);

}  // namespace romujoco
