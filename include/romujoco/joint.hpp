#pragma once

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>
#include <romujoco/view.hpp>

#include <cassert>
#include <cstddef>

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
    return {data.qpos + qpos_adr_, static_cast<std::size_t>(qpos_count_)};
  }
  ArrayView<mjtNum> qpos(mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.qpos + qpos_adr_, static_cast<std::size_t>(qpos_count_)};
  }
  ArrayView<const mjtNum> qvel(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.qvel + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  ArrayView<mjtNum> qvel(mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.qvel + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  ArrayView<const mjtNum> qacc(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.qacc + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  ArrayView<const mjtNum> qfrc_bias(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.qfrc_bias + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  ArrayView<const mjtNum> qfrc_actuator(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.qfrc_actuator + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  ArrayView<const mjtNum> qfrc_applied(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.qfrc_applied + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  ArrayView<mjtNum> qfrc_applied(mjData& data) const noexcept {
    assert(&data == bound_data_);
    return {data.qfrc_applied + dof_adr_, static_cast<std::size_t>(dof_count_)};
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
ROMUJOCO_PUBLIC bool gather_qpos(ArrayView<const Joint> joints, const mjData& data,
                                 ArrayView<mjtNum> output);
ROMUJOCO_PUBLIC bool gather_qvel(ArrayView<const Joint> joints, const mjData& data,
                                 ArrayView<mjtNum> output);

}  // namespace romujoco
