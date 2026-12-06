#pragma once

#include <mujoco/mujoco.h>
#include <romujoco/view.hpp>

#include <cassert>

namespace romujoco {

// Non-owning binding to this exact data and immutable compiled model layout.
class Actuator {
 public:
  int id() const noexcept { return id_; }
  int ctrl_count() const noexcept { return ctrl_count_; }
  int act_count() const noexcept { return act_count_; }
  int out_count() const noexcept { return out_count_; }
  ArrayView<const mjtNum> ctrl(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = ctrl_count_;
    return count ? ArrayView<const mjtNum>(data.ctrl + ctrl_adr_, count)
                 : ArrayView<const mjtNum>{};
  }
  ArrayView<mjtNum> ctrl(mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = ctrl_count_;
    return count ? ArrayView<mjtNum>(data.ctrl + ctrl_adr_, count) : ArrayView<mjtNum>{};
  }
  ArrayView<const mjtNum> act(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = act_count_;
    return count ? ArrayView<const mjtNum>(data.act + act_adr_, count) : ArrayView<const mjtNum>{};
  }
  ArrayView<mjtNum> act(mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = act_count_;
    return count ? ArrayView<mjtNum>(data.act + act_adr_, count) : ArrayView<mjtNum>{};
  }
  ArrayView<const mjtNum> force(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = out_count_;
    return count ? ArrayView<const mjtNum>(data.actuator_force + out_adr_, count)
                 : ArrayView<const mjtNum>{};
  }
  ArrayView<const mjtNum> length(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = out_count_;
    return count ? ArrayView<const mjtNum>(data.actuator_length + out_adr_, count)
                 : ArrayView<const mjtNum>{};
  }
  ArrayView<const mjtNum> velocity(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = out_count_;
    return count ? ArrayView<const mjtNum>(data.actuator_velocity + out_adr_, count)
                 : ArrayView<const mjtNum>{};
  }

 private:
  friend class ModelInfo;
  Actuator(const mjModel& model, const mjData& data, int id) noexcept
      : bound_data_(&data), id_(id) {
    assert(id >= 0 && id < model.nactuator);
    ctrl_adr_ = model.actuator_ctrladr[id];
    ctrl_count_ = model.actuator_ctrlnum[id];
    act_adr_ = model.actuator_actadr[id];
    act_count_ = model.actuator_actnum[id];
    out_adr_ = model.actuator_outadr[id];
    out_count_ = model.actuator_outnum[id];
  }
  const mjData* bound_data_;
  int id_;
  int ctrl_adr_, ctrl_count_, act_adr_, act_count_, out_adr_, out_count_;
};

// Validates all lengths and duplicate nonempty targets before any writes.
// Input must not alias native destination blocks.
__attribute__((visibility("default"))) bool scatter_ctrl(ArrayView<const Actuator> actuators,
                                                         ArrayView<const mjtNum> input,
                                                         mjData& data);

}  // namespace romujoco
