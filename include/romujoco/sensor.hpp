#pragma once

#include <mujoco/mujoco.h>
#include <romujoco/view.hpp>

#include <cassert>

namespace romujoco {

// Non-owning binding to this exact data and immutable compiled model layout.
class Sensor {
 public:
  int id() const noexcept { return id_; }
  int type() const noexcept { return type_; }
  int dim() const noexcept { return dim_; }
  ArrayView<const mjtNum> sensordata(const mjData& data) const noexcept {
    assert(&data == bound_data_);
    const auto count = dim_;
    return count ? ArrayView<const mjtNum>(data.sensordata + adr_, count)
                 : ArrayView<const mjtNum>{};
  }

 private:
  friend class ModelInfo;
  Sensor(const mjModel& model, const mjData& data, int id) noexcept : bound_data_(&data), id_(id) {
    assert(id >= 0 && id < model.nsensor);
    type_ = model.sensor_type[id];
    dim_ = model.sensor_dim[id];
    adr_ = model.sensor_adr[id];
  }
  const mjData* bound_data_;
  int id_;
  int type_, dim_, adr_;
};

}  // namespace romujoco
