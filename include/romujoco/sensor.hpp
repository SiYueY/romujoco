#pragma once

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>
#include <romujoco/view.hpp>

#include <cassert>
#include <cstddef>
#include <vector>

namespace romujoco {

// Native sensor association, exactly as stored after compilation; sentinel
// values such as -1 are preserved.
struct SensorAssociation {
  int object_type;
  int object_id;
  int reference_type;
  int reference_id;
};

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

// Ordered, move-only set of sensors bound to one exact model/data pair.
class SensorGroup {
 public:
  SensorGroup(const SensorGroup&) = delete;
  SensorGroup& operator=(const SensorGroup&) = delete;
  ROMUJOCO_PUBLIC SensorGroup(SensorGroup&& other) noexcept;
  ROMUJOCO_PUBLIC SensorGroup& operator=(SensorGroup&& other) noexcept;
  ROMUJOCO_PUBLIC ~SensorGroup();

  ROMUJOCO_PUBLIC std::size_t size() const noexcept;
  ROMUJOCO_PUBLIC std::size_t sensordata_count() const noexcept;

  ROMUJOCO_PUBLIC ArrayView<const Sensor> sensors() const& noexcept;
  ArrayView<const Sensor> sensors() const&& = delete;

  [[nodiscard]] ROMUJOCO_PUBLIC bool read_sensordata(const mjData& data,
                                                     ArrayView<mjtNum> output) const noexcept;

 private:
  friend class ModelInfo;
  SensorGroup(const mjModel& model, const mjData& data, std::vector<Sensor>&& sensors) noexcept;

  const mjData* data_ = nullptr;
  std::vector<Sensor> sensors_;
  std::size_t sensordata_count_ = 0;
  bool valid_ = false;
};

}  // namespace romujoco
