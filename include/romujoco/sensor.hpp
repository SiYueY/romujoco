#pragma once

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>
#include <span>

#include <cstddef>
#include <cstdlib>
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
// The data owner must outlive all accesses and returned views. Passing any
// other data object is a contract violation (terminates in every build mode).
class Sensor {
 public:
  int id() const noexcept { return id_; }
  int type() const noexcept { return type_; }
  int dim() const noexcept { return dim_; }
  std::span<const mjtNum> sensordata(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    const auto count = dim_;
    return count ? std::span<const mjtNum>(data.sensordata + adr_, count)
                 : std::span<const mjtNum>{};
  }

 private:
  friend class ModelInfo;
  Sensor(const mjModel& model, const mjData& data, int id) noexcept;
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

  ROMUJOCO_PUBLIC std::span<const Sensor> sensors() const& noexcept;
  std::span<const Sensor> sensors() const&& = delete;

  // Caller buffers must not alias native source/destination blocks.
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_sensordata(const mjData& data,
                                                     std::span<mjtNum> output) const noexcept;

 private:
  friend class ModelInfo;
  SensorGroup(const mjModel& model, const mjData& data, std::vector<Sensor>&& sensors);

  const mjData* data_ = nullptr;
  std::vector<Sensor> sensors_;
  std::size_t sensordata_count_ = 0;
};

}  // namespace romujoco
