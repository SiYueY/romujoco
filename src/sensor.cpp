#include <romujoco/sensor.hpp>

#include "group_layout.hpp"

#include <algorithm>

namespace romujoco {

SensorGroup::SensorGroup(const mjModel& model, const mjData& data, std::vector<Sensor>&& sensors)
    : data_(&data), sensors_(std::move(sensors)), valid_(true) {
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    const auto& sensor = sensors_[i];
    detail::checked_span(model.sensor_adr[sensor.id()], sensor.dim(), model.nsensordata,
                         sensordata_count_, "sensor data", sensor.id(), i);
  }
}
SensorGroup::SensorGroup(SensorGroup&& other) noexcept
    : data_(other.data_),
      sensors_(std::move(other.sensors_)),
      sensordata_count_(other.sensordata_count_),
      valid_(other.valid_) {
  other.data_ = nullptr;
  other.sensordata_count_ = 0;
  other.valid_ = false;
}
SensorGroup& SensorGroup::operator=(SensorGroup&& other) noexcept {
  if (this != &other) {
    data_ = other.data_;
    sensors_ = std::move(other.sensors_);
    sensordata_count_ = other.sensordata_count_;
    valid_ = other.valid_;
    other.data_ = nullptr;
    other.sensordata_count_ = 0;
    other.valid_ = false;
  }
  return *this;
}
SensorGroup::~SensorGroup() = default;

std::size_t SensorGroup::size() const noexcept {
  return valid_ ? sensors_.size() : 0;
}
std::size_t SensorGroup::sensordata_count() const noexcept {
  return valid_ ? sensordata_count_ : 0;
}
ArrayView<const Sensor> SensorGroup::sensors() const& noexcept {
  return valid_ ? ArrayView<const Sensor>(sensors_) : ArrayView<const Sensor>{};
}
bool SensorGroup::read_sensordata(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  if (!valid_ || &data != data_ || output.size() != sensordata_count_) {
    return false;
  }
  std::size_t offset = 0;
  for (const auto& sensor : sensors_) {
    const auto block = sensor.sensordata(data);
    if (!block.empty()) {
      std::copy(block.begin(), block.end(), output.data() + offset);
    }
    offset += block.size();
  }
  return true;
}
}  // namespace romujoco
