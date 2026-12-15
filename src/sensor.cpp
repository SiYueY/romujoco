#include <romujoco/sensor.hpp>
#include <span>

#include "group_layout.hpp"

#include <algorithm>

namespace romujoco {

Sensor::Sensor(const mjModel& model, const mjData& data, int id) noexcept
    : bound_data_(&data), id_(id) {
  if (!(id >= 0 && id < model.nsensor)) {
    std::abort();
  }
  type_ = model.sensor_type[id];
  dim_ = model.sensor_dim[id];
  adr_ = model.sensor_adr[id];
}

SensorGroup::SensorGroup(const mjModel& model, const mjData& data, std::vector<Sensor>&& sensors)
    : data_(&data), sensors_(std::move(sensors)) {
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    const auto& sensor = sensors_[i];
    detail::checked_span(model.sensor_adr[sensor.id()], sensor.dim(), model.nsensordata,
                         sensordata_count_, "sensor data", sensor.id(), i);
  }
}
SensorGroup::SensorGroup(SensorGroup&& other) noexcept
    : data_(other.data_),
      sensors_(std::move(other.sensors_)),
      sensordata_count_(other.sensordata_count_) {
  other.data_ = nullptr;
  other.sensordata_count_ = 0;
}
SensorGroup& SensorGroup::operator=(SensorGroup&& other) noexcept {
  if (this != &other) {
    data_ = other.data_;
    sensors_ = std::move(other.sensors_);
    sensordata_count_ = other.sensordata_count_;
    other.data_ = nullptr;
    other.sensordata_count_ = 0;
  }
  return *this;
}
SensorGroup::~SensorGroup() = default;

std::size_t SensorGroup::size() const noexcept {
  return data_ ? sensors_.size() : 0;
}
std::size_t SensorGroup::sensordata_count() const noexcept {
  return data_ ? sensordata_count_ : 0;
}
std::span<const Sensor> SensorGroup::sensors() const& noexcept {
  return data_ ? std::span<const Sensor>(sensors_) : std::span<const Sensor>{};
}
bool SensorGroup::read_sensordata(const mjData& data, std::span<mjtNum> output) const noexcept {
  return detail::read_group<&Sensor::sensordata>(sensors_, data_, data, sensordata_count_, output);
}
}  // namespace romujoco
