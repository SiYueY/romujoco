#include <romujoco/actuator.hpp>

#include "group_layout.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace romujoco {
namespace {
using Range = std::pair<std::int64_t, std::int64_t>;

template <auto accessor>
bool read_group(const std::vector<Actuator>& actuators, const mjData& bound, const mjData& data,
                std::size_t count, ArrayView<mjtNum> output) noexcept {
  if (&data != &bound || output.size() != count) {
    return false;
  }
  std::size_t offset = 0;
  for (const auto& actuator : actuators) {
    const auto block = (actuator.*accessor)(data);
    if (!block.empty()) {
      std::copy(block.begin(), block.end(), output.data() + offset);
    }
    offset += block.size();
  }
  return true;
}

template <auto accessor>
bool write_group(const std::vector<Actuator>& actuators, const mjData& bound, mjData& data,
                 std::size_t count, ArrayView<const mjtNum> input) noexcept {
  if (&data != &bound || input.size() != count) {
    return false;
  }
  std::size_t offset = 0;
  for (const auto& actuator : actuators) {
    const auto block = (actuator.*accessor)(data);
    if (!block.empty()) {
      std::copy_n(input.data() + offset, block.size(), block.data());
    }
    offset += block.size();
  }
  return true;
}
}  // namespace

ActuatorGroup::ActuatorGroup(const mjModel& model, const mjData& data,
                             std::vector<Actuator>&& actuators)
    : data_(&data), actuators_(std::move(actuators)), valid_(true) {
  std::vector<std::pair<Range, int>> blocks;
  blocks.reserve(actuators_.size());
  for (std::size_t i = 0; i < actuators_.size(); ++i) {
    const auto& actuator = actuators_[i];
    const int id = actuator.id();
    detail::checked_span(model.actuator_ctrladr[id], actuator.ctrl_count(), model.nu, ctrl_count_,
                         "actuator ctrl", id, i);
    detail::checked_span(model.actuator_actadr[id], actuator.act_count(), model.na, act_count_,
                         "actuator activation", id, i, true);
    detail::checked_span(model.actuator_outadr[id], actuator.out_count(), model.nout, out_count_,
                         "actuator output", id, i);
    if (actuator.ctrl_count() == 0) {
      continue;
    }
    const auto start = static_cast<std::int64_t>(model.actuator_ctrladr[actuator.id()]);
    const auto end = start + actuator.ctrl_count();
    for (const auto& previous : blocks) {
      if (start < previous.first.second && previous.first.first < end) {
        throw std::invalid_argument(
            "ActuatorGroup rejects overlapping nonempty ctrl blocks: actuator " +
            std::to_string(actuator.id()) + " overlaps actuator " +
            std::to_string(previous.second));
      }
    }
    blocks.emplace_back(Range{start, end}, actuator.id());
  }
}
ActuatorGroup::ActuatorGroup(ActuatorGroup&& other) noexcept
    : data_(other.data_),
      actuators_(std::move(other.actuators_)),
      ctrl_count_(other.ctrl_count_),
      act_count_(other.act_count_),
      out_count_(other.out_count_),
      valid_(other.valid_) {
  other.data_ = nullptr;
  other.ctrl_count_ = 0;
  other.act_count_ = 0;
  other.out_count_ = 0;
  other.valid_ = false;
}
ActuatorGroup& ActuatorGroup::operator=(ActuatorGroup&& other) noexcept {
  if (this != &other) {
    data_ = other.data_;
    actuators_ = std::move(other.actuators_);
    ctrl_count_ = other.ctrl_count_;
    act_count_ = other.act_count_;
    out_count_ = other.out_count_;
    valid_ = other.valid_;
    other.data_ = nullptr;
    other.ctrl_count_ = 0;
    other.act_count_ = 0;
    other.out_count_ = 0;
    other.valid_ = false;
  }
  return *this;
}
ActuatorGroup::~ActuatorGroup() = default;

std::size_t ActuatorGroup::size() const noexcept {
  return valid_ ? actuators_.size() : 0;
}
std::size_t ActuatorGroup::ctrl_count() const noexcept {
  return valid_ ? ctrl_count_ : 0;
}
std::size_t ActuatorGroup::act_count() const noexcept {
  return valid_ ? act_count_ : 0;
}
std::size_t ActuatorGroup::out_count() const noexcept {
  return valid_ ? out_count_ : 0;
}
ArrayView<const Actuator> ActuatorGroup::actuators() const& noexcept {
  return valid_ ? ArrayView<const Actuator>(actuators_) : ArrayView<const Actuator>{};
}
bool ActuatorGroup::read_ctrl(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  return valid_ && read_group<static_cast<ArrayView<const mjtNum> (Actuator::*)(const mjData&)
                                              const noexcept>(&Actuator::ctrl)>(
                       actuators_, *data_, data, ctrl_count_, output);
}
bool ActuatorGroup::write_ctrl(mjData& data, ArrayView<const mjtNum> input) const noexcept {
  return valid_ && write_group<static_cast<ArrayView<mjtNum> (Actuator::*)(mjData&) const noexcept>(
                       &Actuator::ctrl)>(actuators_, *data_, data, ctrl_count_, input);
}
bool ActuatorGroup::read_force(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  return valid_ && read_group<static_cast<ArrayView<const mjtNum> (Actuator::*)(const mjData&)
                                              const noexcept>(&Actuator::force)>(
                       actuators_, *data_, data, out_count_, output);
}
bool ActuatorGroup::read_act(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  return valid_ && read_group<static_cast<ArrayView<const mjtNum> (Actuator::*)(const mjData&)
                                              const noexcept>(&Actuator::act)>(
                       actuators_, *data_, data, act_count_, output);
}
bool ActuatorGroup::read_length(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  return valid_ && read_group<static_cast<ArrayView<const mjtNum> (Actuator::*)(const mjData&)
                                              const noexcept>(&Actuator::length)>(
                       actuators_, *data_, data, out_count_, output);
}
bool ActuatorGroup::read_velocity(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  return valid_ && read_group<static_cast<ArrayView<const mjtNum> (Actuator::*)(const mjData&)
                                              const noexcept>(&Actuator::velocity)>(
                       actuators_, *data_, data, out_count_, output);
}

bool scatter_ctrl(ArrayView<const Actuator> actuators, ArrayView<const mjtNum> input,
                  mjData& data) {
  std::size_t size = 0;
  for (std::size_t i = 0; i < actuators.size(); ++i) {
    const auto block = actuators[i].ctrl(data);
    if (block.size() > std::numeric_limits<std::size_t>::max() - size) {
      return false;
    }
    size += block.size();
    if (block.empty()) {
      continue;
    }
    for (std::size_t j = 0; j < i; ++j) {
      const auto previous = actuators[j].ctrl(data);
      if (!previous.empty() && previous.data() == block.data()) {
        return false;
      }
    }
  }
  if (size != input.size()) {
    return false;
  }
  std::size_t offset = 0;
  for (const auto& actuator : actuators) {
    const auto block = actuator.ctrl(data);
    if (!block.empty()) {
      std::copy_n(input.data() + offset, block.size(), block.data());
    }
    offset += block.size();
  }
  return true;
}
}  // namespace romujoco
