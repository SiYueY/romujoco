#include <romujoco/actuator.hpp>
#include <span>

#include "group_layout.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace romujoco {

Actuator::Actuator(const mjModel& model, const mjData& data, int id) noexcept
    : bound_data_(&data), id_(id) {
  if (!(id >= 0 && id < model.nactuator)) {
    std::abort();
  }
  ctrl_adr_ = model.actuator_ctrladr[id];
  ctrl_count_ = model.actuator_ctrlnum[id];
  act_adr_ = model.actuator_actadr[id];
  act_count_ = model.actuator_actnum[id];
  out_adr_ = model.actuator_outadr[id];
  out_count_ = model.actuator_outnum[id];
}
namespace {
using Range = std::pair<std::int64_t, std::int64_t>;

template <auto accessor>
bool write_group(const std::vector<Actuator>& actuators, const mjData& bound, mjData& data,
                 std::size_t count, std::span<const mjtNum> input) noexcept {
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
    : data_(&data), actuators_(std::move(actuators)) {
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
      out_count_(other.out_count_) {
  other.data_ = nullptr;
  other.ctrl_count_ = 0;
  other.act_count_ = 0;
  other.out_count_ = 0;
}
ActuatorGroup& ActuatorGroup::operator=(ActuatorGroup&& other) noexcept {
  if (this != &other) {
    data_ = other.data_;
    actuators_ = std::move(other.actuators_);
    ctrl_count_ = other.ctrl_count_;
    act_count_ = other.act_count_;
    out_count_ = other.out_count_;
    other.data_ = nullptr;
    other.ctrl_count_ = 0;
    other.act_count_ = 0;
    other.out_count_ = 0;
  }
  return *this;
}
ActuatorGroup::~ActuatorGroup() = default;

std::size_t ActuatorGroup::size() const noexcept {
  return data_ ? actuators_.size() : 0;
}
std::size_t ActuatorGroup::ctrl_count() const noexcept {
  return data_ ? ctrl_count_ : 0;
}
std::size_t ActuatorGroup::act_count() const noexcept {
  return data_ ? act_count_ : 0;
}
std::size_t ActuatorGroup::out_count() const noexcept {
  return data_ ? out_count_ : 0;
}
std::span<const Actuator> ActuatorGroup::actuators() const& noexcept {
  return data_ ? std::span<const Actuator>(actuators_) : std::span<const Actuator>{};
}
bool ActuatorGroup::read_ctrl(const mjData& data, std::span<mjtNum> output) const noexcept {
  return data_ && detail::read_group<static_cast<std::span<const mjtNum> (Actuator::*)(
                      const mjData&) const noexcept>(&Actuator::ctrl)>(actuators_, data_, data,
                                                                       ctrl_count_, output);
}
bool ActuatorGroup::write_ctrl(mjData& data, std::span<const mjtNum> input) const noexcept {
  return data_ && write_group<static_cast<std::span<mjtNum> (Actuator::*)(mjData&) const noexcept>(
                      &Actuator::ctrl)>(actuators_, *data_, data, ctrl_count_, input);
}
bool ActuatorGroup::read_force(const mjData& data, std::span<mjtNum> output) const noexcept {
  return data_ && detail::read_group<static_cast<std::span<const mjtNum> (Actuator::*)(
                      const mjData&) const noexcept>(&Actuator::force)>(actuators_, data_, data,
                                                                        out_count_, output);
}
bool ActuatorGroup::read_act(const mjData& data, std::span<mjtNum> output) const noexcept {
  return data_ && detail::read_group<static_cast<std::span<const mjtNum> (Actuator::*)(
                      const mjData&) const noexcept>(&Actuator::act)>(actuators_, data_, data,
                                                                      act_count_, output);
}
bool ActuatorGroup::read_length(const mjData& data, std::span<mjtNum> output) const noexcept {
  return data_ && detail::read_group<static_cast<std::span<const mjtNum> (Actuator::*)(
                      const mjData&) const noexcept>(&Actuator::length)>(actuators_, data_, data,
                                                                         out_count_, output);
}
bool ActuatorGroup::read_velocity(const mjData& data, std::span<mjtNum> output) const noexcept {
  return data_ && detail::read_group<static_cast<std::span<const mjtNum> (Actuator::*)(
                      const mjData&) const noexcept>(&Actuator::velocity)>(actuators_, data_, data,
                                                                           out_count_, output);
}

}  // namespace romujoco
