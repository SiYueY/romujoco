#include <romujoco/joint.hpp>

#include "group_layout.hpp"

#include <algorithm>
#include <limits>

namespace romujoco {
namespace {
bool add_size(std::size_t count, std::size_t& total) noexcept {
  if (count > std::numeric_limits<std::size_t>::max() - total) {
    return false;
  }
  total += count;
  return true;
}

template <auto accessor>
bool gather(ArrayView<const Joint> joints, const mjData& data, ArrayView<mjtNum> output) {
  std::size_t size = 0;
  for (const auto& joint : joints) {
    if (!add_size((joint.*accessor)(data).size(), size)) {
      return false;
    }
  }
  if (size != output.size()) {
    return false;
  }
  std::size_t offset = 0;
  for (const auto& joint : joints) {
    const auto block = (joint.*accessor)(data);
    if (!block.empty()) {
      std::copy(block.begin(), block.end(), output.data() + offset);
    }
    offset += block.size();
  }
  return true;
}

template <auto accessor>
bool read_group(const std::vector<Joint>& joints, const mjData& bound, const mjData& data,
                std::size_t count, ArrayView<mjtNum> output) noexcept {
  if (&data != &bound || output.size() != count) {
    return false;
  }
  std::size_t offset = 0;
  for (const auto& joint : joints) {
    const auto block = (joint.*accessor)(data);
    if (!block.empty()) {
      std::copy(block.begin(), block.end(), output.data() + offset);
    }
    offset += block.size();
  }
  return true;
}
}  // namespace

JointGroup::JointGroup(const mjModel& model, const mjData& data, std::vector<Joint>&& joints)
    : data_(&data), joints_(std::move(joints)), valid_(true) {
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto& joint = joints_[i];
    const int id = joint.id();
    if (joint.type() != mjJNT_FREE && joint.type() != mjJNT_BALL && joint.type() != mjJNT_HINGE &&
        joint.type() != mjJNT_SLIDE) {
      throw std::invalid_argument("Invalid joint type at selection index " + std::to_string(i));
    }
    detail::checked_span(model.jnt_qposadr[id], joint.qpos_count(), model.nq, qpos_count_,
                         "joint qpos", id, i);
    detail::checked_span(model.jnt_dofadr[id], joint.dof_count(), model.nv, dof_count_, "joint dof",
                         id, i);
  }
}
JointGroup::JointGroup(JointGroup&& other) noexcept
    : data_(other.data_),
      joints_(std::move(other.joints_)),
      qpos_count_(other.qpos_count_),
      dof_count_(other.dof_count_),
      valid_(other.valid_) {
  other.data_ = nullptr;
  other.qpos_count_ = 0;
  other.dof_count_ = 0;
  other.valid_ = false;
}
JointGroup& JointGroup::operator=(JointGroup&& other) noexcept {
  if (this != &other) {
    data_ = other.data_;
    joints_ = std::move(other.joints_);
    qpos_count_ = other.qpos_count_;
    dof_count_ = other.dof_count_;
    valid_ = other.valid_;
    other.data_ = nullptr;
    other.qpos_count_ = 0;
    other.dof_count_ = 0;
    other.valid_ = false;
  }
  return *this;
}
JointGroup::~JointGroup() = default;

std::size_t JointGroup::size() const noexcept {
  return valid_ ? joints_.size() : 0;
}
std::size_t JointGroup::qpos_count() const noexcept {
  return valid_ ? qpos_count_ : 0;
}
std::size_t JointGroup::dof_count() const noexcept {
  return valid_ ? dof_count_ : 0;
}
ArrayView<const Joint> JointGroup::joints() const& noexcept {
  return valid_ ? ArrayView<const Joint>(joints_) : ArrayView<const Joint>{};
}
bool JointGroup::read_qpos(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  return valid_ &&
         read_group<static_cast<ArrayView<const mjtNum> (Joint::*)(const mjData&) const noexcept>(
             &Joint::qpos)>(joints_, *data_, data, qpos_count_, output);
}
bool JointGroup::read_qvel(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  return valid_ &&
         read_group<static_cast<ArrayView<const mjtNum> (Joint::*)(const mjData&) const noexcept>(
             &Joint::qvel)>(joints_, *data_, data, dof_count_, output);
}
bool JointGroup::read_qacc(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  return valid_ &&
         read_group<static_cast<ArrayView<const mjtNum> (Joint::*)(const mjData&) const noexcept>(
             &Joint::qacc)>(joints_, *data_, data, dof_count_, output);
}
bool JointGroup::read_qfrc_bias(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  return valid_ &&
         read_group<static_cast<ArrayView<const mjtNum> (Joint::*)(const mjData&) const noexcept>(
             &Joint::qfrc_bias)>(joints_, *data_, data, dof_count_, output);
}
bool JointGroup::read_qfrc_actuator(const mjData& data, ArrayView<mjtNum> output) const noexcept {
  return valid_ &&
         read_group<static_cast<ArrayView<const mjtNum> (Joint::*)(const mjData&) const noexcept>(
             &Joint::qfrc_actuator)>(joints_, *data_, data, dof_count_, output);
}

bool gather_qpos(ArrayView<const Joint> joints, const mjData& data, ArrayView<mjtNum> output) {
  return gather<static_cast<ArrayView<const mjtNum> (Joint::*)(const mjData&) const noexcept>(
      &Joint::qpos)>(joints, data, output);
}
bool gather_qvel(ArrayView<const Joint> joints, const mjData& data, ArrayView<mjtNum> output) {
  return gather<static_cast<ArrayView<const mjtNum> (Joint::*)(const mjData&) const noexcept>(
      &Joint::qvel)>(joints, data, output);
}
}  // namespace romujoco
