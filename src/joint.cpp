#include <romujoco/joint.hpp>
#include <span>

#include "group_layout.hpp"

#include <algorithm>
#include <limits>

namespace romujoco {

Joint::Joint(const mjModel& model, const mjData& data, int id) noexcept
    : bound_data_(&data), id_(id) {
  if (!(id >= 0 && id < model.njnt)) {
    std::abort();
  }
  type_ = model.jnt_type[id];
  qpos_adr_ = model.jnt_qposadr[id];
  dof_adr_ = model.jnt_dofadr[id];
  qpos_count_ = type_ == mjJNT_FREE ? 7 : type_ == mjJNT_BALL ? 4 : 1;
  dof_count_ = type_ == mjJNT_FREE ? 6 : type_ == mjJNT_BALL ? 3 : 1;
}

JointGroup::JointGroup(const mjModel& model, const mjData& data, std::vector<Joint>&& joints)
    : data_(&data), joints_(std::move(joints)) {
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
      dof_count_(other.dof_count_) {
  other.data_ = nullptr;
  other.qpos_count_ = 0;
  other.dof_count_ = 0;
}
JointGroup& JointGroup::operator=(JointGroup&& other) noexcept {
  if (this != &other) {
    data_ = other.data_;
    joints_ = std::move(other.joints_);
    qpos_count_ = other.qpos_count_;
    dof_count_ = other.dof_count_;
    other.data_ = nullptr;
    other.qpos_count_ = 0;
    other.dof_count_ = 0;
  }
  return *this;
}
JointGroup::~JointGroup() = default;

std::size_t JointGroup::size() const noexcept {
  return data_ ? joints_.size() : 0;
}
std::size_t JointGroup::qpos_count() const noexcept {
  return data_ ? qpos_count_ : 0;
}
std::size_t JointGroup::dof_count() const noexcept {
  return data_ ? dof_count_ : 0;
}
std::span<const Joint> JointGroup::joints() const& noexcept {
  return data_ ? std::span<const Joint>(joints_) : std::span<const Joint>{};
}
bool JointGroup::read_qpos(const mjData& data, std::span<mjtNum> output) const noexcept {
  return data_ && detail::read_group<static_cast<std::span<const mjtNum> (Joint::*)(const mjData&)
                                                     const noexcept>(&Joint::qpos)>(
                      joints_, data_, data, qpos_count_, output);
}
bool JointGroup::read_qvel(const mjData& data, std::span<mjtNum> output) const noexcept {
  return data_ && detail::read_group<static_cast<std::span<const mjtNum> (Joint::*)(const mjData&)
                                                     const noexcept>(&Joint::qvel)>(
                      joints_, data_, data, dof_count_, output);
}
bool JointGroup::read_qacc(const mjData& data, std::span<mjtNum> output) const noexcept {
  return data_ && detail::read_group<static_cast<std::span<const mjtNum> (Joint::*)(const mjData&)
                                                     const noexcept>(&Joint::qacc)>(
                      joints_, data_, data, dof_count_, output);
}
bool JointGroup::read_qfrc_bias(const mjData& data, std::span<mjtNum> output) const noexcept {
  return data_ && detail::read_group<static_cast<std::span<const mjtNum> (Joint::*)(const mjData&)
                                                     const noexcept>(&Joint::qfrc_bias)>(
                      joints_, data_, data, dof_count_, output);
}
bool JointGroup::read_qfrc_actuator(const mjData& data, std::span<mjtNum> output) const noexcept {
  return data_ && detail::read_group<static_cast<std::span<const mjtNum> (Joint::*)(const mjData&)
                                                     const noexcept>(&Joint::qfrc_actuator)>(
                      joints_, data_, data, dof_count_, output);
}

}  // namespace romujoco
