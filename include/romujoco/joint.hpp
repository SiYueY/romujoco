#pragma once

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>
#include <span>

#include <cstddef>
#include <cstdlib>
#include <vector>

namespace romujoco {

// Non-owning binding to this exact data and immutable compiled model layout.
// The data owner must outlive all accesses and returned views. Passing any
// other data object is a contract violation (terminates in every build mode).
class Joint {
 public:
  int id() const noexcept { return id_; }
  int type() const noexcept { return type_; }
  int qpos_count() const noexcept { return qpos_count_; }
  int dof_count() const noexcept { return dof_count_; }

  std::span<const mjtNum> qpos(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.qpos + qpos_adr_, static_cast<std::size_t>(qpos_count_)};
  }
  std::span<mjtNum> qpos(mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.qpos + qpos_adr_, static_cast<std::size_t>(qpos_count_)};
  }
  std::span<const mjtNum> qvel(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.qvel + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  std::span<mjtNum> qvel(mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.qvel + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  std::span<const mjtNum> qacc(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.qacc + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  std::span<const mjtNum> qfrc_bias(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.qfrc_bias + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  std::span<const mjtNum> qfrc_actuator(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.qfrc_actuator + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  std::span<const mjtNum> qfrc_applied(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.qfrc_applied + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }
  std::span<mjtNum> qfrc_applied(mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    return {data.qfrc_applied + dof_adr_, static_cast<std::size_t>(dof_count_)};
  }

 private:
  friend class ModelInfo;
  Joint(const mjModel& model, const mjData& data, int id) noexcept;
  const mjData* bound_data_;
  int id_;
  int type_;
  int qpos_adr_, dof_adr_, qpos_count_, dof_count_;
};

// Ordered, move-only set of joints bound to one exact model/data pair.
// Batch reads do not allocate and reject any other data object.
class JointGroup {
 public:
  JointGroup(const JointGroup&) = delete;
  JointGroup& operator=(const JointGroup&) = delete;
  ROMUJOCO_PUBLIC JointGroup(JointGroup&& other) noexcept;
  ROMUJOCO_PUBLIC JointGroup& operator=(JointGroup&& other) noexcept;
  ROMUJOCO_PUBLIC ~JointGroup();

  ROMUJOCO_PUBLIC std::size_t size() const noexcept;
  ROMUJOCO_PUBLIC std::size_t qpos_count() const noexcept;
  ROMUJOCO_PUBLIC std::size_t dof_count() const noexcept;

  ROMUJOCO_PUBLIC std::span<const Joint> joints() const& noexcept;
  std::span<const Joint> joints() const&& = delete;

  // Caller buffers must not alias native source/destination blocks.
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_qpos(const mjData& data,
                                               std::span<mjtNum> output) const noexcept;
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_qvel(const mjData& data,
                                               std::span<mjtNum> output) const noexcept;
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_qacc(const mjData& data,
                                               std::span<mjtNum> output) const noexcept;
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_qfrc_bias(const mjData& data,
                                                    std::span<mjtNum> output) const noexcept;
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_qfrc_actuator(const mjData& data,
                                                        std::span<mjtNum> output) const noexcept;

 private:
  friend class ModelInfo;
  JointGroup(const mjModel& model, const mjData& data, std::vector<Joint>&& joints);

  const mjData* data_ = nullptr;
  std::vector<Joint> joints_;
  std::size_t qpos_count_ = 0;
  std::size_t dof_count_ = 0;
};

}  // namespace romujoco
