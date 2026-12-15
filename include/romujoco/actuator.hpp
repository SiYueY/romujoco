#pragma once

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>
#include <span>

#include <array>
#include <cstddef>
#include <cstdlib>
#include <vector>

namespace romujoco {

// Native transmission target, exactly as stored after compilation.
struct ActuatorTransmission {
  int type;
  std::array<int, 2> target_ids;
};

// Non-owning binding to this exact data and immutable compiled model layout.
// The data owner must outlive all accesses and returned views. Passing any
// other data object is a contract violation (terminates in every build mode).
class Actuator {
 public:
  int id() const noexcept { return id_; }
  int ctrl_count() const noexcept { return ctrl_count_; }
  int act_count() const noexcept { return act_count_; }
  int out_count() const noexcept { return out_count_; }

  std::span<const mjtNum> ctrl(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    const auto count = ctrl_count_;
    return count ? std::span<const mjtNum>(data.ctrl + ctrl_adr_, count)
                 : std::span<const mjtNum>{};
  }
  std::span<mjtNum> ctrl(mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    const auto count = ctrl_count_;
    return count ? std::span<mjtNum>(data.ctrl + ctrl_adr_, count) : std::span<mjtNum>{};
  }
  std::span<const mjtNum> act(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    const auto count = act_count_;
    return count ? std::span<const mjtNum>(data.act + act_adr_, count) : std::span<const mjtNum>{};
  }
  std::span<mjtNum> act(mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    const auto count = act_count_;
    return count ? std::span<mjtNum>(data.act + act_adr_, count) : std::span<mjtNum>{};
  }
  std::span<const mjtNum> force(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    const auto count = out_count_;
    return count ? std::span<const mjtNum>(data.actuator_force + out_adr_, count)
                 : std::span<const mjtNum>{};
  }
  std::span<const mjtNum> length(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    const auto count = out_count_;
    return count ? std::span<const mjtNum>(data.actuator_length + out_adr_, count)
                 : std::span<const mjtNum>{};
  }
  std::span<const mjtNum> velocity(const mjData& data) const noexcept {
    if (&data != bound_data_) [[unlikely]] {
      std::abort();
    }
    const auto count = out_count_;
    return count ? std::span<const mjtNum>(data.actuator_velocity + out_adr_, count)
                 : std::span<const mjtNum>{};
  }

 private:
  friend class ModelInfo;
  Actuator(const mjModel& model, const mjData& data, int id) noexcept;
  const mjData* bound_data_;
  int id_;
  int ctrl_adr_, ctrl_count_, act_adr_, act_count_, out_adr_, out_count_;
};

// Ordered, move-only set of actuators bound to one exact model/data pair.
// Construction rejects overlapping nonempty control blocks.
class ActuatorGroup {
 public:
  ActuatorGroup(const ActuatorGroup&) = delete;
  ActuatorGroup& operator=(const ActuatorGroup&) = delete;
  ROMUJOCO_PUBLIC ActuatorGroup(ActuatorGroup&& other) noexcept;
  ROMUJOCO_PUBLIC ActuatorGroup& operator=(ActuatorGroup&& other) noexcept;
  ROMUJOCO_PUBLIC ~ActuatorGroup();

  ROMUJOCO_PUBLIC std::size_t size() const noexcept;
  ROMUJOCO_PUBLIC std::size_t ctrl_count() const noexcept;
  ROMUJOCO_PUBLIC std::size_t act_count() const noexcept;
  ROMUJOCO_PUBLIC std::size_t out_count() const noexcept;

  ROMUJOCO_PUBLIC std::span<const Actuator> actuators() const& noexcept;
  std::span<const Actuator> actuators() const&& = delete;

  // Caller buffers must not alias native source/destination blocks.
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_ctrl(const mjData& data,
                                               std::span<mjtNum> output) const noexcept;
  [[nodiscard]] ROMUJOCO_PUBLIC bool write_ctrl(mjData& data,
                                                std::span<const mjtNum> input) const noexcept;
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_force(const mjData& data,
                                                std::span<mjtNum> output) const noexcept;
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_act(const mjData& data,
                                              std::span<mjtNum> output) const noexcept;
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_length(const mjData& data,
                                                 std::span<mjtNum> output) const noexcept;
  [[nodiscard]] ROMUJOCO_PUBLIC bool read_velocity(const mjData& data,
                                                   std::span<mjtNum> output) const noexcept;

 private:
  friend class ModelInfo;
  ActuatorGroup(const mjModel& model, const mjData& data, std::vector<Actuator>&& actuators);

  const mjData* data_ = nullptr;
  std::vector<Actuator> actuators_;
  std::size_t ctrl_count_ = 0;
  std::size_t act_count_ = 0;
  std::size_t out_count_ = 0;
};

}  // namespace romujoco
