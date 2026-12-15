#pragma once

#include <span>

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>
#include <romujoco/actuator.hpp>
#include <romujoco/body.hpp>
#include <romujoco/camera.hpp>
#include <romujoco/joint.hpp>
#include <romujoco/sensor.hpp>
#include <romujoco/site.hpp>

#include <string_view>
#include <vector>

namespace romujoco {

// The caller supplies a correctly paired model/data. Does not own or index them.
class ModelInfo {
 public:
  ROMUJOCO_PUBLIC explicit ModelInfo(const mjModel& model, const mjData& data) noexcept;

  // Name lookup returns -1 for an absent, empty or invalid name.
  ROMUJOCO_PUBLIC int joint_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int actuator_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int sensor_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int body_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int site_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int camera_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int geom_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int keyframe_id(std::string_view name) const;

  // ID overloads require a valid native ID (fail-fast preconditions only).
  // Name overloads throw std::invalid_argument when lookup fails.
  // All returned bindings expire with the original model/data or recompilation.
  ROMUJOCO_PUBLIC Joint joint(int id) const noexcept;
  ROMUJOCO_PUBLIC Joint joint(std::string_view name) const;
  ROMUJOCO_PUBLIC Actuator actuator(int id) const noexcept;
  ROMUJOCO_PUBLIC Actuator actuator(std::string_view name) const;
  ROMUJOCO_PUBLIC Sensor sensor(int id) const noexcept;
  ROMUJOCO_PUBLIC Sensor sensor(std::string_view name) const;
  ROMUJOCO_PUBLIC Body body(int id) const noexcept;
  ROMUJOCO_PUBLIC Body body(std::string_view name) const;
  ROMUJOCO_PUBLIC Site site(int id) const noexcept;
  ROMUJOCO_PUBLIC Site site(std::string_view name) const;
  ROMUJOCO_PUBLIC Camera camera(int id) const noexcept;
  ROMUJOCO_PUBLIC Camera camera(std::string_view name) const;

  // Native relationship queries. Results are owned, ascending by native ID and
  // include the root object itself; the world body 0 is a valid root.
  ROMUJOCO_PUBLIC std::vector<int> subtree_body_ids(int root_body_id) const;
  ROMUJOCO_PUBLIC std::vector<int> subtree_joint_ids(int root_body_id) const;
  ROMUJOCO_PUBLIC std::vector<int> subtree_site_ids(int root_body_id) const;
  ROMUJOCO_PUBLIC std::vector<int> subtree_camera_ids(int root_body_id) const;
  // Explicit JOINT/JOINTINPARENT targets only; one joint may drive many actuators.
  ROMUJOCO_PUBLIC std::vector<int> direct_joint_actuator_ids(int joint_id) const;
  ROMUJOCO_PUBLIC ActuatorTransmission actuator_transmission(int actuator_id) const;
  ROMUJOCO_PUBLIC SensorAssociation sensor_association(int sensor_id) const;

  // Ordered bindings to this exact model/data pair. Invalid IDs or names throw
  // std::invalid_argument; an empty collection produces a valid empty group.
  ROMUJOCO_PUBLIC JointGroup bind_joints(std::span<const int> ids) const;
  ROMUJOCO_PUBLIC ActuatorGroup bind_actuators(std::span<const int> ids) const;
  ROMUJOCO_PUBLIC SensorGroup bind_sensors(std::span<const int> ids) const;
  ROMUJOCO_PUBLIC JointGroup bind_joints(std::span<const std::string_view> names) const;
  ROMUJOCO_PUBLIC ActuatorGroup bind_actuators(std::span<const std::string_view> names) const;
  ROMUJOCO_PUBLIC SensorGroup bind_sensors(std::span<const std::string_view> names) const;
  // Strict direct-drive pairing for hinge/slide joints with exactly one
  // JOINT/JOINTINPARENT actuator and one control input each.
  ROMUJOCO_PUBLIC ActuatorGroup bind_actuators(const JointGroup& joints) const;

 private:
  const mjModel* model_;
  const mjData* data_;
};

}  // namespace romujoco
