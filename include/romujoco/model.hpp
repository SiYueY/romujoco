#pragma once

#include <romujoco/visibility.hpp>

#include <romujoco/actuator.hpp>
#include <romujoco/body.hpp>
#include <romujoco/camera.hpp>
#include <romujoco/joint.hpp>
#include <romujoco/sensor.hpp>
#include <romujoco/site.hpp>

#include <string_view>

namespace romujoco {

// The caller supplies a correctly paired model/data. Does not own or index them.
class ModelInfo {
 public:
  ROMUJOCO_PUBLIC explicit ModelInfo(const mjModel& model, const mjData& data) noexcept;
  ROMUJOCO_PUBLIC int joint_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int actuator_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int sensor_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int body_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int site_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int camera_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int geom_id(std::string_view name) const;
  ROMUJOCO_PUBLIC int keyframe_id(std::string_view name) const;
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

 private:
  const mjModel* model_;
  const mjData* data_;
};

}  // namespace romujoco
