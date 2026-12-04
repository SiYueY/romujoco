#pragma once

#include <romujoco/joint.hpp>
#include <romujoco/actuator.hpp>
#include <romujoco/sensor.hpp>
#include <romujoco/body.hpp>
#include <romujoco/site.hpp>
#include <romujoco/camera.hpp>

#include <string_view>

namespace romujoco {

// The caller supplies a correctly paired model/data. Does not own or index them.
class __attribute__((visibility("default"))) ModelInfo {
 public:
  explicit ModelInfo(const mjModel& model, const mjData& data) noexcept;
  int joint_id(std::string_view name) const;
  int actuator_id(std::string_view name) const;
  int sensor_id(std::string_view name) const;
  int body_id(std::string_view name) const;
  int site_id(std::string_view name) const;
  int camera_id(std::string_view name) const;
  int geom_id(std::string_view name) const;
  int keyframe_id(std::string_view name) const;
  Joint joint(int id) const noexcept;
  Joint joint(std::string_view name) const;
  Actuator actuator(int id) const noexcept;
  Actuator actuator(std::string_view name) const;
  Sensor sensor(int id) const noexcept;
  Sensor sensor(std::string_view name) const;
  Body body(int id) const noexcept;
  Body body(std::string_view name) const;
  Site site(int id) const noexcept;
  Site site(std::string_view name) const;
  Camera camera(int id) const noexcept;
  Camera camera(std::string_view name) const;

 private:
  const mjModel* model_;
  const mjData* data_;
};

}  // namespace romujoco

