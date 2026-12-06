#include <romujoco/model.hpp>

#include <stdexcept>
#include <string>

namespace romujoco {
namespace {
int lookup(const mjModel& model, int type, std::string_view name) {
  if (name.empty() || name.find('\0') != std::string_view::npos) {
    return -1;
  }
  const std::string text(name);
  return mj_name2id(&model, type, text.c_str());
}
int require_id(const mjModel& model, int type, std::string_view name, const char* category) {
  const int id = lookup(model, type, name);
  if (id < 0) {
    throw std::invalid_argument(std::string("Unknown ") + category + " name: " + std::string(name));
  }
  return id;
}
}  // namespace

ModelInfo::ModelInfo(const mjModel& model, const mjData& data) noexcept
    : model_(&model), data_(&data) {
}
int ModelInfo::joint_id(std::string_view name) const {
  return lookup(*model_, mjOBJ_JOINT, name);
}
int ModelInfo::actuator_id(std::string_view name) const {
  return lookup(*model_, mjOBJ_ACTUATOR, name);
}
int ModelInfo::sensor_id(std::string_view name) const {
  return lookup(*model_, mjOBJ_SENSOR, name);
}
int ModelInfo::body_id(std::string_view name) const {
  return lookup(*model_, mjOBJ_BODY, name);
}
int ModelInfo::site_id(std::string_view name) const {
  return lookup(*model_, mjOBJ_SITE, name);
}
int ModelInfo::camera_id(std::string_view name) const {
  return lookup(*model_, mjOBJ_CAMERA, name);
}
int ModelInfo::geom_id(std::string_view name) const {
  return lookup(*model_, mjOBJ_GEOM, name);
}
int ModelInfo::keyframe_id(std::string_view name) const {
  return lookup(*model_, mjOBJ_KEY, name);
}
Joint ModelInfo::joint(int id) const noexcept {
  return Joint(*model_, *data_, id);
}
Joint ModelInfo::joint(std::string_view name) const {
  return joint(require_id(*model_, mjOBJ_JOINT, name, "joint"));
}
Actuator ModelInfo::actuator(int id) const noexcept {
  return Actuator(*model_, *data_, id);
}
Actuator ModelInfo::actuator(std::string_view name) const {
  return actuator(require_id(*model_, mjOBJ_ACTUATOR, name, "actuator"));
}
Sensor ModelInfo::sensor(int id) const noexcept {
  return Sensor(*model_, *data_, id);
}
Sensor ModelInfo::sensor(std::string_view name) const {
  return sensor(require_id(*model_, mjOBJ_SENSOR, name, "sensor"));
}
Body ModelInfo::body(int id) const noexcept {
  return Body(*model_, *data_, id);
}
Body ModelInfo::body(std::string_view name) const {
  return body(require_id(*model_, mjOBJ_BODY, name, "body"));
}
Site ModelInfo::site(int id) const noexcept {
  return Site(*model_, *data_, id);
}
Site ModelInfo::site(std::string_view name) const {
  return site(require_id(*model_, mjOBJ_SITE, name, "site"));
}
Camera ModelInfo::camera(int id) const noexcept {
  return Camera(*model_, *data_, id);
}
Camera ModelInfo::camera(std::string_view name) const {
  return camera(require_id(*model_, mjOBJ_CAMERA, name, "camera"));
}

}  // namespace romujoco
