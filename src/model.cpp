#include <romujoco/model.hpp>
#include <span>

#include <climits>
#include <stdexcept>
#include <string>
#include <utility>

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

void require_id(int id, mjtSize count, const char* category) {
  if (id < 0 || id >= count) {
    throw std::invalid_argument(std::string("Invalid ") + category + " id: " + std::to_string(id));
  }
}

bool within_subtree(const mjModel& model, int body_id, int root_body_id) noexcept {
  while (body_id > 0) {
    if (body_id == root_body_id) {
      return true;
    }
    body_id = model.body_parentid[body_id];
  }
  return root_body_id == 0;
}

template <class Predicate>
std::vector<int> collect_ids(mjtSize count, Predicate&& predicate) {
  if (count < 0 || count > INT_MAX) {
    throw std::invalid_argument("Resource count exceeds native int ID range");
  }
  std::vector<int> result;
  for (int id = 0; id < count; ++id) {
    if (predicate(id)) {
      result.push_back(id);
    }
  }
  return result;
}

template <class Build>
std::vector<int> ids_from_names(std::span<const std::string_view> names, Build&& build) {
  if (names.size() > static_cast<std::size_t>(INT_MAX)) {
    throw std::invalid_argument("Selection exceeds native ID count");
  }
  std::vector<int> ids;
  ids.reserve(names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    const int id = build(names[i]);
    if (id < 0) {
      throw std::invalid_argument(std::string("Unknown name at selection index ") +
                                  std::to_string(i) + ": " + std::string(names[i]));
    }
    ids.push_back(id);
  }
  return ids;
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

std::vector<int> ModelInfo::subtree_body_ids(int root_body_id) const {
  require_id(root_body_id, model_->nbody, "body");
  return collect_ids(model_->nbody, [this, root_body_id](int id) {
    return within_subtree(*model_, id, root_body_id);
  });
}
std::vector<int> ModelInfo::subtree_joint_ids(int root_body_id) const {
  require_id(root_body_id, model_->nbody, "body");
  return collect_ids(model_->njnt, [this, root_body_id](int id) {
    return within_subtree(*model_, model_->jnt_bodyid[id], root_body_id);
  });
}
std::vector<int> ModelInfo::subtree_site_ids(int root_body_id) const {
  require_id(root_body_id, model_->nbody, "body");
  return collect_ids(model_->nsite, [this, root_body_id](int id) {
    return within_subtree(*model_, model_->site_bodyid[id], root_body_id);
  });
}
std::vector<int> ModelInfo::subtree_camera_ids(int root_body_id) const {
  require_id(root_body_id, model_->nbody, "body");
  return collect_ids(model_->ncam, [this, root_body_id](int id) {
    return within_subtree(*model_, model_->cam_bodyid[id], root_body_id);
  });
}
std::vector<int> ModelInfo::direct_joint_actuator_ids(int joint_id) const {
  require_id(joint_id, model_->njnt, "joint");
  return collect_ids(model_->nactuator, [this, joint_id](int id) {
    const int type = model_->actuator_trntype[id];
    return (type == mjTRN_JOINT || type == mjTRN_JOINTINPARENT) &&
           model_->actuator_trnid[2 * id] == joint_id;
  });
}
ActuatorTransmission ModelInfo::actuator_transmission(int actuator_id) const {
  require_id(actuator_id, model_->nactuator, "actuator");
  return ActuatorTransmission{
      model_->actuator_trntype[actuator_id],
      {model_->actuator_trnid[2 * actuator_id], model_->actuator_trnid[2 * actuator_id + 1]}};
}
SensorAssociation ModelInfo::sensor_association(int sensor_id) const {
  require_id(sensor_id, model_->nsensor, "sensor");
  return SensorAssociation{model_->sensor_objtype[sensor_id], model_->sensor_objid[sensor_id],
                           model_->sensor_reftype[sensor_id], model_->sensor_refid[sensor_id]};
}

JointGroup ModelInfo::bind_joints(std::span<const int> ids) const {
  if (ids.size() > static_cast<std::size_t>(INT_MAX)) {
    throw std::invalid_argument("JointGroup selection exceeds native id count");
  }
  std::vector<Joint> result;
  result.reserve(ids.size());
  for (std::size_t i = 0; i < ids.size(); ++i) {
    require_id(ids[i], model_->njnt, "joint");
    result.push_back(Joint(*model_, *data_, ids[i]));
  }
  return JointGroup(*model_, *data_, std::move(result));
}
ActuatorGroup ModelInfo::bind_actuators(std::span<const int> ids) const {
  if (ids.size() > static_cast<std::size_t>(INT_MAX)) {
    throw std::invalid_argument("ActuatorGroup selection exceeds native id count");
  }
  std::vector<Actuator> result;
  result.reserve(ids.size());
  for (std::size_t i = 0; i < ids.size(); ++i) {
    require_id(ids[i], model_->nactuator, "actuator");
    result.push_back(Actuator(*model_, *data_, ids[i]));
  }
  return ActuatorGroup(*model_, *data_, std::move(result));
}
SensorGroup ModelInfo::bind_sensors(std::span<const int> ids) const {
  if (ids.size() > static_cast<std::size_t>(INT_MAX)) {
    throw std::invalid_argument("SensorGroup selection exceeds native id count");
  }
  std::vector<Sensor> result;
  result.reserve(ids.size());
  for (std::size_t i = 0; i < ids.size(); ++i) {
    require_id(ids[i], model_->nsensor, "sensor");
    result.push_back(Sensor(*model_, *data_, ids[i]));
  }
  return SensorGroup(*model_, *data_, std::move(result));
}
JointGroup ModelInfo::bind_joints(std::span<const std::string_view> names) const {
  const auto ids = ids_from_names(names, [this](std::string_view name) { return joint_id(name); });
  return bind_joints(ids);
}
ActuatorGroup ModelInfo::bind_actuators(std::span<const std::string_view> names) const {
  const auto ids =
      ids_from_names(names, [this](std::string_view name) { return actuator_id(name); });
  return bind_actuators(ids);
}
SensorGroup ModelInfo::bind_sensors(std::span<const std::string_view> names) const {
  const auto ids = ids_from_names(names, [this](std::string_view name) { return sensor_id(name); });
  return bind_sensors(ids);
}

ActuatorGroup ModelInfo::bind_actuators(const JointGroup& joints) const {
  if (!joints.data_) {
    throw std::invalid_argument("bind_actuators requires a live JointGroup");
  }
  if (joints.data_ != data_) {
    throw std::invalid_argument("JointGroup is bound to a different mjData");
  }
  std::vector<Actuator> result;
  const auto resources = joints.joints();
  result.reserve(resources.size());
  for (std::size_t i = 0; i < resources.size(); ++i) {
    const Joint& joint = resources[i];
    if (joint.type() != mjJNT_HINGE && joint.type() != mjJNT_SLIDE) {
      throw std::invalid_argument("Joint at index " + std::to_string(i) + " (id " +
                                  std::to_string(joint.id()) +
                                  ") is not a single-DOF hinge or slide");
    }
    const auto actuator_ids = direct_joint_actuator_ids(joint.id());
    if (actuator_ids.size() != 1) {
      throw std::invalid_argument(
          "Joint at index " + std::to_string(i) + " (id " + std::to_string(joint.id()) + ") has " +
          std::to_string(actuator_ids.size()) + " direct joint actuators; exactly one is required");
    }
    const int actuator_id = actuator_ids.front();
    if (model_->actuator_ctrlnum[actuator_id] != 1) {
      throw std::invalid_argument("Direct actuator " + std::to_string(actuator_id) + " for joint " +
                                  std::to_string(joint.id()) +
                                  " does not have exactly one control input");
    }
    result.push_back(Actuator(*model_, *data_, actuator_id));
  }
  return ActuatorGroup(*model_, *data_, std::move(result));
}

}  // namespace romujoco
