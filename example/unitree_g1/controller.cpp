#include "controller.hpp"

#include <cmath>
#include <stdexcept>

namespace example {
G1Controller::G1Controller(romujoco::Simulation& simulation)
    : simulation_(simulation), positions_(29), velocities_(29), targets_(29) {
  const auto& model = simulation.model();
  if (model.nq != 36 || model.nv != 35 || model.nactuator != 29 || model.nu != 29) {
    throw std::invalid_argument("Expected fixed Menagerie 29-actuator G1 model");
  }
  const auto info = simulation.model_info();
  joints_.reserve(29);
  actuators_.reserve(29);
  // Deliberately use caller ordering instead of native actuator ordering.
  for (int id = 28; id >= 0; --id) {
    const auto* actuator_name = mj_id2name(&model, mjOBJ_ACTUATOR, id);
    if (!actuator_name) {
      throw std::invalid_argument("G1 actuator must be named");
    }
    const auto actuator = info.actuator(actuator_name);
    if (model.actuator_trntype[id] != mjTRN_JOINT) {
      throw std::invalid_argument("G1 joint transmission required");
    }
    const int joint_id = model.actuator_trnid[2 * id];
    const auto joint = info.joint(joint_id);
    if (joint.type() != mjJNT_HINGE || joint.qpos_count() != 1 || joint.dof_count() != 1 ||
        actuator.ctrl_count() != 1 || actuator.out_count() != 1 || actuator.act_count() != 0 ||
        model.actuator_gaintype[id] != mjGAIN_FIXED ||
        model.actuator_biastype[id] != mjBIAS_AFFINE || model.actuator_gainprm[mjNGAIN * id] <= 0 ||
        model.actuator_gainprm[mjNGAIN * id] != -model.actuator_biasprm[mjNBIAS * id + 1]) {
      throw std::invalid_argument("Expected scalar G1 position actuator semantics");
    }
    joints_.push_back(joint);
    actuators_.push_back(actuator);
  }
  reset();
}
void G1Controller::reset() {
  if (!romujoco::gather_qpos(joints_, simulation_.data(), targets_)) {
    throw std::runtime_error("G1 initial target layout mismatch");
  }
}
bool G1Controller::update() {
  auto& data = simulation_.data();
  if (!romujoco::gather_qpos(joints_, data, positions_) ||
      !romujoco::gather_qvel(joints_, data, velocities_)) {
    return false;
  }
  for (std::size_t i = 0; i < positions_.size(); ++i) {
    if (!std::isfinite(positions_[i]) || !std::isfinite(velocities_[i])) {
      return false;
    }
  }
  return romujoco::scatter_ctrl(actuators_, targets_, data);
}
}  // namespace example
