#include <romujoco/simulation.hpp>
#include <romujoco/stepper.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
void check(bool value, const char* message) {
  if (!value)
    throw std::runtime_error(message);
}
template <class Function>
double elapsed_ms(Function action) {
  const auto begin = std::chrono::steady_clock::now();
  action();
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
      .count();
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2 && argc != 3)
    return 1;
  if (argc == 3)
    mj_loadPluginLibrary(argv[2]);
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  auto& model = simulation->model();
  auto& data = simulation->data();
  if (model.nkey)
    check(simulation->reset(0), "Robot keyframe reset");
  const auto info = simulation->model_info();
  std::vector<romujoco::Joint> joints;
  std::vector<romujoco::Actuator> actuators;
  // Caller ordering is reversed to expose hidden id/address assumptions.
  for (int id = static_cast<int>(model.njnt) - 1; id >= 0; --id) {
    const auto* name = mj_id2name(&model, mjOBJ_JOINT, id);
    joints.push_back(name ? info.joint(name) : info.joint(id));
  }
  for (int id = static_cast<int>(model.nactuator) - 1; id >= 0; --id) {
    const auto* name = mj_id2name(&model, mjOBJ_ACTUATOR, id);
    actuators.push_back(name ? info.actuator(name) : info.actuator(id));
  }
  std::vector<mjtNum> q(model.nq), v(model.nv), controls;
  controls.reserve(model.nu);
  for (const auto& actuator : actuators) {
    const auto block = actuator.ctrl(data);
    if (!block.empty())
      controls.insert(controls.end(), block.begin(), block.end());
  }
  check(romujoco::gather_qpos(joints, data, q) && romujoco::gather_qvel(joints, data, v) &&
            romujoco::scatter_ctrl(actuators, controls, data),
        "Robot native block gathering");
  std::size_t offset = 0;
  for (const auto& joint : joints) {
    const auto block = joint.qpos(data);
    check(std::equal(block.begin(), block.end(), q.data() + offset), "Robot caller layout");
    offset += block.size();
  }
  using DataOwner = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
  DataOwner raw(mj_makeData(&model), mj_deleteData);
  check(bool(raw), "Raw reference data");
  std::vector<mjtNum> initial(mj_stateSize(&model, mjSTATE_INTEGRATION));
  mj_getState(&model, &data, initial.data(), mjSTATE_INTEGRATION);
  mj_setState(&model, raw.get(), initial.data(), mjSTATE_INTEGRATION);
  mj_forward(&model, raw.get());
  const auto raw_ms = elapsed_ms([&] {
    for (int i = 0; i < 200; ++i)
      mj_step(&model, raw.get());
  });
  const auto sdk_ms = elapsed_ms([&] {
    for (int i = 0; i < 200; ++i)
      simulation->step();
  });
  check(data.time == raw->time && std::equal(data.qpos, data.qpos + model.nq, raw->qpos) &&
            std::equal(data.qvel, data.qvel + model.nv, raw->qvel),
        "Raw and SDK physics must match exactly");
  std::vector<mjtNum> raw_state(initial.size()), sdk_state(initial.size());
  mj_getState(&model, raw.get(), raw_state.data(), mjSTATE_INTEGRATION);
  mj_getState(&model, &data, sdk_state.data(), mjSTATE_INTEGRATION);
  check(raw_state == sdk_state, "Complete native integration state, including plugin state");
  volatile mjtNum checksum = 0;
  const auto raw_access_ms = elapsed_ms([&] {
    for (int i = 0; i < 10000; ++i) {
      for (const auto& joint : joints)
        checksum += data.qpos[model.jnt_qposadr[joint.id()]];
    }
  });
  const auto bound_access_ms = elapsed_ms([&] {
    for (int i = 0; i < 10000; ++i) {
      for (const auto& joint : joints)
        checksum += joint.qpos(data)[0];
    }
  });
  const auto gather_ms = elapsed_ms([&] {
    for (int i = 0; i < 10000; ++i) {
      check(romujoco::gather_qpos(joints, data, q) && romujoco::gather_qvel(joints, data, v) &&
                romujoco::scatter_ctrl(actuators, controls, data),
            "Repeated robot access");
    }
  });
  std::vector<int> joint_ids, actuator_ids;
  for (const auto& joint : joints) {
    joint_ids.push_back(joint.id());
  }
  for (const auto& actuator : actuators) {
    actuator_ids.push_back(actuator.id());
  }
  auto joint_group = info.bind_joints(joint_ids);
  auto actuator_group = info.bind_actuators(actuator_ids);
  const auto group_ms = elapsed_ms([&] {
    for (int i = 0; i < 10000; ++i) {
      check(joint_group.read_qpos(data, q) && joint_group.read_qvel(data, v) &&
                actuator_group.write_ctrl(data, controls),
            "Repeated group access");
    }
  });
  simulation->forward();
  check(std::isfinite(checksum), "Finite robot state");
  for (int id = 0; id < model.nsensor; ++id) {
    const auto block = info.sensor(id).sensordata(data);
    check(block.size() == static_cast<std::size_t>(model.sensor_dim[id]) &&
              (block.empty() || block.data() == data.sensordata + model.sensor_adr[id]),
          "Real sensor layout");
  }
  for (int id = 0; id < model.nbody; ++id)
    check(info.body(id).xpos(data).data() == data.xpos + 3 * id, "Real body pose binding");
  for (int id = 0; id < model.nsite; ++id)
    check(info.site(id).xpos(data).data() == data.site_xpos + 3 * id, "Real site pose binding");
  for (int id = 0; id < model.ncam; ++id)
    check(info.camera(id).xpos(data).data() == data.cam_xpos + 3 * id, "Real camera pose binding");
  simulation->reset();
  romujoco::Stepper stepper;
  stepper.set_paced(false);
  stepper.pause();
  stepper.request_single_step();
  check(stepper.advance(*simulation) == romujoco::Stepper::Status::kOk &&
            simulation->time() == model.opt.timestep && stepper.is_paused(),
        "Real fixture single step");
  simulation->reset();
  stepper.resync(*simulation);
  check(!stepper.step_due(*simulation), "Reset and resync preserve pause and clear pending step");
  stepper.resume();
  check(stepper.advance(*simulation) == romujoco::Stepper::Status::kOk &&
            simulation->time() == model.opt.timestep,
        "Real fixture resumes after reset");
  std::cout << argv[1] << " nq=" << model.nq << " nv=" << model.nv << " nu=" << model.nu
            << " raw_200_steps_ms=" << raw_ms << " sdk_200_steps_ms=" << sdk_ms
            << " raw_access_ms=" << raw_access_ms << " bound_access_ms=" << bound_access_ms
            << " gather_scatter_10000_ms=" << gather_ms << " group_10000_ms=" << group_ms << '\n';
}
