#include <romujoco/simulation.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
void check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
template<class Function>
double elapsed_ms(Function action) {
  const auto begin = std::chrono::steady_clock::now();
  action();
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
}
}

int main(int argc, char** argv) {
  if (argc != 2) return 1;
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  auto& model = simulation->model();
  auto& data = simulation->data();
  if (model.nkey) check(simulation->reset(0), "Robot keyframe reset");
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
    if (!block.empty()) controls.insert(controls.end(), block.begin(), block.end());
  }
  check(romujoco::gather_qpos(joints, data, q) && romujoco::gather_qvel(joints, data, v) &&
        romujoco::scatter_ctrl(actuators, controls, data), "Robot native block gathering");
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
  const auto raw_ms = elapsed_ms([&] { for (int i = 0; i < 200; ++i) mj_step(&model, raw.get()); });
  const auto sdk_ms = elapsed_ms([&] { for (int i = 0; i < 200; ++i) simulation->step(); });
  check(data.time == raw->time && std::equal(data.qpos, data.qpos + model.nq, raw->qpos) &&
        std::equal(data.qvel, data.qvel + model.nv, raw->qvel), "Raw and SDK physics must match exactly");
  volatile mjtNum checksum = 0;
  const auto raw_access_ms = elapsed_ms([&] {
    for (int i = 0; i < 10000; ++i) {
      for (const auto& joint : joints) checksum += data.qpos[model.jnt_qposadr[joint.id()]];
    }
  });
  const auto bound_access_ms = elapsed_ms([&] {
    for (int i = 0; i < 10000; ++i) {
      for (const auto& joint : joints) checksum += joint.qpos(data)[0];
    }
  });
  const auto gather_ms = elapsed_ms([&] {
    for (int i = 0; i < 10000; ++i) {
      check(romujoco::gather_qpos(joints, data, q) && romujoco::gather_qvel(joints, data, v) &&
            romujoco::scatter_ctrl(actuators, controls, data), "Repeated robot access");
    }
  });
  simulation->forward();
  check(std::isfinite(checksum), "Finite robot state");
  std::cout << argv[1] << " nq=" << model.nq << " nv=" << model.nv << " nu=" << model.nu
            << " raw_200_steps_ms=" << raw_ms << " sdk_200_steps_ms=" << sdk_ms
            << " raw_access_ms=" << raw_access_ms << " bound_access_ms=" << bound_access_ms
            << " gather_scatter_10000_ms=" << gather_ms << '\n';
}
