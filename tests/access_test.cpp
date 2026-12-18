#include <romujoco/simulation.hpp>

#include <algorithm>
#include <array>
#include <cstdlib>
#include <iostream>
#include <new>
#include <stdexcept>
#include <vector>

namespace {
bool track_allocations = false;
std::size_t allocations = 0;
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
}  // namespace
void* operator new(std::size_t size) {
  if (track_allocations) {
    ++allocations;
  }
  if (void* memory = std::malloc(size ? size : 1)) {
    return memory;
  }
  throw std::bad_alloc();
}
void operator delete(void* memory) noexcept {
  std::free(memory);
}
void operator delete(void* memory, std::size_t) noexcept {
  std::free(memory);
}

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  auto info = simulation->model_info();
  auto& model = simulation->model();
  auto& data = simulation->data();
  const auto& readonly = data;
  const std::array<int, 4> qpos_counts{7, 4, 1, 1}, dof_counts{6, 3, 1, 1};
  for (int id = 0; id < model.njnt; ++id) {
    const auto joint = info.joint(id);
    const auto q = model.jnt_qposadr[id], v = model.jnt_dofadr[id];
    check(joint.id() == id && joint.type() == model.jnt_type[id] &&
              joint.qpos_count() == qpos_counts[id] && joint.dof_count() == dof_counts[id],
          "S01 dimensions");
    check(joint.qpos(data).data() == data.qpos + q &&
              joint.qpos(readonly).data() == data.qpos + q &&
              joint.qvel(data).data() == data.qvel + v &&
              joint.qvel(readonly).data() == data.qvel + v &&
              joint.qacc(data).data() == data.qacc + v &&
              joint.qfrc_bias(data).data() == data.qfrc_bias + v &&
              joint.qfrc_actuator(data).data() == data.qfrc_actuator + v &&
              joint.qfrc_applied(data).data() == data.qfrc_applied + v &&
              joint.qfrc_applied(readonly).data() == data.qfrc_applied + v,
          "S01 native field addresses");
    check(joint.qacc(data).size() == std::size_t(dof_counts[id]), "DOF view length");
    std::fill(joint.qfrc_applied(data).begin(), joint.qfrc_applied(data).end(), id + 1);
  }
  check(model.jnt_qposadr[2] != 2 && model.jnt_dofadr[2] != 2,
        "Misaligned joint id/address fixture");
  const std::array<int, 5> ctrl_counts{0, 1, 3, 1, 3}, out_counts{1, 1, 3, 1, 1};
  check(model.nactuator == 5 && model.nu == 8 && model.nout == 7, "S02 mixed layout");
  for (int id = 0; id < model.nactuator; ++id) {
    const auto actuator = info.actuator(id);
    check(actuator.id() == id && actuator.ctrl_count() == ctrl_counts[id] &&
              actuator.out_count() == out_counts[id] &&
              actuator.act_count() == model.actuator_actnum[id],
          "S02 actuator dimensions");
    if (actuator.ctrl_count()) {
      check(actuator.ctrl(data).data() == data.ctrl + model.actuator_ctrladr[id] &&
                actuator.ctrl(readonly).data() == actuator.ctrl(data).data(),
            "Control block address");
    } else {
      check(actuator.ctrl(data).empty(), "Zero control block");
    }
    if (actuator.act_count()) {
      check(actuator.act(data).data() == data.act + model.actuator_actadr[id] &&
                actuator.act(readonly).data() == actuator.act(data).data(),
            "Activation block address");
    } else {
      check(actuator.act(data).empty(), "Stateless block");
    }
    const auto out = model.actuator_outadr[id];
    check(actuator.force(data).data() == data.actuator_force + out &&
              actuator.length(data).data() == data.actuator_length + out &&
              actuator.velocity(data).data() == data.actuator_velocity + out &&
              actuator.force(data).size() == std::size_t(out_counts[id]),
          "Independent output layout");
  }
  check(info.actuator("passive").act_count() == 1 && info.actuator("filter").act_count() == 1,
        "Passive and filtered activation");
  check(model.actuator_ctrladr[3] != 3 && model.actuator_outadr[3] != 3,
        "Actuator id is not a slot");

  track_allocations = true;
  for (int i = 0; i < 1000; ++i) {
    for (int id = 0; id < model.njnt; ++id) {
      const auto joint = info.joint(id);
      check(joint.qpos(data).data() == data.qpos + model.jnt_qposadr[id] &&
                joint.qvel(data).data() == data.qvel + model.jnt_dofadr[id],
            "Native zero-copy access");
    }
  }
  track_allocations = false;
  check(allocations == 0, "SDK hot access must not allocate");
  std::cout << "Native single-resource layouts and zero allocation PASS\n";
}
