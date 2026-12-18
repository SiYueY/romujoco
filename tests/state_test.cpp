#include <romujoco/simulation.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
void check(bool value, const char* diagnostic) {
  if (!value) {
    throw std::runtime_error(diagnostic);
  }
}
std::vector<mjtNum> state(const romujoco::Simulation& simulation) {
  std::vector<mjtNum> values(mj_stateSize(&simulation.model(), mjSTATE_INTEGRATION));
  mj_getState(&simulation.model(), &simulation.data(), values.data(), mjSTATE_INTEGRATION);
  return values;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  check(simulation->reset(0), "Valid keyframe id");
  check(simulation->time() == .25 && simulation->data().xpos[3] == .5,
        "Keyframe time and initial forward");
  simulation->data().qvel[0] = 1;
  const auto before_invalid = state(*simulation);
  for (int id : {-2, -1, 1, 100}) {
    check(!simulation->reset(id), "Invalid keyframe id rejected");
    check(state(*simulation) == before_invalid, "Invalid id must preserve integration state");
  }
  for (const auto& name :
       {std::string{}, std::string("absent"), std::string("initial\0other", 13)}) {
    check(!simulation->reset(name), "Invalid keyframe name rejected");
    check(state(*simulation) == before_invalid, "Invalid name must preserve integration state");
  }
  const std::string sliced_name = "initial suffix";
  check(simulation->reset(std::string_view(sliced_name.data(), 7)), "Substring keyframe name");
  for (int i = 0; i < 20; ++i) {
    simulation->reset();
    check(simulation->time() == 0 && simulation->data().xpos[3] == 0, "Repeated reset/forward");
  }
  simulation->data().qvel[0] = 1;
  const auto saved = state(*simulation);
  for (int i = 0; i < 10; ++i) {
    simulation->step();
  }
  simulation->forward();
  check(simulation->data().xpos[3] > 0, "Moved derived pose");
  mj_setState(&simulation->model(), &simulation->data(), saved.data(), mjSTATE_INTEGRATION);
  check(state(*simulation) == saved && simulation->data().xpos[3] > 0,
        "Native restore changes integration state only");
  simulation->forward();
  check(simulation->data().xpos[3] == 0, "Explicit forward refreshes restored state");
  using DataOwner = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
  {
    DataOwner reference(mj_makeData(&simulation->model()), mj_deleteData);
    check(bool(reference), "Independent reference data");
    mj_setState(&simulation->model(), reference.get(), saved.data(), mjSTATE_INTEGRATION);
    mj_forward(&simulation->model(), reference.get());
    for (int i = 0; i < 1000; ++i) {
      simulation->step();
      mj_step(&simulation->model(), reference.get());
      check(simulation->time() == reference->time, "One native time advance");
      check(simulation->data().qpos[0] == reference->qpos[0] &&
                simulation->data().qvel[0] == reference->qvel[0],
            "Native step state equivalence");
    }
  }  // Independent consumer ends before owner replacement.
  auto replacement = romujoco::Simulation::load(argv[1], error);
  check(bool(replacement), "Replacement owner");
  simulation = std::move(replacement);
  check(simulation->time() == 0, "Replacement starts with native initial state");
  simulation->step();
  check(std::abs(simulation->time() - .002) < 1e-14, "Replacement can step");
  std::cout << "Keyframes, no-write reset, native state/forward, 1000 native steps and replacement "
               "PASS\n";
}
