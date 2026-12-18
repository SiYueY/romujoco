#include <romujoco/simulation.hpp>

#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace {
void check(bool value) {
  if (!value) {
    throw std::runtime_error("Simulation contract check failed");
  }
}
}  // namespace

int main(int argc, char** argv) {
  static_assert(!std::is_default_constructible_v<romujoco::Simulation>);
  static_assert(!std::is_copy_constructible_v<romujoco::Simulation>);
  static_assert(!std::is_move_constructible_v<romujoco::Simulation>);
  if (argc != 3) {
    return 1;
  }
  std::string error = "stale";
  romujoco::mjModelPtr empty;
  check(!romujoco::Simulation::from_model(empty, error) && !error.empty() && !empty);
  check(!romujoco::Simulation::load("", error) && !error.empty());
  check(!romujoco::Simulation::load(std::string_view("a\0.xml", 6), error));
  check(!romujoco::Simulation::load("missing-model.xml", error) && !error.empty());

  char diagnostic[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parse(argv[1], nullptr, nullptr, diagnostic, sizeof(diagnostic)), mj_deleteSpec);
  check(bool(spec));
  romujoco::mjModelPtr model(mj_compile(spec.get(), nullptr));
  check(bool(model));
  auto* native_model = model.get();
  auto simulation = romujoco::Simulation::from_model(model, error);
  check(simulation && !model && error.empty() && &simulation->model() == native_model);
  auto* address = simulation.get();
  auto moved_owner = std::move(simulation);
  check(moved_owner.get() == address && !simulation);
  simulation = std::move(moved_owner);
  check(simulation->data().xpos[3] == 0);
  simulation->data().qvel[0] = 1;
  simulation->step();
  check(std::abs(simulation->time() - .002) < 1e-14);
  check(std::abs(simulation->data().qpos[0] - .002) < 1e-14);
  check(simulation->data().xpos[3] == 0);  // No implicit forward.
  simulation->forward();
  check(std::abs(simulation->data().xpos[3] - .002) < 1e-14);
  check(!simulation->reset(-1) && !simulation->reset(1) && !simulation->reset("absent"));
  check(std::abs(simulation->time() - .002) < 1e-14);
  check(simulation->reset("initial") && simulation->time() == .25);
  check(simulation->data().qpos[0] == .5 && simulation->data().xpos[3] == .5);
  simulation->reset();
  check(simulation->time() == 0 && simulation->data().qpos[0] == 0);

  const std::string mjb = argv[2];
  mj_saveModel(&simulation->model(), mjb.c_str(), nullptr, 0);
  auto binary = romujoco::Simulation::load(mjb, error);
  check(binary && error.empty() && binary->model().nq == 1);
  std::filesystem::remove(mjb);
  const std::string path_with_suffix = std::string(argv[1]) + "ignored";
  auto text = romujoco::Simulation::load(
      std::string_view(path_with_suffix.data(), path_with_suffix.size() - 7), error);
  check(text && error.empty());
  for (int i = 0; i < 1000; ++i) {
    text->step();
  }
  check(std::abs(text->time() - 2) < 1e-10);
  for (int i = 0; i < 20; ++i) {
    auto owner = romujoco::Simulation::load(argv[1], error);
    check(bool(owner));
    owner->step();
  }
  std::cout << "Simulation ownership, XML/MJB, reset, freshness and lifetime PASS\n";
}
