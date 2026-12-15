static_assert(__cplusplus >= 202002L, "SDK must propagate C++20");
#include <romujoco/simulation.hpp>

#include <dlfcn.h>

#include <cmath>
#include <fstream>
#include <iostream>
#include <set>
#include <string>

int main(int argc, char** argv) {
  if (argc != 2 || mj_version() != 3017000) {
    return 1;
  }
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  if (!simulation) {
    std::cerr << error << '\n';
    return 1;
  }
  const auto info = simulation->model_info();
  const int joint_id = info.joint_id("slide");
  if (joint_id < 0 || info.joint(joint_id).qpos(simulation->data()).size() != 1) {
    return 1;
  }
  for (int i = 0; i < 1000; ++i) {
    simulation->step();
  }
  if (std::abs(simulation->time() - 1000 * simulation->model().opt.timestep) > 1e-10) {
    return 1;
  }
  Dl_info engine{};
  if (!dladdr(reinterpret_cast<void*>(&mj_version), &engine)) {
    return 1;
  }
  std::set<std::string> engines;
  std::ifstream maps("/proc/self/maps");
  for (std::string line; std::getline(maps, line);) {
    auto path = line.find('/');
    if (path == std::string::npos) {
      continue;
    }
    line = line.substr(path);
    if (line.find("libmujoco.so") != std::string::npos) {
      engines.insert(line);
    }
    for (const auto* forbidden : {"libGL.so", "libEGL", "libglfw", "libromujoco_viewer", "libssl",
                                  "libuv", "libpython", "librcl", "libyaml"}) {
      if (line.find(forbidden) != std::string::npos) {
        return 1;
      }
    }
  }
  if (engines.size() != 1) {
    return 1;
  }
  std::cout << "1000 steps; one engine: " << engine.dli_fname << '\n';
}
