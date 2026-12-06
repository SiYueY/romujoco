#include <romujoco/stepper.hpp>
#include "controller.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <iostream>
#include <string_view>
#include <thread>

int main(int argc, char** argv) {
  if (argc < 2 || argc > 3 || (argc == 3 && std::string_view(argv[2]) != "--paced")) {
    std::cerr << "Usage: g1_simulation MODEL [--paced]\n";
    return 1;
  }
  try {
    std::string error;
    auto simulation = romujoco::Simulation::load(argv[1], error);
    if (!simulation) {
      std::cerr << error << '\n';
      return 1;
    }
    if (!simulation->reset("stand")) {
      std::cerr << "G1 stand keyframe missing\n";
      return 1;
    }
    example::G1Controller controller(*simulation);
    const auto info = simulation->model_info();
    const std::array<romujoco::Joint, 4> knees{
        info.joint("left_knee_joint"), info.joint("right_knee_joint"),
        info.joint("left_ankle_pitch_joint"), info.joint("right_ankle_pitch_joint")};
    std::array<mjtNum, 4> positions{}, velocities{};
    romujoco::Stepper stepper;
    stepper.set_paced(argc == 3);
    for (int steps = 0; steps < 200;) {
      if (stepper.step_due(*simulation)) {
        if (!controller.update() || !romujoco::gather_qpos(knees, simulation->data(), positions) ||
            !romujoco::gather_qvel(knees, simulation->data(), velocities)) {
          return 1;
        }
        const auto result = stepper.advance(*simulation);
        if (result != romujoco::Stepper::Status::kOk) {
          std::cerr << "Physics divergence or native autoreset; recover before resuming\n";
          return 1;
        }
        ++steps;
      }
      if (steps < 200) {
        std::this_thread::sleep_until(
            std::min(stepper.next_step_deadline(*simulation),
                     std::chrono::steady_clock::now() + std::chrono::milliseconds(5)));
      }
    }
    simulation->forward();
    std::cout << "G1 time=" << simulation->time() << " actuators=" << simulation->model().nactuator
              << " contacts=" << simulation->data().ncon << '\n';
    // Access native diagnostics at the same exclusive state boundary.
    std::cout << "constraints=" << simulation->data().nefc
              << " arena_high_water=" << simulation->data().maxuse_arena << '\n';
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
