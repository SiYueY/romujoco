#include <romujoco/simulation.hpp>

#include <array>
#include <cmath>
#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: quick_start MODEL\n";
    return 2;
  }
  try {
    std::string error;
    auto simulation = romujoco::Simulation::load(argv[1], error);
    if (!simulation) {
      std::cerr << error << '\n';
      return 1;
    }
    if (!simulation->reset("home")) {
      return 1;
    }
    const auto info = simulation->model_info();
    const std::array<std::string_view, 1> names{"slide"};
    const std::array<std::string_view, 1> sensor_names{"position"};
    auto joints = info.bind_joints(names);
    auto drives = info.bind_actuators(joints);
    auto sensors = info.bind_sensors(sensor_names);
    std::array<mjtNum, 1> q{}, measured{}, target{.1};
    for (int i = 0; i < 1000; ++i) {
      if (!drives.write_ctrl(simulation->data(), target)) {
        return 1;
      }
      simulation->step();
    }
    simulation->forward();
    if (!joints.read_qpos(simulation->data(), q) ||
        !sensors.read_sensordata(simulation->data(), measured)) {
      return 1;
    }
    std::cout << "time=" << simulation->time() << " position=" << q[0] << " sensor=" << measured[0]
              << '\n';
    return std::abs(q[0] - target[0]) < .005 && measured == q ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
