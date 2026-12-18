#include <romujoco/simulation.hpp>

#include <array>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: minimal MODEL\n";
    return 1;
  }
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  if (!simulation) {
    std::cerr << error << '\n';
    return 1;
  }
  simulation->reset();
  // Immediate native state is caller-owned. Restore does not refresh poses.
  std::vector<mjtNum> initial(mj_stateSize(&simulation->model(), mjSTATE_INTEGRATION));
  mj_getState(&simulation->model(), &simulation->data(), initial.data(), mjSTATE_INTEGRATION);
  for (int i = 0; i < 1000; ++i) {
    simulation->step();
  }
  simulation->forward();
  // Contact indices and contact-frame forces are valid only at this boundary.
  if (simulation->data().ncon > 0) {
    std::array<mjtNum, 6> force{};
    mj_contactForce(&simulation->model(), &simulation->data(), 0, force.data());
    std::cout << "first contact normal force=" << force[0] << '\n';
  }
  std::cout << "time=" << simulation->time() << " nq=" << simulation->model().nq
            << " contacts=" << simulation->data().ncon << '\n';
  std::cout << "constraints=" << simulation->data().nefc
            << " model_bytes=" << simulation->model().nbuffer
            << " arena_high_water=" << simulation->data().maxuse_arena
            << " native_timing=" << (mjcb_time ? "available" : "unavailable") << '\n';
  if (simulation->model().nsensor > 0) {
    const auto sensor = simulation->model_info().sensor(0);
    std::vector<mjtNum> sample(sensor.dim());
    const auto* values = mj_readSensor(&simulation->model(), &simulation->data(), sensor.id(),
                                       simulation->time(), sample.data(), -1);
    if (!values) {
      values = sample.data();  // Native interpolation writes the caller buffer.
    }
    if (!sample.empty()) {
      std::cout << "sensor[0]=" << values[0] << '\n';
    }
    // Consume before another native history/data mutation; delay remains native.
  }
  mj_setState(&simulation->model(), &simulation->data(), initial.data(), mjSTATE_INTEGRATION);
  simulation->forward();
  // After time changes an application also resynchronizes its controller/timing.
}
