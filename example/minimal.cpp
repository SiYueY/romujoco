#include <romujoco/simulation.hpp>

#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
  if (argc != 2) { std::cerr << "Usage: minimal MODEL\n"; return 1; }
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  if (!simulation) { std::cerr << error << '\n'; return 1; }
  simulation->reset();
  // Immediate native state is caller-owned. Restore does not refresh poses.
  std::vector<mjtNum> initial(mj_stateSize(&simulation->model(), mjSTATE_INTEGRATION));
  mj_getState(&simulation->model(), &simulation->data(), initial.data(), mjSTATE_INTEGRATION);
  for (int i = 0; i < 1000; ++i) simulation->step();
  simulation->forward();
  std::cout << "time=" << simulation->time() << " nq=" << simulation->model().nq
            << " contacts=" << simulation->data().ncon << '\n';
  mj_setState(&simulation->model(), &simulation->data(), initial.data(), mjSTATE_INTEGRATION);
  simulation->forward();
  // After time changes an application also resynchronizes its controller/timing.
}
