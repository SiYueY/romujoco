#include <romujoco/simulation.hpp>

#include <iostream>
#include <string>

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: minimal MODEL\n";
    return 2;
  }
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  if (!simulation) {
    std::cerr << error << '\n';
    return 1;
  }
  for (int i = 0; i < 1000; ++i) {
    simulation->step();
  }
  std::cout << "Simulation time: " << simulation->time() << '\n';
}
