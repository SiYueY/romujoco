#include <romujoco/simulation.hpp>

#include <iostream>

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  if (simulation || error.find("header/runtime 3.17.0") == std::string::npos) {
    return 1;
  }
  std::cout << error << '\n';
}
