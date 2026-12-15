#include <romujoco/simulation.hpp>
#include <string>
extern mjtNum release_access(const romujoco::Joint&, const mjData&);
extern mjtNum debug_access(const romujoco::Joint&, const mjData&);
int main(int argc, char** argv) {
  if (argc != 2) {
    return 2;
  }
  std::string error;
  auto s = romujoco::Simulation::load(argv[1], error);
  if (!s) {
    return 1;
  }
  auto j = s->model_info().joint(0);
  s->data().qpos[0] = 0.125;
  return debug_access(j, s->data()) == 0.125 && release_access(j, s->data()) == 0.125 ? 0 : 1;
}
