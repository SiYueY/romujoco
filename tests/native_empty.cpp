#include <mujoco/mujoco.h>

#include <iostream>
#include <memory>

// Standalone upstream reproduction: deliberately does not include/link RoMuJoCo.
int main() {
  char error[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString("<mujoco/>", nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!spec) { std::cerr << error << '\n'; return 1; }
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_compile(spec.get(), nullptr), mj_deleteModel);
  if (!model) { std::cerr << mjs_getError(spec.get()) << '\n'; return 1; }
  std::cout << "Raw MuJoCo empty model nq=" << model->nq << " nv=" << model->nv << '\n';
}
