#include <mujoco/mujoco.h>

#include <cmath>
#include <iostream>
#include <memory>

int main() {
  static_assert(mjVERSION_HEADER == 3017000, "MuJoCo 3.17.0 required");
  if (mj_version() != mjVERSION_HEADER) {
    return 1;
  }
  char error[2048]{};
  using SpecOwner = std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)>;
  using ModelOwner = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
  using DataOwner = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
  SpecOwner spec(mj_parseXMLString("<mujoco><worldbody><body><joint type='slide'/><geom size='.1'/>"
                                   "</body></worldbody></mujoco>",
                                   nullptr, error, sizeof(error)),
                 mj_deleteSpec);
  if (!spec) {
    std::cerr << error << '\n';
    return 1;
  }
  ModelOwner model(mj_compile(spec.get(), nullptr), mj_deleteModel);
  if (!model) {
    std::cerr << mjs_getError(spec.get()) << '\n';
    return 1;
  }
  DataOwner data(mj_makeData(model.get()), mj_deleteData);
  if (!data) {
    return 1;
  }
  for (int i = 0; i < 1000; ++i) {
    mj_step(model.get(), data.get());
  }
  if (std::abs(data->time - 1000 * model->opt.timestep) > 1e-10) {
    return 1;
  }
  std::cout << "MuJoCo " << mj_versionString() << ": 1000 steps, time=" << data->time << '\n';
}
