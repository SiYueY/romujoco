#include <mujoco/mujoco.h>

#include <iostream>
#include <memory>

// Standalone upstream reproduction: deliberately does not include/link RoMuJoCo.
int main(int argc, char** argv) {
  if (argc == 3) {
    mj_loadPluginLibrary(argv[1]);
    char error[2048]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parse(argv[2], nullptr, nullptr, error, sizeof(error)), mj_deleteSpec);
    if (!spec) {
      std::cerr << error << '\n';
      return 1;
    }
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_compile(spec.get(), nullptr),
                                                              mj_deleteModel);
    if (!model) {
      std::cerr << mjs_getError(spec.get()) << '\n';
      return 1;
    }
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    if (!data) {
      return 1;
    }
    mj_step(model.get(), data.get());
    std::cout << "Raw MuJoCo plugin model nplugin=" << model->nplugin << " step time=" << data->time
              << '\n';
    return 0;
  }
  if (argc == 2) {
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> binary(mj_loadModel(argv[1], nullptr),
                                                               mj_deleteModel);
    if (!binary) {
      return 1;
    }
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(binary.get()),
                                                           mj_deleteData);
    if (!data) {
      return 1;
    }
    mj_forward(binary.get(), data.get());
    mj_step(binary.get(), data.get());
    std::cout << "Raw MuJoCo binary zero-DOF step time=" << data->time << '\n';
    return 0;
  }
  if (argc != 1) {
    return 1;
  }
  char error[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString("<mujoco/>", nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!spec) {
    std::cerr << error << '\n';
    return 1;
  }
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_compile(spec.get(), nullptr),
                                                            mj_deleteModel);
  if (!model) {
    std::cerr << mjs_getError(spec.get()) << '\n';
    return 1;
  }
  std::cout << "Raw MuJoCo empty model nq=" << model->nq << " nv=" << model->nv << '\n';
}
