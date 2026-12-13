#include "../src/viewer/sync_detail.hpp"

#include <romujoco/simulation.hpp>

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  try {
    std::string error;
    auto simulation = romujoco::Simulation::load(argv[1], error);
    if (!simulation) {
      throw std::runtime_error(error);
    }
    auto& model = simulation->model();
    auto& data = simulation->data();
    data.qpos[0] = .37;
    data.time = .19;
    const auto before = data.qpos[0];
    const std::vector<mjtNum> keys(model.key_qpos, model.key_qpos + model.nkey * model.nq);
    using romujoco::viewer::detail::discard_invalid_keyframe;
    for (const int key : {-1, static_cast<int>(model.nkey)}) {
      for (const int mask : {1, 2, 3}) {
        bool load = mask & 1;
        bool save = mask & 2;
        if (!discard_invalid_keyframe(load, save, key, model.nkey) || load || save) {
          throw std::runtime_error("Invalid pending request not discarded");
        }
        // Exact native operations guarded by Sync: invalid indices must never
        // reach them, so actual data/keyframes remain unchanged.
        if (load) {
          mj_resetDataKeyframe(&model, &data, key);
        }
        if (save) {
          mj_setKeyframe(&model, &data, key);
        }
        if (data.qpos[0] != before || data.time != .19 ||
            !std::equal(keys.begin(), keys.end(), model.key_qpos)) {
          throw std::runtime_error("Invalid request modified native state");
        }
      }
    }
    bool load = true, save = true;
    if (discard_invalid_keyframe(load, save, 0, model.nkey) || !load || !save) {
      throw std::runtime_error("Valid pending requests must remain pending");
    }
    std::cout
        << "Production key guard negative/upper-bound load/save, native data unchanged PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
