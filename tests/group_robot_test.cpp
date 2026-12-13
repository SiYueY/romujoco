#include <romujoco/simulation.hpp>
#include <romujoco/viewer/camera_capture.hpp>

#include "../example/unitree_g1/controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {
void check(bool result, const char* message) {
  if (!result) {
    throw std::runtime_error(message);
  }
}
auto load(const char* path) {
  std::string error;
  auto simulation = romujoco::Simulation::load(path, error);
  check(bool(simulation), error.c_str());
  return simulation;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) {
    return 1;
  }
  try {
    auto old = load(argv[1]);
    auto next = load(argv[1]);
    const std::string_view kind(argv[2]);
    auto old_info = old->model_info();
    auto info = next->model_info();
    auto& model = next->model();
    std::vector<int> ids;
    if (kind == "duo") {
      for (const auto side : {"left", "right"}) {
        for (int i = 1; i <= 7; ++i) {
          ids.push_back(info.joint_id(std::string(side) + "_fr3v2_1_joint" + std::to_string(i)));
        }
      }
    } else if (kind == "g1") {
      check(model.nactuator == 29, "G1 actuator count");
      for (int id = 28; id >= 0; --id) {
        ids.push_back(model.actuator_trnid[2 * id]);
      }
    } else if (kind == "fr3") {
      for (int id = 0; id < model.njnt; ++id) {
        if (info.direct_joint_actuator_ids(id).size() == 1) {
          ids.push_back(id);
        }
      }
      check(ids.size() == 7, "FR3 joint count");
    } else {
      return 1;
    }
    auto joints = info.bind_joints(ids);
    auto actuators = info.bind_actuators(joints);
    std::vector<romujoco::Joint> old_joints;
    std::vector<romujoco::Actuator> old_actuators;
    for (int id : ids) {
      old_joints.push_back(old_info.joint(id));
      const auto direct = old_info.direct_joint_actuator_ids(id);
      check(direct.size() == 1, "Unique native pair");
      old_actuators.push_back(old_info.actuator(direct.front()));
    }
    std::vector<mjtNum> controls(ids.size(), .02), q(ids.size()), v(ids.size()), oq(q), ov(v);
    std::unique_ptr<example::G1Controller> controller;
    if (kind == "g1") {
      controller = std::make_unique<example::G1Controller>(*old);
      check(joints.read_qpos(next->data(), controls), "G1 position hold");
    } else if (kind == "duo") {
      std::fill(controls.begin(), controls.begin() + 7, .01);
      std::fill(controls.begin() + 7, controls.end(), -.01);
    }
    std::vector<mjtNum> a(mj_stateSize(&model, mjSTATE_INTEGRATION)), b(a.size());
    for (int step = 0; step < 120; ++step) {
      check(joints.read_qpos(next->data(), q) && joints.read_qvel(next->data(), v) &&
                romujoco::gather_qpos(old_joints, old->data(), oq) &&
                romujoco::gather_qvel(old_joints, old->data(), ov) && q == oq && v == ov,
            "Group/array state reads");
      check((controller ? controller->update()
                        : romujoco::scatter_ctrl(old_actuators, controls, old->data())) &&
                actuators.write_ctrl(next->data(), controls),
            "Group/array control writes");
      old->step();
      next->step();
      mj_getState(&old->model(), &old->data(), a.data(), mjSTATE_INTEGRATION);
      mj_getState(&model, &next->data(), b.data(), mjSTATE_INTEGRATION);
      check(a == b && std::all_of(a.begin(), a.end(), [](mjtNum x) { return std::isfinite(x); }),
            "Complete integration state mismatch");
    }
    if (kind == "duo") {
      using namespace romujoco::viewer;
      next->forward();
      const std::array<CameraConfig, 3> configs{{
          {info.camera_id("head_zed_left"), 96, 64},
          {info.camera_id("d435_left_rgb"), 64, 48},
          {info.camera_id("d435_right_rgb"), 80, 56},
      }};
      std::string error;
      auto camera = CameraCapture::create(model, configs, error);
      check(bool(camera), error.c_str());
      std::array<std::vector<unsigned char>, 3> rgb;
      std::array<CameraFrame, 3> frames{};
      for (std::size_t i = 0; i < configs.size(); ++i) {
        rgb[i].resize(3 * configs[i].width * configs[i].height);
        frames[i] = {configs[i].camera_id, rgb[i], {}, {}, {}};
      }
      check(camera->capture(next->data(), frames), "Duo mixed-resolution camera batch");
      for (const auto& frame : frames) {
        check(frame.info.time == next->time(), "Duo batch timestamp");
      }
      check(camera->capture(next->data(), {frames.data() + 1, 2}), "Duo wrist subset");
    }
    std::cout << kind << " " << ids.size()
              << " pairs: 120 complete integration states exact, group/array PASS\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
