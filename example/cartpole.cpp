#include <romujoco/simulation.hpp>
#include <romujoco/viewer/camera_capture.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace {
constexpr int kControlTicks = 100;
constexpr int kPhysicsSubsteps = 5;
constexpr int kWidth = 160, kHeight = 120;
// Original Cartpole MJCF from google-deepmind/reaf-sim,
// commit 80fa03e75e8925d893dd380e3f65ccd7fd88c5bf (Apache-2.0).
constexpr char kCartpole[] = R"(
<mujoco model="cart-pole">
  <option timestep="0.01" integrator="RK4">
    <flag contact="disable" energy="disable"/>
  </option>
  <default>
    <default class="pole">
      <joint type="hinge" axis="0 1 0" damping="2e-6"/>
      <geom type="capsule" fromto="0 0 0 0 0 1" size="0.045" mass=".1"/>
    </default>
  </default>
  <visual>
    <headlight ambient="0.6 0.6 0.6" diffuse="0.3 0.3 0.3"/>
  </visual>
  <worldbody>
    <light name="light" pos="0 0 6"/>
    <camera name="fixed" pos="0 -4 1" zaxis="0 -1 0"/>
    <geom name="floor" pos="0 0 -.05" size="4 4 .2" type="plane"/>
    <geom name="rail1" type="capsule" pos="0  .07 1" zaxis="1 0 0" size="0.02 2"/>
    <geom name="rail2" type="capsule" pos="0 -.07 1" zaxis="1 0 0" size="0.02 2"/>
    <body name="cart" pos="0 0 1">
      <joint name="slider" type="slide" limited="true" axis="1 0 0" range="-1.8 1.8" solreflimit=".08 1" damping="5e-4"/>
      <geom name="cart" type="box" size="0.2 0.15 0.1" mass="1"/>
      <body name="pole_1" childclass="pole">
        <joint name="hinge_1"/>
        <geom name="pole_1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="slider" joint="slider" forcerange="-10 10" ctrlrange="-10 10" ctrllimited="true" forcelimited="true"/>
  </actuator>
</mujoco>)";

std::unique_ptr<romujoco::Simulation> make_simulation() {
  char diagnostic[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(kCartpole, nullptr, diagnostic, sizeof(diagnostic)), mj_deleteSpec);
  if (!spec) {
    std::cerr << diagnostic << '\n';
    return nullptr;
  }
  romujoco::mjModelPtr model(mj_compile(spec.get(), nullptr));
  if (!model) {
    std::cerr << mjs_getError(spec.get()) << '\n';
    return nullptr;
  }
  std::string error;
  auto simulation = romujoco::Simulation::from_model(model, error);
  if (!simulation) {
    std::cerr << error << '\n';
  }
  return simulation;
}

}  // namespace

int main() {
  auto simulation = make_simulation();
  if (!simulation) {
    return 1;
  }
  std::string error;
  const auto info = simulation->model_info();
  const int camera_id = info.camera_id("fixed");
  const std::array<int, 1> slider_ids{info.joint_id("slider")};
  auto joints = info.bind_joints(slider_ids);
  auto actuators = info.bind_actuators(joints);
  const std::array<romujoco::viewer::CameraConfig, 1> configs{{{camera_id, kWidth, kHeight}}};
  auto capture = romujoco::viewer::CameraCapture::create(simulation->model(), configs, error);
  if (!capture) {
    std::cerr << error << '\n';
    return 1;
  }
  std::vector<unsigned char> rgb(3 * kWidth * kHeight);
  std::array<romujoco::viewer::CameraFrame, 1> frame{{{camera_id, rgb, {}, {}, {}}}};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> oracle(mj_makeData(&simulation->model()),
                                                           mj_deleteData);
  if (!oracle) {
    return 1;
  }
  auto& model = simulation->model();
  auto& data = simulation->data();
  mj_forward(&model, oracle.get());
  std::vector<mjtNum> actual(mj_stateSize(&model, mjSTATE_INTEGRATION)), expected(actual.size());
  const auto equal_state = [&] {
    mj_getState(&model, &data, actual.data(), mjSTATE_INTEGRATION);
    mj_getState(&model, oracle.get(), expected.data(), mjSTATE_INTEGRATION);
    return actual == expected &&
           std::all_of(actual.begin(), actual.end(), [](mjtNum x) { return std::isfinite(x); });
  };
  std::array<mjtNum, 1> command{}, q{}, v{};
  for (int tick = 0; tick < kControlTicks; ++tick) {
    command[0] = 4 * std::sin(.17 * tick);
    if (!actuators.write_ctrl(data, command)) {
      return 1;
    }
    oracle->ctrl[0] = command[0];
    for (int substep = 0; substep < kPhysicsSubsteps; ++substep) {
      simulation->step();
      mj_step(&model, oracle.get());
      if (!equal_state()) {
        std::cerr << "Integration state mismatch at tick " << tick << ", substep " << substep
                  << '\n';
        return 1;
      }
    }
    if (!joints.read_qpos(data, q) || !joints.read_qvel(data, v) || q[0] != oracle->qpos[0] ||
        v[0] != oracle->qvel[0]) {
      return 1;
    }
    simulation->forward();
    mj_forward(&model, oracle.get());
    if (!equal_state() || !capture->capture(data, frame) || frame[0].info.time != data.time) {
      std::cerr << "Cartpole observation boundary failed\n";
      return 1;
    }
  }
  if (std::abs(simulation->time() - 5) > 1e-10) {
    return 1;
  }
  std::cout << "Cartpole 100 control ticks / 500 RK4 steps / 100 RGB frames PASS; time="
            << simulation->time() << " qpos=" << simulation->data().qpos[0] << '\n';
  return 0;
}
