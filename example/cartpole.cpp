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
constexpr char kCartpole[] = R"(<mujoco>
  <option timestep=".002" integrator="RK4"/>
  <visual><global offwidth="160" offheight="120"/><map znear=".01" zfar="20"/></visual>
  <worldbody>
    <camera name="view" pos="0 -3 .8" xyaxes="1 0 0 0 .3 .95"/>
    <geom type="plane" size="3 3 .1"/>
    <body name="cart" pos="0 0 .1">
      <joint name="slide" type="slide" axis="1 0 0"/>
      <geom type="box" size=".2 .1 .1" mass="1"/>
      <body name="pole" pos="0 0 .2">
        <joint name="hinge" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 1" size=".03" mass=".2"/>
      </body>
    </body>
  </worldbody>
  <actuator><motor name="force" joint="slide" ctrlrange="-20 20"/></actuator>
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

void control(mjModel& model, mjData& data) {
  const int joint = mj_name2id(&model, mjOBJ_JOINT, "slide");
  const auto qpos = model.jnt_qposadr[joint], dof = model.jnt_dofadr[joint];
  data.ctrl[0] = std::clamp(-8.0 * data.qpos[qpos] - 2.0 * data.qvel[dof], -20.0, 20.0);
}
}  // namespace

int main() {
  auto simulation = make_simulation();
  if (!simulation) {
    return 1;
  }
  std::string error;
  const int camera_id = mj_name2id(&simulation->model(), mjOBJ_CAMERA, "view");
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
  for (int tick = 0; tick < kControlTicks; ++tick) {
    control(simulation->model(), simulation->data());
    oracle->ctrl[0] = simulation->data().ctrl[0];
    for (int substep = 0; substep < kPhysicsSubsteps; ++substep) {
      simulation->step();
      mj_step(&simulation->model(), oracle.get());
    }
    simulation->forward();
    if (!capture->capture(simulation->data(), frame)) {
      std::cerr << "Cartpole camera capture failed\n";
      return 1;
    }
  }
  if (simulation->time() != oracle->time ||
      std::abs(simulation->data().qpos[0] - oracle->qpos[0]) > 1e-12) {
    std::cerr << "Simulation::step diverges from native integration\n";
    return 1;
  }
  std::cout << "Cartpole 100 control ticks / 500 RK4 steps / 100 RGB frames PASS; time="
            << simulation->time() << " qpos=" << simulation->data().qpos[0] << '\n';
  return 0;
}
