#include <romujoco/simulation.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
}  // namespace
int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  const auto timer = mjcb_time;
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  auto& model = simulation->model();
  auto& data = simulation->data();
  auto info = simulation->model_info();
  const auto sensor = info.sensor("contact");
  check(sensor.dim() == 4, "Contact found + three force components");
  check(data.ncon == 1 && data.contact[0].efc_address >= 0, "Actual active contact");
  std::array<mjtNum, 6> force{};
  mj_contactForce(&model, &data, 0, force.data());
  check(sensor.sensordata(data)[0] == 1 && force[0] > 0 &&
            std::abs(sensor.sensordata(data)[1] - force[0]) < 1e-10 &&
            info.sensor("touch").sensordata(data)[0] > 0,
        "Native contact force and sensors");
  // Contact frame normal force is not a world-frame six-vector.
  // MuJoCo 3.17 detects up to margin+gap, activates only below margin.
  data.qpos[2] = .125;
  simulation->forward();
  force.fill(0);
  check(data.ncon == 1 && data.contact[0].efc_address < 0, "Gap contact found but inactive");
  mj_contactForce(&model, &data, 0, force.data());
  check(sensor.sensordata(data)[0] == 1 && force[0] == 0 && sensor.sensordata(data)[1] == 0,
        "Found is not proof of load-bearing force");
  data.qpos[2] = 1;
  simulation->forward();
  check(data.ncon == 0 && sensor.sensordata(data)[0] == 0, "Separated contact");
  const auto body = info.body("ball");
  const auto joint = info.joint("free");
  auto wrench = body.xfrc_applied(data);
  auto dof_force = joint.qfrc_applied(data);
  wrench[0] = 2;
  dof_force[0] = 3;
  simulation->step();
  check(data.qvel[0] > 0 && wrench[0] == 2 && dof_force[0] == 3,
        "COM wrench and DOF force act and persist");
  std::fill(wrench.begin(), wrench.end(), 0);
  std::fill(dof_force.begin(), dof_force.end(), 0);
  std::array<mjtNum, 3> applied_force{1, 0, 0}, torque{}, point{0, 0, 1};
  mj_applyFT(&model, &data, applied_force.data(), torque.data(), point.data(), body.id(),
             data.qfrc_applied);
  check(dof_force[0] != 0, "Native arbitrary point force targets caller-selected DOF array");
  simulation->reset();
  check(wrench[0] == 0 && dof_force[0] == 0, "Native reset clears applied inputs");
  check(model.nbuffer > 0 && data.narena > 0 && data.maxuse_arena <= data.narena,
        "Native diagnostic memory counts are available");
  check(mjcb_time == timer, "Core never changes global timing callback");
  std::cout << "S07 contact active/gap/miss, native forces, applied inputs and diagnostics PASS\n";
}
