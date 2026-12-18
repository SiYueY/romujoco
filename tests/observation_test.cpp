#include <romujoco/simulation.hpp>
#include <span>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <type_traits>

namespace {
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
bool near(mjtNum a, mjtNum b) {
  return std::abs(a - b) < 1e-10;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  static_assert(
      std::is_same_v<decltype(std::declval<romujoco::Sensor>().sensordata(std::declval<mjData&>())),
                     std::span<const mjtNum>>);
  static_assert(
      std::is_same_v<decltype(std::declval<romujoco::Site>().xmat(std::declval<mjData&>())),
                     std::span<const mjtNum>>);
  static_assert(
      std::is_same_v<decltype(std::declval<romujoco::Camera>().xpos(std::declval<mjData&>())),
                     std::span<const mjtNum>>);
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  auto info = simulation->model_info();
  auto& model = simulation->model();
  auto& data = simulation->data();
  const auto body = info.body("moving"), mocap = info.body("mocap");
  const auto site = info.site("site");
  const auto camera = info.camera("camera");
  check(body.xpos(data).data() == data.xpos + 3 * body.id() && body.xpos(data).size() == 3 &&
            body.xquat(data).data() == data.xquat + 4 * body.id() && body.xquat(data).size() == 4 &&
            body.xmat(data).data() == data.xmat + 9 * body.id() && body.xmat(data).size() == 9,
        "Body world pose layout");
  check(site.xpos(data).data() == data.site_xpos + 3 * site.id() && site.xpos(data).size() == 3 &&
            site.xmat(data).data() == data.site_xmat + 9 * site.id() &&
            site.xmat(data).size() == 9 &&
            camera.xpos(data).data() == data.cam_xpos + 3 * camera.id() &&
            camera.xpos(data).size() == 3 &&
            camera.xmat(data).data() == data.cam_xmat + 9 * camera.id() &&
            camera.xmat(data).size() == 9,
        "Site/Camera world pose layout");
  check(near(site.xpos(data)[1], .2) && near(camera.xpos(data)[2], .3), "Initial derived pose");
  data.qvel[0] = 1;
  simulation->step();
  check(near(data.qpos[0], .01) && body.xpos(data)[0] == 0 && site.xpos(data)[0] == 0 &&
            camera.xpos(data)[0] == 0 && info.sensor("current").sensordata(data)[0] == 0,
        "Step integration and derived sensor/pose freshness");
  simulation->forward();
  check(near(body.xpos(data)[0], .01) && near(site.xpos(data)[0], .01) &&
            near(camera.xpos(data)[0], .01) &&
            near(info.sensor("current").sensordata(data)[0], .01),
        "Explicit native forward");
  const auto& readonly = data;
  check(body.mocap_pos(data).empty() && body.mocap_quat(data).empty(), "Non-mocap empty views");
  check(mocap.mocap_pos(data).data() == data.mocap_pos && mocap.mocap_pos(data).size() == 3 &&
            mocap.mocap_quat(data).data() == data.mocap_quat &&
            mocap.mocap_quat(data).size() == 4 &&
            mocap.mocap_pos(readonly).data() == data.mocap_pos &&
            mocap.mocap_quat(readonly).data() == data.mocap_quat,
        "Mocap layout/const views");
  mocap.mocap_pos(data)[0] = 4;
  check(mocap.xpos(data)[0] == 1, "Mocap mutation requires forward");
  simulation->forward();
  check(mocap.xpos(data)[0] == 4, "Mocap forward");
  auto wrench = body.xfrc_applied(data);
  check(wrench.size() == 6 && wrench.data() == data.xfrc_applied + 6 * body.id() &&
            body.xfrc_applied(readonly).data() == wrench.data(),
        "Native COM world wrench layout");
  for (int i = 0; i < 6; ++i) {
    wrench[i] = i + 1;
  }
  simulation->step();
  check(wrench[0] == 1 && wrench[5] == 6, "Applied wrench persists until changed/reset");
  std::fill(wrench.begin(), wrench.end(), 0);

  simulation->reset();
  using DataOwner = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
  DataOwner native(mj_makeData(&model), mj_deleteData);
  check(bool(native), "Independent native reference data");
  mj_forward(&model, native.get());
  for (int step = 0; step < 4; ++step) {
    data.qpos[0] = native->qpos[0] = 10 * (step + 1);
    simulation->step();
    mj_step(&model, native.get());
    for (int id = 0; id < model.nsensor; ++id) {
      const auto sensor = info.sensor(id);
      check(sensor.type() == model.sensor_type[id] && sensor.dim() == model.sensor_dim[id] &&
                sensor.sensordata(data).data() == data.sensordata + model.sensor_adr[id],
            "Native sensor metadata");
      check(std::equal(sensor.sensordata(data).begin(), sensor.sensordata(data).end(),
                       native->sensordata + model.sensor_adr[id]),
            "Native sampling/delay/interval parity");
    }
    if (step >= 2) {
      check(near(info.sensor("delayed").sensordata(data)[0], 10 * (step - 1)),
            "Two-step native sensor delay");
    }
  }
  std::array<mjtNum, 1> output{};
  const auto history = info.sensor("history");
  const auto current = info.sensor("current");
  const auto delayed = info.sensor("delayed");
  check(mj_readSensor(&model, &data, current.id(), data.time, output.data(), -1) ==
            current.sensordata(data).data(),
        "No-history returns current borrowed block");
  const auto* exact = mj_readSensor(&model, &data, history.id(), .01, output.data(), 0);
  check(exact && near(exact[0], 20), "Exact/ZOH history returns borrowed sample");
  check(mj_readSensor(&model, &data, history.id(), .015, output.data(), -1) == nullptr &&
            near(output[0], 25),
        "Linear interpolation returns nullptr and fills caller buffer");
  const auto* delayed_value = mj_readSensor(&model, &data, delayed.id(), .03, output.data(), 0);
  check(delayed_value && near(delayed_value[0], 20), "Native history uses time minus model delay");
  data.qpos[0] = 9999;
  simulation->forward();
  check(near(current.sensordata(data)[0], 9999) && delayed.sensordata(data)[0] < 9999,
        "Forward cannot eliminate native sensor delay");
  std::cout << "S03/S04 readonly poses, mocap/wrench, native sensor history/delay/freshness PASS\n";
}
