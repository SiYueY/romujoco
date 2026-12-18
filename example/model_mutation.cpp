#include <romujoco/simulation.hpp>
#include <romujoco/viewer/camera_capture.hpp>
#include <romujoco/viewer/web_viewer.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {
void check(bool ok, const char* diagnostic) {
  if (!ok) {
    throw std::runtime_error(diagnostic);
  }
}
std::vector<mjtNum> state(const mjModel& model, const mjData& data) {
  std::vector<mjtNum> result(mj_stateSize(&model, mjSTATE_INTEGRATION));
  mj_getState(&model, &data, result.data(), mjSTATE_INTEGRATION);
  return result;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2 && argc != 3) {
    std::cerr << "Usage: model_mutation OBSERVATION_XML [WEB_ASSETS]\n";
    return 1;
  }
  try {
    using namespace romujoco::viewer;
    std::string error;
    auto simulation = romujoco::Simulation::load(argv[1], error);
    check(bool(simulation), error.c_str());
    auto& model = simulation->model();
    auto& data = simulation->data();
    const auto info = simulation->model_info();
    const int body_id = info.body_id("moving");
    const int camera_id = info.camera_id("camera");
    check(body_id > 0 && camera_id >= 0 && model.body_geomnum[body_id] > 0,
          "Expected observation fixture");
    const int geom_id = model.body_geomadr[body_id];
    const std::array<CameraConfig, 1> config{{{camera_id, 64, 48}}};
    auto camera = CameraCapture::create(model, config, error);
    check(bool(camera), error.c_str());
    std::vector<unsigned char> rgb(64 * 48 * 3);
    std::array<CameraFrame, 1> frames{{{camera_id, rgb, {}, {}, {}}}};
    std::unique_ptr<WebViewer> web;
    if (argc == 3) {
      WebViewer::Config web_config;
      web_config.assets_directory = argv[2];
      web = WebViewer::start(*simulation, web_config, error);
      check(bool(web), error.c_str());
    }
    simulation->step();
    simulation->forward();
    check(camera->capture(data, frames), "Before mutation capture");
    const auto old_fx = frames[0].info.fx;
    if (web) {
      check(web->publish(), "Before mutation publication");
    }
    // Application owns the only writer. No concurrent shared-model consumers
    // exist here; the network thread owns immutable packets, not Model/Data.
    // A live native viewer or independent observation worker must first be
    // stopped/joined if it could access the shared model during mutation.
    camera.reset();
    std::unique_ptr<mjData, decltype(&mj_deleteData)> scratch(mj_makeData(&model), mj_deleteData);
    check(bool(scratch), "Independent native workspace");
    const auto before = state(model, data);
    model.body_mass[body_id] *= 1.1;
    for (int axis = 0; axis < 3; ++axis) {
      model.body_inertia[3 * body_id + axis] *= 1.1;
    }
    model.geom_friction[3 * geom_id] *= 1.1;
    model.cam_fovy[camera_id] *= .75;
    mj_setConst(&model, scratch.get());
    check(state(model, data) == before, "Scratch setConst must preserve this fixture state");
    simulation->forward();
    // Re-establish the snapshot after model mutation before using derived data.
    const auto refreshed = state(model, data);
    mj_setState(&model, scratch.get(), refreshed.data(), mjSTATE_INTEGRATION);
    mj_forward(&model, scratch.get());
    check(data.time == scratch->time &&
              std::equal(data.cam_xpos, data.cam_xpos + 3 * model.ncam, scratch->cam_xpos),
          "Independent fresh poses");
    if (web) {
      check(web->refresh_model(error), error.c_str());
      check(web->publish(), "Refreshed model publication");
    }
    camera = CameraCapture::create(model, config, error);
    check(camera && camera->capture(*scratch, frames), "Recreate for changed projection");
    check(frames[0].info.fx > old_fx && frames[0].info.time == data.time &&
              state(model, data) == refreshed,
          "Fresh independent camera after model mutation");
    if (web) {
      web->stop();
    }
    std::cout << "Exclusive model mutation: mass/inertia/friction/setConst/snapshot/Camera recreate"
              << (web ? "/Web refresh" : "") << " PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
