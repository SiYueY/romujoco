#include <romujoco/lidar.hpp>
#include <romujoco/stepper.hpp>
#include <romujoco/viewer/camera_capture.hpp>
#include <romujoco/viewer/simulate_viewer.hpp>
#include <romujoco/viewer/web_viewer.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>
#include "sync_helper.hpp"

namespace {
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
}  // namespace

// A real UI thread and one physics writer exercise all enabled consumers on
// the unchanged fixture. Models without a fixed camera/named site report that
// boundary explicitly; the small observation fixture requires both modalities.
int main(int argc, char** argv) {
  if (argc != 3 && argc != 4) {
    return 1;
  }
  try {
    if (argc == 4) {
      mj_loadPluginLibrary(argv[3]);
    }
    std::string error;
    auto simulation = romujoco::Simulation::load(argv[1], error);
    check(bool(simulation), error.c_str());
    auto independent = romujoco::Simulation::load(argv[1], error);
    check(bool(independent), error.c_str());
    const auto original_timer = mjcb_time;
    auto native =
        romujoco::viewer::SimulateViewer::attach(*simulation, "Combined fixed fixture", error);
    check(bool(native), error.c_str());
    std::atomic_bool ui_done{false}, failed{false};
    int steps = 0, captures = 0, scans = 0, publications = 0;
    std::thread writer([&] {
      try {
        using Clock = std::chrono::steady_clock;
        const auto deadline = Clock::now() + std::chrono::seconds(30);
        while (!native->is_ready() && !ui_done.load() && Clock::now() < deadline) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        check(native->is_ready(), "Combined Native readiness");
        const auto& model = simulation->model();
        romujoco::viewer::WebViewer::Config config;
        config.assets_directory = argv[2];
        auto web = romujoco::viewer::WebViewer::start(*simulation, config, error);
        if (model.nplugin) {
          check(!web && error.find("plugin") != std::string::npos,
                "Fixed official WASM must diagnose unsupported native plugins");
          std::cout << "Web unavailable: " << error << '\n';
        } else {
          check(bool(web), error.c_str());
        }
        std::unique_ptr<romujoco::viewer::CameraCapture> camera;
        int camera_id = -1;
        for (int id = 0; id < model.ncam && !camera; ++id) {
          if (model.cam_projection[id] == mjPROJ_PERSPECTIVE) {
            const std::array<romujoco::viewer::CameraConfig, 1> configs{{{id, 64, 64}}};
            camera = romujoco::viewer::CameraCapture::create(model, configs, error);
            camera_id = id;
          }
        }
        if (!camera) {
          check(model.ncam == 0, "Available perspective camera failed creation");
          std::cout << "Camera inapplicable: unchanged fixture has no fixed camera\n";
        }
        romujoco::LidarConfig lidar_config;
        lidar_config.num_rays = 16;
        lidar_config.range_min = 0;
        std::unique_ptr<romujoco::Lidar> lidar;
        for (int id = 0; id < model.nsite && !lidar; ++id) {
          const auto* name = mj_id2name(&model, mjOBJ_SITE, id);
          if (name) {
            lidar = romujoco::Lidar::create(model, name, lidar_config, error);
          }
        }
        if (!lidar) {
          for (int id = 0; id < model.nsite; ++id) {
            check(!mj_id2name(&model, mjOBJ_SITE, id), "Named site failed LiDAR creation");
          }
          std::cout << "LiDAR inapplicable: unchanged fixture has no named site\n";
        }
        std::vector<unsigned char> rgb(3 * 64 * 64);
        std::vector<float> depth(64 * 64);
        std::vector<int> pixels(64 * 64), ids(16);
        std::vector<mjtNum> ranges(16);
        std::array<romujoco::viewer::CameraFrame, 1> camera_frame{
            {{camera_id, rgb, depth, pixels, {}}}};
        romujoco::LidarFrameInfo lidar_info{};
        romujoco::Stepper stepper;
        stepper.set_paced(false);
        for (int boundary = 0; boundary < 24; ++boundary) {
          const auto change = romujoco_test::sync(*native);
          check(!change.model_properties_changed, "No model edit in deterministic fixture run");
          if (change.ok) {
            simulation->forward();
          }
          if (boundary == 12) {
            simulation->reset();
            stepper.resync(*simulation);
            if (web) {
              check(web->refresh_model(error), error.c_str());
            }
          }
          if (model.nbody > 1) {
            check(simulation->data().xfrc_applied[6] == 0, "Native clears old applied wrench");
            simulation->data().xfrc_applied[6] = .01;
          }
          check(stepper.step_due(*simulation) &&
                    stepper.advance(*simulation) == romujoco::Stepper::Status::kOk,
                "One authoritative Stepper advance per boundary");
          ++steps;
          simulation->forward();
          if (camera) {
            check(camera->capture(simulation->data(), camera_frame) &&
                      camera_frame[0].info.time == simulation->time(),
                  "Combined Camera freshness");
            ++captures;
          }
          if (lidar) {
            check(lidar->scan(simulation->data(), ranges, lidar_info, ids) &&
                      lidar_info.time == simulation->time(),
                  "Combined LiDAR freshness");
            for (int ray = 0; ray < 16; ++ray) {
              mjtNum direction[3];
              mju_mulMatVec3(direction, lidar_info.world_from_sensor.data(),
                             lidar->directions().data() + 3 * ray);
              int id = -1;
              auto distance =
                  mj_ray(&model, &simulation->data(), lidar_info.world_position.data(), direction,
                         lidar_config.geom_group.data(), true, -1, &id, nullptr);
              if (!std::isfinite(distance) || distance < 0 || distance > lidar_config.range_max) {
                distance = -1;
                id = -1;
              }
              check(distance == ranges[ray] && id == ids[ray], "Combined scan matches native ray");
            }
            ++scans;
          }
          if (web) {
            web->publish();
            ++publications;
          }
        }
        if (web) {
          web->stop();
        }
        // Writer-owned Camera contexts, Web network thread and scan workspace
        // all disappear before the UI returns and the global timer is restored.
      } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        failed.store(true);
      }
      native->request_close();
    });
    try {
      native->render_loop();
    } catch (...) {
      ui_done.store(true);
      native->request_close();
      writer.join();
      throw;
    }
    ui_done.store(true);
    writer.join();
    native.reset();
    check(!failed.load() && steps == 24 && mjcb_time == original_timer,
          "Combined teardown and global callback restoration");
    independent->step();
    simulation->step();
    std::cout << "Combined PASS steps=" << steps << " camera=" << captures << " lidar=" << scans
              << " web=" << publications << '\n';
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
