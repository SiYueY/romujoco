#include <romujoco/lidar.hpp>
#include <romujoco/simulation.hpp>
#include "../example/unitree_g1/controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
}  // namespace
int main(int argc, char** argv) {
  if (argc != 4) {
    return 1;
  }
  try {
    const bool bcr = std::string_view(argv[3]) == "bcr";
    std::string error;
    auto sim = romujoco::Simulation::load(argv[1], error);
    check(bool(sim), error.c_str());
    if (!bcr) {
      check(sim->reset("stand"), "G1 stand");
    }
    const int site = mj_name2id(&sim->model(), mjOBJ_SITE, argv[2]);
    check(site >= 0, "site");
    romujoco::LidarConfig config;
    config.angle_min = 0;
    config.angle_max = 2 * std::acos(-1.0);
    config.range_min = 0;
    config.body_exclude = sim->model().site_bodyid[site];
    auto lidar = romujoco::Lidar::create(sim->model(), argv[2], config, error);
    check(bool(lidar), error.c_str());
    std::vector<mjtNum> ranges(360);
    std::vector<int> ids(360);
    romujoco::LidarFrameInfo info{};
    mjtNum max_sensor_error = 0, max_ray_error = 0;
    int self_hits = 0;
    for (const auto yaw : {0., .35, -1.2}) {
      sim->data().qpos[3] = std::cos(yaw / 2);
      sim->data().qpos[4] = sim->data().qpos[5] = 0;
      sim->data().qpos[6] = std::sin(yaw / 2);
      sim->forward();
      check(lidar->scan(sim->data(), ranges, info, ids), "robot scan");
      for (int i = 0; i < 360; ++i) {
        mjtNum world[3];
        mju_mulMatVec3(world, info.world_from_sensor.data(), lidar->directions().data() + 3 * i);
        int id = -1;
        auto raw = mj_ray(&sim->model(), &sim->data(), info.world_position.data(), world,
                          config.geom_group.data(), true, config.body_exclude, &id, nullptr);
        if (raw < config.range_min || raw > config.range_max || !std::isfinite(raw)) {
          raw = -1;
          id = -1;
        }
        check(ids[i] == id, "native ray id mismatch");
        max_ray_error = std::max(max_ray_error, std::abs(ranges[i] - raw));
        if (ids[i] >= 0 && sim->model().geom_bodyid[ids[i]] > 0) {
          ++self_hits;
        }
        if (bcr) {
          char name[64];
          std::snprintf(name, sizeof(name), "two_d_lidar-%03d", i);
          const int sensor = mj_name2id(&sim->model(), mjOBJ_SENSOR, name);
          check(sensor >= 0, "native rangefinder");
          auto native = sim->data().sensordata[sim->model().sensor_adr[sensor]];
          if (native > config.range_max || native < 0) {
            native = -1;
          }
          max_sensor_error = std::max(max_sensor_error, std::abs(ranges[i] - native));
        }
      }
    }
    check(max_ray_error < 1e-10 && (!bcr || max_sensor_error < 1e-5), "native range comparison");
    if (bcr) {
      config.geom_group.fill(0);
      config.geom_group[0] = 1;
      auto environment = romujoco::Lidar::create(sim->model(), argv[2], config, error);
      check(environment && environment->scan(sim->data(), ranges, info, ids), "group0 scan");
      for (auto id : ids) {
        check(id < 0 || sim->model().geom_bodyid[id] == 0, "group0 robot hit");
      }
      check(self_hits > 0, "expected all-group self hits");
    }
    using Clock = std::chrono::steady_clock;
    const auto begin = Clock::now();
    for (int i = 0; i < 10; ++i) {
      check(lidar->scan(sim->data(), ranges, info, ids), "benchmark scan");
    }
    const auto scan_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - begin).count() / 10;
    std::unique_ptr<example::G1Controller> controller;
    if (!bcr) {
      controller = std::make_unique<example::G1Controller>(*sim);
    }
    const auto reset = [&] {
      if (bcr) {
        sim->reset();
      } else {
        check(sim->reset("stand"), "stand reset");
      }
      if (controller) {
        controller->reset();
      }
    };
    reset();
    const auto physics_start = Clock::now();
    for (int i = 0; i < 100; ++i) {
      if (controller) {
        check(controller->update(), "controller");
      }
      sim->step();
    }
    const auto physics_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - physics_start).count();
    reset();
    const auto combined_start = Clock::now();
    for (int i = 0; i < 100; ++i) {
      if (controller) {
        check(controller->update(), "controller+scan");
      }
      sim->step();
      if (i % 10 == 0) {
        sim->forward();
        check(lidar->scan(sim->data(), ranges, info), "physics+scan");
      }
    }
    const auto combined_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - combined_start).count();
    std::cout << (bcr ? "BCR" : "G1") << " rays=360 poses=3 raw_error=" << max_ray_error
              << " sensor_error=" << max_sensor_error << " all_group_self_hits=" << self_hits
              << " scan_ms=" << scan_ms << " physics100_ms=" << physics_ms
              << " physics100_scan10_ms=" << combined_ms
              << " max_native_stack=" << sim->data().maxuse_stack << '\n';
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
