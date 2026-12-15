#include <romujoco/lidar.hpp>
#include <romujoco/simulation.hpp>

#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <new>
#include <stdexcept>

namespace {
bool track_allocations = false;
std::size_t allocations = 0;
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
void near(mjtNum a, mjtNum b) {
  check(std::abs(a - b) < 1e-10, "wrong distance");
}
}  // namespace
void* operator new(std::size_t size) {
  if (track_allocations) {
    ++allocations;
  }
  if (auto* value = std::malloc(size ? size : 1)) {
    return value;
  }
  throw std::bad_alloc();
}
void operator delete(void* value) noexcept {
  std::free(value);
}
void operator delete(void* value, std::size_t) noexcept {
  std::free(value);
}

int main() {
  try {
    char diagnostic[2048]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXMLString(R"(<mujoco><worldbody>
      <body name="sensor" mocap="true"><site name="lidar"/><site name="rf" zaxis="1 0 0"/></body>
      <geom name="near" pos="1 0 0" size=".5" group="0"/>
      <geom name="far" pos="3 0 0" size=".5" group="1"/>
      <body name="robot"><joint type="slide"/><geom name="robot_geom" pos="4 0 0" size=".5" group="2"/>
        <body name="child"><geom name="child_geom" pos="5 0 0" size=".5" group="2"/></body>
      </body>
      <geom name="invisible" pos=".25 0 0" size=".1" rgba="1 1 1 0" group="3"/>
    </worldbody><sensor><rangefinder name="native" site="rf"/></sensor></mujoco>)",
                          nullptr, diagnostic, sizeof(diagnostic)),
        mj_deleteSpec);
    check(bool(spec), diagnostic);
    romujoco::mjModelPtr model(mj_compile(spec.get(), nullptr));
    check(bool(model), mjs_getError(spec.get()));
    std::string error;
    auto sim = romujoco::Simulation::from_model(model, error);
    check(bool(sim), error.c_str());
    romujoco::LidarConfig config;
    config.angle_min = 0;
    config.angle_max = .1;
    config.num_rays = 1;
    std::array<mjtNum, 1> ranges{};
    std::array<int, 1> ids{};
    romujoco::LidarFrameInfo info{};
    const auto scan = [&] {
      auto lidar = romujoco::Lidar::create(sim->model(), "lidar", config, error);
      check(bool(lidar), error.c_str());
      ids[0] = 999;
      check(lidar->scan(sim->data(), ranges, info, ids), "scan");
    };
    scan();
    near(ranges[0], .5);
    check(ids[0] == 0, "invisible geom was hit");
    near(ranges[0], sim->data().sensordata[0]);
    config.range_min = .5;
    config.range_max = .5;
    scan();
    near(ranges[0], .5);  // Both endpoints closed.
    config.range_min = .500000001;
    config.range_max = 30;
    scan();
    near(ranges[0], -1);
    check(ids[0] == -1, "near id");
    // No second hit through a near-clipped obstruction.
    config.range_min = 0;
    config.range_max = .499999999;
    scan();
    near(ranges[0], -1);
    check(ids[0] == -1, "far id");
    config.range_max = 30;
    config.geom_group[0] = 0;
    scan();
    near(ranges[0], 2.5);
    check(ids[0] == 1, "group filter");
    config.include_static = false;
    scan();
    near(ranges[0], 3.5);
    config.body_exclude = mj_name2id(&sim->model(), mjOBJ_BODY, "robot");
    scan();
    near(ranges[0], 4.5);
    check(ids[0] == mj_name2id(&sim->model(), mjOBJ_GEOM, "child_geom"),
          "body exclusion incorrectly excluded subtree");
    config.geom_group.fill(0);
    scan();
    near(ranges[0], -1);
    check(ids[0] == -1, "all groups disabled");
    config = romujoco::LidarConfig{};
    config.num_rays = 360;
    auto lidar = romujoco::Lidar::create(sim->model(), "lidar", config, error);
    check(bool(lidar), error.c_str());
    std::array<mjtNum, 360> many_ranges{};
    std::array<int, 360> many_ids{};
    check(lidar->scan(sim->data(), many_ranges, info, many_ids), "warm scan");
    allocations = 0;
    track_allocations = true;
    bool success = true;
    for (int i = 0; i < 100; ++i) {
      success = lidar->scan(sim->data(), many_ranges, info, many_ids) && success;
    }
    track_allocations = false;
    check(success && allocations == 0, "SDK scan heap allocation");
    check(sim->data().pstack == 0, "native scratch not released");
    std::cout << "Closed range/occlusion/group/static/visibility/direct-body/native "
                 "rangefinder/no-allocation PASS; max native stack="
              << sim->data().maxuse_stack << " bytes SDK allocations=" << allocations << '\n';
  } catch (const std::exception& exception) {
    track_allocations = false;
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
