#include <romujoco/lidar.hpp>
#include <romujoco/simulation.hpp>

#include <array>
#include <climits>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void check(bool condition, const char* message) {
  if (!condition)
    throw std::runtime_error(message);
}
void near(mjtNum actual, mjtNum expected) {
  check(std::abs(actual - expected) < 1e-10, "unexpected numeric value");
}
std::unique_ptr<romujoco::Simulation> scene(const char* xml) {
  char diagnostic[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(xml, nullptr, diagnostic, sizeof(diagnostic)), mj_deleteSpec);
  check(bool(spec), diagnostic);
  romujoco::mjModelPtr model(mj_compile(spec.get(), nullptr));
  check(bool(model), mjs_getError(spec.get()));
  std::string error;
  auto result = romujoco::Simulation::from_model(model, error);
  check(bool(result), error.c_str());
  return result;
}
}  // namespace

int main() {
  try {
    auto sim = scene(R"(<mujoco><worldbody>
      <site name="lidar"/>
      <geom name="east" pos="3 0 0" size=".5"/>
      <geom name="west" pos="-4 0 0" size=".5"/>
      <body name="carrier" mocap="true" pos="1 2 3" quat="1 0 1 0"><site name="tilted"/></body>
      <geom name="below" pos="1 2 0" size=".5"/>
    </worldbody></mujoco>)");
    romujoco::LidarConfig config;
    config.angle_min = 0;
    config.angle_max = 2 * std::acos(-1.0);
    config.num_samples = 4;
    std::string error = "stale";
    auto lidar = romujoco::Lidar::create(sim->model(), "lidar", config, error);
    check(lidar && error.empty() && lidar->num_rays() == 4, "factory");
    auto directions = lidar->directions();
    check(directions.size() == 12, "flattened directions");
    for (std::size_t i = 0; i < 4; ++i) {
      near(directions[3 * i], std::cos(i * std::acos(-1.0) / 2));
      near(directions[3 * i + 1], std::sin(i * std::acos(-1.0) / 2));
      near(directions[3 * i + 2], 0);
    }
    near(directions[9], 0);
    near(directions[10], -1);  // Right endpoint is not sampled.
    std::array<mjtNum, 4> ranges{};
    std::array<int, 4> ids{99, 99, 99, 99};
    romujoco::LidarFrameInfo info{};
    check(lidar->scan(sim->data(), ranges, info, ids), "scan");
    near(ranges[0], 2.5);
    near(ranges[1], -1);
    near(ranges[2], 3.5);
    near(ranges[3], -1);
    check(ids[0] == 0 && ids[1] == -1 && ids[2] == 1 && ids[3] == -1, "hit/miss ids");
    near(info.time, 0);
    near(info.world_position[0], 0);
    near(info.world_from_sensor[0], 1);
    const auto saved_ranges = ranges;
    const auto saved_ids = ids;
    const auto saved_info = info;
    const auto unchanged = [&] {
      check(ranges == saved_ranges && ids == saved_ids && info.time == saved_info.time &&
                info.world_position == saved_info.world_position &&
                info.world_from_sensor == saved_info.world_from_sensor,
            "partial output write");
    };
    check(!lidar->scan(sim->data(), {ranges.data(), 3}, info, ids), "bad range size");
    unchanged();
    check(!lidar->scan(sim->data(), ranges, info, {ids.data(), 3}), "bad ID size");
    unchanged();
    sim->data().site_xpos[0] = std::numeric_limits<mjtNum>::quiet_NaN();
    check(!lidar->scan(sim->data(), ranges, info, ids), "NaN pose");
    unchanged();
    sim->forward();
    sim->data().site_xmat[0] = std::numeric_limits<mjtNum>::infinity();
    check(!lidar->scan(sim->data(), ranges, info, ids), "infinite matrix");
    unchanged();
    sim->forward();
    sim->data().time = std::numeric_limits<mjtNum>::quiet_NaN();
    check(!lidar->scan(sim->data(), ranges, info, ids), "NaN time");
    unchanged();
    sim->data().time = 0;
    check(lidar->scan(sim->data(), ranges, info), "optional ids");
    check(lidar->directions().data() == directions.data(), "stable directions");
    // A tilted/translating Site maps local +X to world -Z.
    config.num_samples = 1;
    config.angle_min = 0;
    config.angle_max = .5;
    auto tilted = romujoco::Lidar::create(sim->model(), "tilted", config, error);
    check(bool(tilted), "tilted factory");
    std::array<mjtNum, 1> distance{};
    check(tilted->scan(sim->data(), distance, info), "tilted scan");
    near(distance[0], 2.5);
    near(info.world_position[0], 1);
    near(info.world_position[1], 2);
    near(info.world_position[2], 3);
    near(info.world_from_sensor[6], -1);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> independent(mj_makeData(&sim->model()),
                                                                  mj_deleteData);
    check(bool(independent), "independent data");
    independent->mocap_pos[2] = 4;
    independent->time = 1.25;
    mj_forward(&sim->model(), independent.get());
    check(tilted->scan(*independent, distance, info), "independent scan");
    near(distance[0], 3.5);
    near(info.time, 1.25);
    near(info.world_position[2], 4);
    near(info.world_position[2] + info.world_from_sensor[6] * distance[0],
         .5);  // Actual world hit.
    // No hidden forward: authoritative Site pose remains unchanged until caller forward.
    sim->data().mocap_pos[2] = 4;
    check(tilted->scan(sim->data(), distance, info), "stale pose scan");
    near(distance[0], 2.5);
    sim->forward();
    check(tilted->scan(sim->data(), distance, info), "fresh pose scan");
    near(distance[0], 3.5);
    config.num_samples = 3;
    config.angle_min = -.3;
    config.angle_max = .6;
    auto fan = romujoco::Lidar::create(sim->model(), "lidar", config, error);
    check(bool(fan), "fan");
    near(fan->directions()[0], std::cos(-.3));
    near(fan->directions()[7], std::sin(.3));
    const auto valid = config;
    const auto reject = [&](const romujoco::LidarConfig& candidate) {
      error = "stale";
      check(!romujoco::Lidar::create(sim->model(), "lidar", candidate, error) && !error.empty() &&
                error != "stale",
            "invalid config accepted");
    };
    config.num_samples = 0;
    reject(config);
    config = valid;
    config.num_samples = static_cast<std::size_t>(INT_MAX / 3) + 1;
    reject(config);
    config = valid;
    config.num_samples = std::numeric_limits<std::size_t>::max();
    reject(config);
    config = valid;
    config.angle_max = config.angle_min;
    reject(config);
    config = valid;
    config.angle_max = 100;
    reject(config);
    config = valid;
    config.angle_min = -std::numeric_limits<mjtNum>::max();
    config.angle_max = std::numeric_limits<mjtNum>::max();
    reject(config);
    config = valid;
    config.angle_min = std::numeric_limits<mjtNum>::quiet_NaN();
    reject(config);
    config = valid;
    config.range_min = -.1;
    reject(config);
    config = valid;
    config.range_min = config.range_max + 1;
    reject(config);
    config = valid;
    config.range_max = 0;
    reject(config);
    config = valid;
    config.range_max = std::numeric_limits<mjtNum>::infinity();
    reject(config);
    config = valid;
    config.range_max = 2 * mjMAXVAL;
    reject(config);
    config = valid;
    config.geom_group[5] = 2;
    reject(config);
    config = valid;
    config.body_exclude = -2;
    reject(config);
    config = valid;
    config.body_exclude = sim->model().nbody;
    reject(config);
    for (auto name :
         {std::string_view{}, std::string_view("missing"), std::string_view("lidar\0bad", 9)}) {
      check(!romujoco::Lidar::create(sim->model(), name, valid, error) && !error.empty(),
            "bad Site accepted");
    }
    std::cout << "LiDAR factory/half-open/fan/single/tilted/independent/freshness/no-write PASS; "
                 "native max stack="
              << independent->maxuse_stack << '\n';
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
