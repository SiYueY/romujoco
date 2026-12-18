#include <romujoco/lidar.hpp>
#include <romujoco/simulation.hpp>

#include <array>
#include <cmath>
#include <iostream>
#include <vector>

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "Usage: lidar MODEL SITE\n";
    return 1;
  }
  std::string error;
  auto sim = romujoco::Simulation::load(argv[1], error);
  if (!sim) {
    std::cerr << error << '\n';
    return 1;
  }
  romujoco::LidarConfig config;
  config.geom_group.fill(0);
  config.geom_group[0] = 1;  // Environment only for fixed BCR.
  auto lidar = romujoco::Lidar::create(sim->model(), argv[2], config, error);
  if (!lidar) {
    std::cerr << error << '\n';
    return 1;
  }
  std::vector<mjtNum> ranges(lidar->num_rays());
  std::vector<int> ids(lidar->num_rays());
  romujoco::LidarFrameInfo info{};
  sim->forward();
  if (!lidar->scan(sim->data(), ranges, info, ids)) {
    return 1;
  }
  int hits = 0;
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    if (ranges[i] < 0) {
      continue;
    }
    if (++hits != 1) {
      continue;
    }
    std::array<mjtNum, 3> local{}, world{};
    for (int axis = 0; axis < 3; ++axis) {
      local[axis] = ranges[i] * lidar->directions()[3 * i + axis];
    }
    mju_mulMatVec3(world.data(), info.world_from_sensor.data(), local.data());
    for (int axis = 0; axis < 3; ++axis) {
      world[axis] += info.world_position[axis];
    }
    std::cout << "first hit geom=" << ids[i] << " world=" << world[0] << ',' << world[1] << ','
              << world[2] << '\n';
  }
  std::cout << "rays=" << ranges.size() << " hits=" << hits << " time=" << info.time
            << " last_azimuth="
            << config.angle_min +
                   (ranges.size() - 1) * (config.angle_max - config.angle_min) / ranges.size()
            << '\n';
  // Complete native integration-state handoff at the same writer boundary.
  // The consumer owns this independent data and must call forward after restore.
  std::unique_ptr<mjData, decltype(&mj_deleteData)> consumer(mj_makeData(&sim->model()),
                                                             mj_deleteData);
  if (!consumer) {
    return 1;
  }
  std::vector<mjtNum> state(mj_stateSize(&sim->model(), mjSTATE_INTEGRATION));
  mj_getState(&sim->model(), &sim->data(), state.data(), mjSTATE_INTEGRATION);
  mj_setState(&sim->model(), consumer.get(), state.data(), mjSTATE_INTEGRATION);
  mj_forward(&sim->model(), consumer.get());
  std::vector<mjtNum> independent(ranges.size());
  romujoco::LidarFrameInfo mirrored{};
  if (!lidar->scan(*consumer, independent, mirrored) || mirrored.time != info.time) {
    return 1;
  }
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    if (std::abs(ranges[i] - independent[i]) > 1e-10) {
      return 1;
    }
  }
  // Predefined Site/Camera rangefinders remain native sensors, with their native
  // direction, clipping and object-exclusion rules; no second sensor wrapper.
  for (int i = 0; i < sim->model().nsensor; ++i) {
    if (sim->model().sensor_type[i] == mjSENS_RANGEFINDER) {
      std::cout << "native rangefinder object_type=" << sim->model().sensor_objtype[i]
                << " first_value=" << sim->data().sensordata[sim->model().sensor_adr[i]] << '\n';
      break;
    }
  }
  std::cout << "independent data mirror PASS\n";
}
