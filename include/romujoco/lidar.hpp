#pragma once

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>
#include <romujoco/view.hpp>

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace romujoco {

struct LidarConfig {
  mjtNum angle_min = -3.141592653589793;
  mjtNum angle_max = 3.141592653589793;
  std::size_t num_samples = 360;
  mjtNum range_min = 0.05;
  mjtNum range_max = 30;
  std::array<mjtByte, mjNGROUP> geom_group{1, 1, 1, 1, 1, 1};
  bool include_static = true;
  int body_exclude = -1;
};

struct LidarFrameInfo {
  mjtNum time;
  std::array<mjtNum, 3> world_position;
  std::array<mjtNum, 9> world_from_sensor;
};

// Borrows an immutable compiled model. Destroy before owner/model replacement.
// Each scan exclusively borrows correctly paired mjData and this workspace.
class Lidar {
 public:
  [[nodiscard]] ROMUJOCO_PUBLIC static std::unique_ptr<Lidar> create(const mjModel& model,
                                                                     std::string_view site_name,
                                                                     const LidarConfig& config,
                                                                     std::string& error);
  ROMUJOCO_PUBLIC ~Lidar();
  Lidar(const Lidar&) = delete;
  Lidar& operator=(const Lidar&) = delete;
  Lidar(Lidar&&) = delete;
  Lidar& operator=(Lidar&&) = delete;

  ROMUJOCO_PUBLIC std::size_t num_rays() const noexcept;
  // Stable flattened local XY unit directions, half-open azimuth interval.
  ROMUJOCO_PUBLIC ArrayView<const mjtNum> directions() const noexcept;
  // Caller forwards fresh poses; no implicit forward/step. Buffers must not
  // alias native state, internal directions or one another. Dimensions/finite
  // pose/time failures return false before writing caller buffers or info.
  ROMUJOCO_PUBLIC bool scan(mjData& data, ArrayView<mjtNum> ranges, LidarFrameInfo& info,
                            ArrayView<int> geom_ids = {});

 private:
  Lidar() = default;
  const mjModel* model_ = nullptr;
  int site_id_ = -1;
  LidarConfig config_;
  std::vector<mjtNum> directions_;
  std::vector<mjtNum> world_directions_;
  std::vector<int> geom_ids_;
};

}  // namespace romujoco
