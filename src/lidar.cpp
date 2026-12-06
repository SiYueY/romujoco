#include <romujoco/lidar.hpp>

#include <algorithm>
#include <climits>
#include <cmath>
#include <limits>
#include <string>

namespace romujoco {

std::unique_ptr<Lidar> Lidar::create(const mjModel& model, std::string_view site_name,
                                     const LidarConfig& config, std::string& error) {
  error.clear();
  if (site_name.empty() || site_name.find('\0') != std::string_view::npos) {
    error = "LiDAR requires a nonempty Site name without NUL bytes";
    return nullptr;
  }
  const auto span = config.angle_max - config.angle_min;
  constexpr mjtNum kTwoPi = 6.2831853071795864769;
  if (!std::isfinite(config.angle_min) || !std::isfinite(config.angle_max) ||
      !std::isfinite(span) || span <= 0 ||
      span > kTwoPi * (1 + 32 * std::numeric_limits<mjtNum>::epsilon())) {
    error = "LiDAR angles must define a finite positive span no greater than 2*pi";
    return nullptr;
  }
  if (!config.num_samples || config.num_samples > static_cast<std::size_t>(INT_MAX / 3) ||
      config.num_samples > std::numeric_limits<std::size_t>::max() / (3 * sizeof(mjtNum))) {
    error = "LiDAR sample count exceeds native index or workspace bounds";
    return nullptr;
  }
  if (!std::isfinite(config.range_min) || !std::isfinite(config.range_max) ||
      config.range_min < 0 || config.range_max <= 0 || config.range_min > config.range_max ||
      config.range_max > mjMAXVAL) {
    error = "LiDAR range must satisfy finite 0 <= min <= max <= mjMAXVAL and max > 0";
    return nullptr;
  }
  if (config.body_exclude < -1 || config.body_exclude >= model.nbody) {
    error = "LiDAR body_exclude must be -1 or a valid body id";
    return nullptr;
  }
  for (const auto value : config.geom_group) {
    if (value > 1) {
      error = "LiDAR geom_group values must be 0 or 1";
      return nullptr;
    }
  }
  const std::string name(site_name);
  const int site_id = mj_name2id(&model, mjOBJ_SITE, name.c_str());
  if (site_id < 0) {
    error = "LiDAR Site not found: " + name;
    return nullptr;
  }
  auto lidar = std::unique_ptr<Lidar>(new Lidar);
  lidar->model_ = &model;
  lidar->site_id_ = site_id;
  lidar->config_ = config;
  lidar->directions_.resize(3 * config.num_samples);
  lidar->world_directions_.resize(3 * config.num_samples);
  lidar->geom_ids_.resize(config.num_samples);
  const auto increment = span / static_cast<mjtNum>(config.num_samples);
  for (std::size_t i = 0; i < config.num_samples; ++i) {
    const auto angle = config.angle_min + static_cast<mjtNum>(i) * increment;
    lidar->directions_[3 * i] = std::cos(angle);
    lidar->directions_[3 * i + 1] = std::sin(angle);
    lidar->directions_[3 * i + 2] = 0;
  }
  return lidar;
}

Lidar::~Lidar() = default;
std::size_t Lidar::num_rays() const noexcept {
  return config_.num_samples;
}
ArrayView<const mjtNum> Lidar::directions() const noexcept {
  return directions_;
}

bool Lidar::scan(mjData& data, ArrayView<mjtNum> ranges, LidarFrameInfo& info,
                 ArrayView<int> geom_ids) {
  const auto count = num_rays();
  if (ranges.size() != count || !ranges.data() ||
      (!geom_ids.empty() && (geom_ids.size() != count || !geom_ids.data()))) {
    return false;
  }
  LidarFrameInfo snapshot{};
  snapshot.time = data.time;
  if (!std::isfinite(snapshot.time)) {
    return false;
  }
  std::copy_n(data.site_xpos + 3 * site_id_, 3, snapshot.world_position.begin());
  std::copy_n(data.site_xmat + 9 * site_id_, 9, snapshot.world_from_sensor.begin());
  for (const auto value : snapshot.world_position) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  for (const auto value : snapshot.world_from_sensor) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  for (std::size_t i = 0; i < count; ++i) {
    mju_mulMatVec3(world_directions_.data() + 3 * i, snapshot.world_from_sensor.data(),
                   directions_.data() + 3 * i);
    for (int axis = 0; axis < 3; ++axis) {
      if (!std::isfinite(world_directions_[3 * i + axis])) {
        return false;
      }
    }
  }
  // Explicitly initialize IDs: native misses need not overwrite every ID.
  std::fill(geom_ids_.begin(), geom_ids_.end(), -1);
  mj_multiRay(model_, &data, snapshot.world_position.data(), world_directions_.data(),
              config_.geom_group.data(), config_.include_static, config_.body_exclude,
              geom_ids_.data(), ranges.data(), nullptr, static_cast<int>(count), config_.range_max);
  for (std::size_t i = 0; i < count; ++i) {
    if (!std::isfinite(ranges[i]) || ranges[i] < config_.range_min ||
        ranges[i] > config_.range_max || ranges[i] < 0) {
      ranges[i] = -1;
      geom_ids_[i] = -1;
    }
    if (!geom_ids.empty()) {
      geom_ids[i] = geom_ids_[i];
    }
  }
  info = snapshot;
  return true;
}

}  // namespace romujoco
