#include <romujoco/camera.hpp>

namespace romujoco {

Camera::Camera(const mjModel& model, const mjData& data, int id) noexcept
    : bound_data_(&data), id_(id) {
  if (!(id >= 0 && id < model.ncam)) {
    std::abort();
  }
}

}  // namespace romujoco
