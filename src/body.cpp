#include <romujoco/body.hpp>

namespace romujoco {

Body::Body(const mjModel& model, const mjData& data, int id) noexcept
    : bound_data_(&data), id_(id) {
  if (!(id >= 0 && id < model.nbody)) {
    std::abort();
  }
  mocap_id_ = model.body_mocapid[id];
}

}  // namespace romujoco
