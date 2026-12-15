#include <romujoco/site.hpp>

namespace romujoco {

Site::Site(const mjModel& model, const mjData& data, int id) noexcept
    : bound_data_(&data), id_(id) {
  if (!(id >= 0 && id < model.nsite)) {
    std::abort();
  }
}

}  // namespace romujoco
