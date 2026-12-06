#include <romujoco/actuator.hpp>

#include <algorithm>
#include <limits>

namespace romujoco {
bool scatter_ctrl(ArrayView<const Actuator> actuators, ArrayView<const mjtNum> input,
                  mjData& data) {
  std::size_t size = 0;
  for (std::size_t i = 0; i < actuators.size(); ++i) {
    const auto block = actuators[i].ctrl(data);
    if (block.size() > std::numeric_limits<std::size_t>::max() - size) {
      return false;
    }
    size += block.size();
    if (block.empty()) {
      continue;
    }
    for (std::size_t j = 0; j < i; ++j) {
      const auto previous = actuators[j].ctrl(data);
      if (!previous.empty() && previous.data() == block.data()) {
        return false;
      }
    }
  }
  if (size != input.size()) {
    return false;
  }
  std::size_t offset = 0;
  for (const auto& actuator : actuators) {
    const auto block = actuator.ctrl(data);
    if (!block.empty()) {
      std::copy_n(input.data() + offset, block.size(), block.data());
    }
    offset += block.size();
  }
  return true;
}
}  // namespace romujoco
