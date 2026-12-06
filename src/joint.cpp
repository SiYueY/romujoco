#include <romujoco/joint.hpp>

#include <algorithm>
#include <limits>

namespace romujoco {
namespace {
template <auto accessor>
bool gather(ArrayView<const Joint> joints, const mjData& data, ArrayView<mjtNum> output) {
  std::size_t size = 0;
  for (const auto& joint : joints) {
    const auto count = (joint.*accessor)(data).size();
    if (count > std::numeric_limits<std::size_t>::max() - size) {
      return false;
    }
    size += count;
  }
  if (size != output.size()) {
    return false;
  }
  std::size_t offset = 0;
  for (const auto& joint : joints) {
    const auto block = (joint.*accessor)(data);
    if (!block.empty()) {
      std::copy(block.begin(), block.end(), output.data() + offset);
    }
    offset += block.size();
  }
  return true;
}
}  // namespace

bool gather_qpos(ArrayView<const Joint> joints, const mjData& data, ArrayView<mjtNum> output) {
  return gather<static_cast<ArrayView<const mjtNum> (Joint::*)(const mjData&) const noexcept>(
      &Joint::qpos)>(joints, data, output);
}
bool gather_qvel(ArrayView<const Joint> joints, const mjData& data, ArrayView<mjtNum> output) {
  return gather<static_cast<ArrayView<const mjtNum> (Joint::*)(const mjData&) const noexcept>(
      &Joint::qvel)>(joints, data, output);
}
}  // namespace romujoco
