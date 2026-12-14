#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace romujoco::detail {

// Bind-time validation only; the compiled topology must remain stable.
inline void checked_span(mjtSize address, mjtSize count, mjtSize capacity, std::size_t& total,
                         const char* field, int id, std::size_t index,
                         bool allow_empty_sentinel = false) {
  const bool sentinel = allow_empty_sentinel && count == 0 && address == -1;
  if (capacity < 0 || count < 0 ||
      (!sentinel && (address < 0 || address > capacity || count > capacity - address)) ||
      static_cast<std::uint64_t>(count) > std::numeric_limits<std::size_t>::max() - total) {
    throw std::invalid_argument(std::string("Invalid ") + field + " span at selection index " +
                                std::to_string(index) + " (id " + std::to_string(id) + ")");
  }
  total += static_cast<std::size_t>(count);
}

template <auto accessor, class Resource>
bool read_group(const std::vector<Resource>& resources, const mjData* bound, const mjData& data,
                std::size_t count, std::span<mjtNum> output) noexcept {
  if (bound != &data || output.size() != count) {
    return false;
  }
  std::size_t offset = 0;
  for (const auto& resource : resources) {
    const auto block = (resource.*accessor)(data);
    if (!block.empty()) {
      std::copy(block.begin(), block.end(), output.data() + offset);
    }
    offset += block.size();
  }
  return true;
}

}  // namespace romujoco::detail
