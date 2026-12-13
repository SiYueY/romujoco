#pragma once

#include <mujoco/mujoco.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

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

}  // namespace romujoco::detail
