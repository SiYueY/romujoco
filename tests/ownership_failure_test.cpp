#include <romujoco/simulation.hpp>

#include <cstdlib>
#include <new>

namespace {
bool fail_next_allocation = false;
}

// Deterministic standard allocation failure, without replacing native physics.
void* operator new(std::size_t size) {
  if (fail_next_allocation) {
    fail_next_allocation = false;
    throw std::bad_alloc();
  }
  if (void* memory = std::malloc(size ? size : 1)) {
    return memory;
  }
  throw std::bad_alloc();
}
void operator delete(void* memory) noexcept {
  std::free(memory);
}
void operator delete(void* memory, std::size_t) noexcept {
  std::free(memory);
}

int main() {
  char diagnostic[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString("<mujoco/>", nullptr, diagnostic, sizeof(diagnostic)), mj_deleteSpec);
  if (!spec) {
    return 1;
  }
  romujoco::mjModelPtr model(mj_compile(spec.get(), nullptr));
  if (!model) {
    return 1;
  }
  auto* original = model.get();
  std::string error;
  fail_next_allocation = true;
  try {
    auto simulation = romujoco::Simulation::from_model(model, error);
    return 1;
  } catch (const std::bad_alloc&) {
    if (model.get() != original) {
      return 1;
    }
  }
  auto simulation = romujoco::Simulation::from_model(model, error);
  return simulation && !model && error.empty() ? 0 : 1;
}
