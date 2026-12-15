#include <GLFW/glfw3.h>
#include <romujoco/viewer/simulate_viewer.hpp>

#include <cstdlib>
#include <iostream>
#include <new>
#include <stdexcept>

namespace {
int allocations_until_failure = -1;
bool glfw_initialized_at_failure = false;
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
mjtNum sentinel_timer() {
  return 123;
}
}  // namespace

void* operator new(std::size_t size) {
  if (allocations_until_failure > 0 && --allocations_until_failure == 0) {
    allocations_until_failure = -1;
    glfwGetError(nullptr);
    glfwGetTime();
    glfw_initialized_at_failure = glfwGetError(nullptr) == GLFW_NO_ERROR;
    throw std::bad_alloc();
  }
  if (auto* pointer = std::malloc(size ? size : 1)) {
    return pointer;
  }
  throw std::bad_alloc();
}
void operator delete(void* pointer) noexcept {
  std::free(pointer);
}
void operator delete(void* pointer, std::size_t) noexcept {
  std::free(pointer);
}
void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
  try {
    return ::operator new(size);
  } catch (...) {
    return nullptr;
  }
}
void operator delete(void* pointer, const std::nothrow_t&) noexcept {
  std::free(pointer);
}
void* operator new[](std::size_t size) {
  return ::operator new(size);
}
void* operator new[](std::size_t size, const std::nothrow_t& tag) noexcept {
  return ::operator new(size, tag);
}
void operator delete[](void* pointer) noexcept {
  std::free(pointer);
}
void operator delete[](void* pointer, std::size_t) noexcept {
  std::free(pointer);
}
void operator delete[](void* pointer, const std::nothrow_t&) noexcept {
  std::free(pointer);
}

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  try {
    std::string error;
    auto simulation = romujoco::Simulation::load(argv[1], error);
    check(bool(simulation), error.c_str());
    const auto original_timer = mjcb_time;
    mjcb_time = sentinel_timer;
    // Impl is the first C++ allocation; the platform allocation follows real
    // glfwInit/monitor preflight. The allocator throws, without replacing any
    // GLFW/MuJoCo behavior or returning a simulated result.
    allocations_until_failure = 2;
    bool caught = false;
    try {
      auto viewer =
          romujoco::viewer::SimulateViewer::attach(*simulation, "allocation failure", error);
    } catch (const std::bad_alloc&) {
      caught = true;
    }
    allocations_until_failure = -1;
    check(caught && glfw_initialized_at_failure,
          "Actual allocation failure must occur after real GLFW initialization and propagate "
          "bad_alloc");
    glfwGetError(nullptr);
    glfwGetTime();
    check(glfwGetError(nullptr) == GLFW_NOT_INITIALIZED,
          "Failed Native attach must terminate its preflight GLFW initialization");
    check(mjcb_time == sentinel_timer, "Failed attach restores timer and active slot");
    auto recovered =
        romujoco::viewer::SimulateViewer::attach(*simulation, "allocation recovery", error);
    check(recovered && error.empty(), "Fresh real Native attach after allocation failure");
    recovered->request_close();
    recovered->render_loop();
    recovered.reset();
    check(mjcb_time == sentinel_timer, "Recovered Native teardown restores timer");
    mjcb_time = original_timer;
    simulation->step();
    check(simulation->time() > 0, "Simulation survives failed and recovered Native lifetime");
    std::cout << "Native actual bad_alloc/preflight cleanup/reopen/physics PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
