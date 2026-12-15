#include <romujoco/viewer/simulate_viewer.hpp>

#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <type_traits>
#include "sync_helper.hpp"

namespace {
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
mjtNum sentinel_timer() {
  return 123;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) {
    return 1;
  }
  using Native = romujoco::viewer::SimulateViewer;
  using Clock = std::chrono::steady_clock;
  static_assert(!std::is_default_constructible_v<Native>);
  static_assert(!std::is_copy_constructible_v<Native>);
  static_assert(!std::is_move_constructible_v<Native>);
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  auto independent = romujoco::Simulation::load(argv[1], error);
  check(bool(independent), error.c_str());
  const auto original_timer = mjcb_time;
  mjcb_time = sentinel_timer;
  const std::string_view mode(argv[2]);
  if (mode == "failure") {
    auto failed = Native::attach(*simulation, "No DISPLAY", error);
    check(!failed && !error.empty() && mjcb_time == sentinel_timer, "Recoverable GLFW failure");
    mjcb_time = original_timer;
    return 0;
  }
  check(!Native::attach(*simulation, std::string_view("bad\0name", 8), error), "NUL display name");
  check(!Native::attach(*simulation, std::string(1000, 'x'), error), "Display name capacity");
  auto native = Native::attach(*simulation, "RoMuJoCo native lifecycle test", error);
  check(native && error.empty() && !native->is_ready() && !native->is_running(),
        "Nonblocking attach");
  check(!Native::attach(*independent, "second", error) && !error.empty(),
        "One active Native per process");
  check(mjcb_time == sentinel_timer, "Attach does not modify timer");
  const auto not_ready = romujoco_test::sync(*native);
  check(!not_ready.ok && !not_ready.model_properties_changed && !not_ready.state_reset,
        "Sync before ready does not access physics");
  std::atomic_int failure{0};
  std::atomic_int steps{0};
  if (mode == "early") {
    native->request_close();
    native->render_loop();
    check(!native->is_ready() && !native->is_running() && simulation->time() == 0,
          "Close before initial readiness");
  } else if (mode == "timeout") {
    // An application whose UI loop has not started can cancel its own bounded
    // readiness wait; no blocking official Load/condition-variable wait exists.
    std::thread waiter([&] {
      const auto deadline = Clock::now() + std::chrono::milliseconds(20);
      while (!native->is_ready() && Clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      if (native->is_ready()) {
        failure.store(1);
      }
      native->request_close();
    });
    waiter.join();
    native->render_loop();
    check(failure.load() == 0 && simulation->time() == 0,
          "Application readiness timeout cancels startup");
  } else {
    std::thread writer([&] {
      try {
        const auto deadline = Clock::now() + std::chrono::seconds(10);
        bool entered = false;
        while (!native->is_ready()) {
          entered |= native->is_running();
          if ((entered && !native->is_running()) || Clock::now() >= deadline) {
            failure.store(1);
            native->request_close();
            return;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        check(mjcb_time != sentinel_timer, "Readiness synchronizes official timer installation");
        bool aliased = true;
        check(!native->sync(aliased, aliased) && !aliased, "Aliased Sync output rejected");
        for (int i = 0; i < 20; ++i) {
          simulation->forward();
          const auto result = romujoco_test::sync(*native, i % 2 != 0);
          check(result.ok, "Actual passive Sync reports conservative freshness");
          simulation->forward();
          simulation->step();
          independent->step();
          ++steps;
          std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        const auto before_time = simulation->time();
        simulation->data().time = before_time + .5;
        const auto time_only = romujoco_test::sync(*native);
        check(time_only.ok && !time_only.state_reset && !time_only.model_properties_changed,
              "A time-only change is not a Reset or model-property change");
        native->request_close();
      } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        failure.store(1);
        native->request_close();
      }
    });
    try {
      native->render_loop();
    } catch (...) {
      native->request_close();
      writer.join();
      throw;
    }
    writer.join();
    check(failure.load() == 0 && steps.load() == 20 && !native->is_ready() && !native->is_running(),
          "Ready, single writer, close and join");
  }
  native.reset();  // All MuJoCo calls are globally quiescent, including independent.
  check(mjcb_time == sentinel_timer, "Native destructor restores original callback after join");
  auto reopened = Native::attach(*simulation, "Reopened Native lifecycle", error);
  check(reopened && error.empty(), "Sequential Native owner can attach again");
  reopened->request_close();
  reopened->render_loop();
  reopened.reset();
  check(mjcb_time == sentinel_timer, "Repeated lifecycle restores timer and active slot");
  simulation->step();
  independent->step();
  check(simulation->time() > 0 && independent->time() > 0, "Simulation survives viewer close");
  mjcb_time = original_timer;
  std::cout << "Native lifecycle " << mode << " PASS; steps=" << steps.load() << '\n';
}
