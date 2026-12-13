#include <romujoco/viewer/simulate_viewer.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
struct Gate {
  std::mutex mutex;
  std::condition_variable cv;
  bool entered = false;
  bool closing = false;
  bool closed = false;
  bool release = false;
};
thread_local Gate* active_gate = nullptr;

void check(bool result, const char* message) {
  if (!result) {
    throw std::runtime_error(message);
  }
}

// Native state_only Sync executes mj_forward while holding its recursive
// mutex. Pause only this writer's native callback, not the real Sync itself.
void control_gate(const mjModel*, mjData*) {
  auto* gate = active_gate;
  if (!gate) {
    return;
  }
  active_gate = nullptr;
  std::unique_lock<std::mutex> lock(gate->mutex);
  gate->entered = true;
  gate->cv.notify_all();
  gate->cv.wait_for(lock, std::chrono::seconds(5), [&] { return gate->release; });
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  try {
    std::string error;
    auto simulation = romujoco::Simulation::load(argv[1], error);
    check(bool(simulation), error.c_str());
    const auto old_control = mjcb_control;
    mjcb_control = control_gate;
    auto native = romujoco::viewer::SimulateViewer::attach(*simulation, "Sync close gate", error);
    check(bool(native), error.c_str());
    Gate gate;
    std::atomic_bool passed{false};
    std::thread writer([&] {
      try {
        const auto deadline = Clock::now() + std::chrono::seconds(10);
        while (!native->is_ready() && Clock::now() < deadline) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        check(native->is_ready(), "Native readiness");
        std::thread closer([&] {
          std::unique_lock<std::mutex> lock(gate.mutex);
          if (!gate.cv.wait_for(lock, std::chrono::seconds(5), [&] { return gate.entered; })) {
            return;
          }
          gate.closing = true;
          gate.cv.notify_all();
          lock.unlock();
          native->request_close();
          lock.lock();
          gate.closed = true;
          gate.cv.notify_all();
        });
        std::atomic_bool blocked{false};
        std::thread coordinator([&] {
          std::unique_lock<std::mutex> lock(gate.mutex);
          if (gate.cv.wait_for(lock, std::chrono::seconds(5), [&] { return gate.closing; })) {
            // The close invocation overlaps a known in-progress Sync; a
            // successful return before the gate is released violates admission.
            blocked.store(!gate.cv.wait_for(lock, std::chrono::milliseconds(80),
                                            [&] { return gate.closed; }));
          }
          gate.release = true;
          gate.cv.notify_all();
        });
        active_gate = &gate;
        bool reset = true, changed = true;
        const bool sync_ok = native->sync(reset, changed, true);
        active_gate = nullptr;
        closer.join();
        coordinator.join();
        check(gate.entered && gate.closed && blocked.load() && sync_ok && !reset && !changed,
              "Admitted Sync completes before overlapping close");
        reset = changed = true;
        check(!native->sync(reset, changed) && !reset && !changed,
              "Close-before-Sync rejects and overwrites outputs");
        passed.store(true);
      } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
      }
      native->request_close();
    });
    native->render_loop();
    writer.join();
    native.reset();
    mjcb_control = old_control;
    check(passed.load(), "Both close orderings");
    std::cout
        << "Native actual state-only callback gate: Sync-before-close and close-before-Sync PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
