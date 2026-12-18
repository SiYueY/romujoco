#include <romujoco/stepper.hpp>
#include <romujoco/viewer/simulate_viewer.hpp>
#include "controller.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <ctime>
#include <iostream>
#include <string_view>
#include <thread>

int main(int argc, char** argv) {
  int limit = 0;
  if (argc != 2 && argc != 4) {
    std::cerr << "Usage: g1_simulate MODEL [--steps N]\n";
    return 1;
  }
  if (argc == 4) {
    const std::string_view count(argv[3]);
    const auto parsed = std::from_chars(count.data(), count.data() + count.size(), limit);
    if (std::string_view(argv[2]) != "--steps" || parsed.ec != std::errc{} ||
        parsed.ptr != count.data() + count.size() || limit <= 0) {
      return 1;
    }
  }
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  if (!simulation) {
    std::cerr << error << '\n';
    return 1;
  }
  if (!simulation->reset("stand")) {
    std::cerr << "G1 stand keyframe missing\n";
    return 1;
  }
  try {
    example::G1Controller controller(*simulation);
    const auto pelvis = simulation->model_info().body("pelvis");
    // No other MuJoCo calls may overlap attach or final destruction, including
    // calls on other owners: official RenderLoop installs a global timer.
    auto native = romujoco::viewer::SimulateViewer::attach(*simulation, "Unitree G1", error);
    if (!native) {
      std::cerr << error << '\n';
      return 1;
    }
    std::atomic_bool ui_done{false};
    std::atomic_int failed{0};
    int steps = 0, syncs = 0;
    double sync_seconds = 0, max_sync_seconds = 0;
    const auto begin = std::chrono::steady_clock::now();
    const auto cpu_begin = std::clock();
    std::thread writer([&] {
      try {
        using Clock = std::chrono::steady_clock;
        const auto startup_deadline = Clock::now() + std::chrono::seconds(15);
        while (!native->is_ready() && !ui_done.load() && Clock::now() < startup_deadline) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (!native->is_ready()) {
          if (!ui_done.load()) {
            std::cerr << "Native startup timed out\n";
            failed.store(1);
          }
          native->request_close();
          return;
        }
        romujoco::Stepper stepper;
        std::array<mjtNum, 6> ui_wrench{};
        auto next_sync = Clock::now();
        while (!ui_done.load() && native->is_running()) {
          const auto now = Clock::now();
          if (now >= next_sync) {
            simulation->forward();  // Presentation reads a fresh pre-sync pose.
            const auto start_sync = Clock::now();
            bool state_reset = false;
            bool model_properties_changed = false;
            const bool synced = native->sync(state_reset, model_properties_changed, false);
            const auto sync_cost = std::chrono::duration<double>(Clock::now() - start_sync).count();
            sync_seconds += sync_cost;
            max_sync_seconds = std::max(max_sync_seconds, sync_cost);
            ++syncs;
            if (synced) {
              simulation->forward();
            }
            const auto wrench = pelvis.xfrc_applied(simulation->data());
            std::copy(wrench.begin(), wrench.end(), ui_wrench.begin());
            if (state_reset) {
              stepper.resync(*simulation);
              controller.reset();
            }
            if (model_properties_changed) {
              std::cout << "Native model changed; other model consumers must rebuild\n";
            }
            // Rendering/sync may overrun. Do not turn missed UI ticks into
            // another full sync before every subsequent physics step.
            next_sync = Clock::now() + std::chrono::milliseconds(20);
          }
          if (stepper.step_due(*simulation)) {
            // Reapply a small persistent +X world COM force, adding to this
            // presentation tick's UI force without accumulating our own input.
            auto wrench = pelvis.xfrc_applied(simulation->data());
            std::copy(ui_wrench.begin(), ui_wrench.end(), wrench.begin());
            wrench[0] += 1;
            // The application controller deliberately overwrites UI ctrl on an
            // actual pre-step boundary; no separate control authority exists.
            if (!controller.update() ||
                stepper.advance(*simulation) != romujoco::Stepper::Status::kOk) {
              std::cerr << "Physics fault; restore state/controller/timing before resume\n";
              failed.store(1);
              native->request_close();
              return;
            }
            ++steps;
            if (limit && steps >= limit) {
              native->request_close();
              break;
            }
          }
          std::this_thread::sleep_until(
              std::min({stepper.next_step_deadline(*simulation), next_sync,
                        Clock::now() + std::chrono::milliseconds(5)}));
        }
      } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        failed.store(1);
        native->request_close();
      }
    });
    try {
      native->render_loop();
    } catch (...) {
      ui_done.store(true);
      native->request_close();
      writer.join();
      throw;
    }
    ui_done.store(true);
    writer.join();
    native.reset();  // UI-thread destruction, globally quiescent, restores timer.
    const auto wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    std::cout << "G1 native steps=" << steps << " time=" << simulation->time() << " syncs=" << syncs
              << " sync_avg_ms=" << (syncs ? 1000 * sync_seconds / syncs : 0)
              << " sync_max_ms=" << 1000 * max_sync_seconds << " wall_s=" << wall
              << " cpu_s=" << double(std::clock() - cpu_begin) / CLOCKS_PER_SEC << '\n';
    return failed.load();
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
