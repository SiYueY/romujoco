#include <romujoco/viewer/simulate_viewer.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <vector>
#include "sync_helper.hpp"

int main(int argc, char** argv) {
  if (argc != 3 && argc != 4) {
    return 1;
  }
  const std::string_view mode(argv[2]);
  const int step_count = argc == 4 ? std::stoi(argv[3]) : 160;
  if (step_count <= 0 || (mode != "every" && mode != "state" && mode != "cadence")) {
    return 1;
  }
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  if (!simulation) {
    std::cerr << error << '\n';
    return 1;
  }
  if (simulation->model().nkey) {
    simulation->reset(0);
  }
  auto viewer =
      romujoco::viewer::SimulateViewer::attach(*simulation, "Native cadence benchmark", error);
  if (!viewer) {
    std::cerr << error << '\n';
    return 1;
  }
  std::atomic_bool done{false};
  std::atomic_bool failed{false};
  int syncs = 0;
  double wall_ms = 0, sync_ms = 0, max_sync_ms = 0;
  std::vector<double> samples;
  samples.reserve(step_count);
  std::thread writer([&] {
    using Clock = std::chrono::steady_clock;
    const auto startup = Clock::now() + std::chrono::seconds(15);
    while (!viewer->is_ready() && !done.load() && Clock::now() < startup) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (!viewer->is_ready()) {
      failed.store(true);
      viewer->request_close();
      return;
    }
    const auto begin = Clock::now();
    // Compare the same physics step count; a simulation-time 20 ms cadence
    // has enough actual sync samples even when the writer runs faster than real time.
    auto next_sync = simulation->time();
    for (int i = 0; i < step_count; ++i) {
      if (mode == "every" || mode == "state" ||
          (mode == "cadence" && simulation->time() + 1e-12 >= next_sync)) {
        simulation->forward();
        const auto start = Clock::now();
        const auto change = romujoco_test::sync(*viewer, mode == "state");
        const auto cost = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        if (!change.ok) {
          failed.store(true);
          break;
        }
        samples.push_back(cost);
        sync_ms += cost;
        if (cost > max_sync_ms) {
          max_sync_ms = cost;
        }
        if (change.ok) {
          simulation->forward();
        }
        ++syncs;
        next_sync += .02;
      }
      simulation->step();
    }
    wall_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
    viewer->request_close();
  });
  try {
    viewer->render_loop();
  } catch (...) {
    done.store(true);
    viewer->request_close();
    writer.join();
    throw;
  }
  done.store(true);
  writer.join();
  viewer.reset();
  if (failed.load() || ((mode == "every" || mode == "state") && syncs != step_count)) {
    return 1;
  }
  if (samples.empty() || (mode == "cadence" && samples.size() < 2)) {
    return 1;
  }
  std::sort(samples.begin(), samples.end());
  const auto p95 = samples[(samples.size() - 1) * 95 / 100];
  std::cout << "mode=" << mode << " steps=" << step_count << " time=" << simulation->time()
            << " syncs=" << syncs << " wall_ms=" << wall_ms
            << " avg_sync_ms=" << (syncs ? sync_ms / syncs : 0) << " p95_sync_ms=" << p95
            << " max_sync_ms=" << max_sync_ms << '\n';
}
