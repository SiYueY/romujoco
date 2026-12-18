#include <romujoco/stepper.hpp>
#include <romujoco/timing.hpp>

#include <algorithm>
#include <chrono>
#include <ctime>
#include <iostream>
#include <thread>

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "Usage: realtime MODEL\n";
    return 1;
  }
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  if (!simulation) {
    std::cerr << error << '\n';
    return 1;
  }
  romujoco::Stepper stepper;
  romujoco::PeriodicTrigger control(5 * simulation->model().opt.timestep);
  const auto begin = std::chrono::steady_clock::now();
  const auto cpu_begin = std::clock();
  int steps = 0, controls = 0;
  // Show a caller-owned paused single-step before normal paced execution.
  stepper.pause();
  stepper.request_single_step();
  while (steps < 200) {
    if (stepper.step_due(*simulation)) {
      // Application controller work belongs here, before the actual step.
      // This generic example retains native initial controls; G1 supplies the
      // concrete shared position controller in its separate example.
      controls += control.poll_due(simulation->time());
      const auto result = stepper.advance(*simulation);
      if (result != romujoco::Stepper::Status::kOk) {
        std::cerr << "Numerical fault; reset valid state/controller/timing before resume\n";
        return 1;
      }
      ++steps;
      if (steps == 1) {
        stepper.resume();
      }
    }
    if (steps < 200) {
      std::this_thread::sleep_until(
          std::min(stepper.next_step_deadline(*simulation),
                   std::chrono::steady_clock::now() + std::chrono::milliseconds(5)));
    }
  }
  const auto wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  const auto cpu = double(std::clock() - cpu_begin) / CLOCKS_PER_SEC;
  std::cout << "steps=" << steps << " controls=" << controls << " time=" << simulation->time()
            << " wall_s=" << wall << " cpu_s=" << cpu
            << " measured_percent=" << stepper.get_speed_measured() << '\n';
  return controls == 40 ? 0 : 1;
}
