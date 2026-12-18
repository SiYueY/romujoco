#include <romujoco/stepper.hpp>

#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
}  // namespace
int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  using Stepper = romujoco::Stepper;
  using Status = Stepper::Status;
  using Clock = std::chrono::steady_clock;
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  const auto timer = mjcb_time;
  Stepper stepper;
  check(!stepper.is_paused() && stepper.get_speed() == 100 && stepper.get_speed_measured() == -1,
        "Initial policy");
  stepper.set_speed(0);
  check(stepper.get_speed() == .1f, "Minimum speed clamp");
  stepper.set_speed(std::numeric_limits<float>::quiet_NaN());
  stepper.set_speed(std::numeric_limits<float>::infinity());
  check(stepper.get_speed() == .1f, "Nonfinite speed preserves policy");
  check(stepper.step_due(*simulation), "Initial paced step due");
  simulation->data().qvel[0] = 1;  // Application pre-step input.
  check(stepper.advance(*simulation) == Status::kOk && simulation->time() == .002,
        "Due predicate leads to exactly one native step");
  check(!stepper.step_due(*simulation) && stepper.advance(*simulation) == Status::kNotDue &&
            simulation->time() == .002,
        "Paced not-due is zero steps");
  const auto deadline = stepper.next_step_deadline(*simulation);
  check(deadline > Clock::now(), "Paced monotonic deadline");
  stepper.request_single_step();
  stepper.resume();
  check(!stepper.step_due(*simulation),
        "Running request ignored; redundant resume does not reanchor");
  stepper.pause();
  check(stepper.is_paused() && !stepper.step_due(*simulation) &&
            stepper.advance(*simulation) == Status::kPaused &&
            stepper.next_step_deadline(*simulation) == Clock::time_point::max(),
        "Pause is zero steps");
  stepper.request_single_step();
  stepper.request_single_step();
  check(stepper.step_due(*simulation) && stepper.advance(*simulation) == Status::kOk &&
            simulation->time() == .004 && stepper.is_paused(),
        "One pending bit, one paused step");
  check(stepper.advance(*simulation) == Status::kPaused && simulation->time() == .004,
        "Pending request consumed once");
  stepper.request_single_step();
  stepper.resync(*simulation);
  check(!stepper.step_due(*simulation) && stepper.get_speed() == .1f && stepper.is_paused(),
        "Resync clears pending, preserves speed/pause");
  stepper.set_speed(150);
  check(stepper.get_speed() == 100, "Maximum speed clamp");
  stepper.resume();
  stepper.set_paced(false);
  const auto before = simulation->time();
  for (int i = 0; i < 1000; ++i) {
    check(stepper.step_due(*simulation), "Manual due");
    check(stepper.advance(*simulation) == Status::kOk, "Manual one-step status");
  }
  check(std::abs(simulation->time() - before - 2) < 1e-10 && stepper.get_speed_measured() > 0,
        "Manual actual step count and speed measurement");
  simulation->reset();
  stepper.resync(*simulation);
  check(stepper.get_speed_measured() == -1 && stepper.step_due(*simulation), "Reset resync");
  check(mjcb_time == timer, "Stepper does not alter global timer");
  std::cout
      << "Stepper shared predicate, manual/paced, pause/single-step/speed and 0/1 steps PASS\n";
}
