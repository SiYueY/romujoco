#include <romujoco/stepper.hpp>
#include <romujoco/timing.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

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
  using romujoco::PeriodicTrigger;
  using romujoco::Stepper;
  using Clock = std::chrono::steady_clock;
  for (mjtNum period : {0., -1., std::numeric_limits<mjtNum>::infinity(),
                        std::numeric_limits<mjtNum>::quiet_NaN()}) {
    bool rejected = false;
    try {
      PeriodicTrigger invalid(period);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    check(rejected, "Invalid period rejected");
  }
  PeriodicTrigger trigger(.006);
  check(!trigger.poll_due(std::numeric_limits<mjtNum>::quiet_NaN()),
        "Nonfinite time does not initialize phase");
  check(trigger.poll_due(0) && !trigger.poll_due(0), "Initial phase fires once");
  check(!trigger.poll_due(.002) && !trigger.poll_due(.004) && trigger.poll_due(.006),
        "Integer decimation");
  check(trigger.poll_due(.031) && !trigger.poll_due(.031) && !trigger.poll_due(.035) &&
            trigger.poll_due(.036),
        "Missed periods coalesce without phase drift");
  check(!trigger.poll_due(.01) && !trigger.poll_due(.04),
        "Time reversal latches until explicit reset");
  trigger.reset(.04);
  check(trigger.poll_due(.04) && !trigger.poll_due(.04), "Reset first boundary fires once");
  PeriodicTrigger fractional(.005);
  int ticks = 0;
  for (int i = 0; i < 11; ++i) {
    ticks += fractional.poll_due(i * .002);
  }
  check(ticks == 5, "Noninteger simulation period");
  PeriodicTrigger tiny(std::numeric_limits<mjtNum>::denorm_min());
  check(!tiny.poll_due(1) && !tiny.poll_due(2), "Unrepresentable next time blocks trigger");
  tiny.reset(0);
  check(tiny.poll_due(0) && !tiny.poll_due(0), "Extreme phase can be explicitly reset");
  PeriodicTrigger huge(std::numeric_limits<mjtNum>::max());
  check(!huge.poll_due(std::numeric_limits<mjtNum>::max()), "Overflowing next phase is rejected");

  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  Stepper stepper;
  for (float speed : {25.f, 50.f, 100.f}) {
    simulation->reset();
    stepper.resync(*simulation);
    stepper.set_speed(speed);
    const auto start = Clock::now();
    const auto cpu_start = std::clock();
    int steps = 0, controls = 0;
    PeriodicTrigger control(3 * simulation->model().opt.timestep);
    while (steps < 31) {
      if (stepper.step_due(*simulation)) {
        controls += control.poll_due(simulation->time());
        check(stepper.advance(*simulation) == Stepper::Status::kOk, "Due pacing step");
        ++steps;
      }
      if (steps < 31) {
        std::this_thread::sleep_until(std::min(stepper.next_step_deadline(*simulation),
                                               Clock::now() + std::chrono::milliseconds(2)));
      }
    }
    const auto wall = std::chrono::duration<double>(Clock::now() - start).count();
    const auto cpu = double(std::clock() - cpu_start) / CLOCKS_PER_SEC;
    const auto minimum_wall = 30 * simulation->model().opt.timestep * 100 / speed;
    check(wall >= minimum_wall - .001 && std::abs(simulation->time() - .062) < 1e-12 &&
              controls == 11,
          "Pacing actual time/count and pre-step decimation");
    std::cout << "speed=" << speed << " wall_s=" << wall << " cpu_s=" << cpu
              << " measured_percent=" << stepper.get_speed_measured() << '\n';
  }
  simulation->reset();
  stepper.set_speed(25);
  stepper.resync(*simulation);
  check(stepper.advance(*simulation) == Stepper::Status::kOk, "Overload initial step");
  const auto first_deadline = stepper.next_step_deadline(*simulation);
  std::this_thread::sleep_until(first_deadline + std::chrono::milliseconds(24));
  const auto before_stall_step = Clock::now();
  check(stepper.advance(*simulation) == Stepper::Status::kOk && simulation->time() == .004,
        "Stall performs exactly one step, never a catch-up loop");
  const auto next = stepper.next_step_deadline(*simulation);
  check(next >= before_stall_step + std::chrono::milliseconds(7) &&
            !stepper.step_due(*simulation) &&
            stepper.advance(*simulation) == Stepper::Status::kNotDue,
        "Overload reanchors without historical debt");
  simulation->model().opt.timestep = .004;
  check(stepper.step_due(*simulation) && stepper.advance(*simulation) == Stepper::Status::kOk,
        "Timestep change rebuilds pacing basis");
  stepper.pause();
  PeriodicTrigger post(.004);
  simulation->forward();
  check(post.poll_due(simulation->time()) && !post.poll_due(simulation->time()),
        "Fresh post-step boundary fires once");
  std::cout << "Absolute pacing, bounded sleep, no catch-up and PeriodicTrigger S06 PASS\n";
}
