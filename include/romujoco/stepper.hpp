#pragma once

#include <romujoco/simulation.hpp>

#include <chrono>

namespace romujoco {

// Caller-thread policy only: no worker, callback registration or internal sleep.
class __attribute__((visibility("default"))) Stepper {
 public:
  enum class Status { kOk, kNotDue, kPaused, kAutoReset, kDiverged };

  bool step_due(const Simulation& simulation) const noexcept;
  std::chrono::steady_clock::time_point next_step_deadline(
      const Simulation& simulation) const noexcept;
  Status advance(Simulation& simulation);
  void resync(const Simulation& simulation) noexcept;
  void set_paced(bool paced) noexcept;
  void pause() noexcept;
  void resume() noexcept;
  bool is_paused() const noexcept;
  void request_single_step() noexcept;
  void set_speed(float percent_real_time) noexcept;
  float get_speed() const noexcept;
  float get_speed_measured() const noexcept;

 private:
  using Clock = std::chrono::steady_clock;
  __attribute__((visibility("hidden"))) bool basis_changed(
      const Simulation& simulation) const noexcept;
  __attribute__((visibility("hidden"))) bool due(const Simulation& simulation,
                                                 Clock::time_point now) const noexcept;
  __attribute__((visibility("hidden"))) void invalidate_anchor() noexcept;

  bool paced_ = true;
  bool paused_ = false;
  bool pending_single_step_ = false;
  bool anchored_ = false;
  float speed_ = 100;
  float speed_measured_ = -1;
  mjtNum last_time_ = 0;
  mjtNum last_timestep_ = 0;
  mjtNum measure_sim_time_ = 0;
  Clock::time_point deadline_{};
  Clock::time_point measure_wall_time_{};
};
}  // namespace romujoco
