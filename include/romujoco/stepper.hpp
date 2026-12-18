#pragma once

#include <romujoco/visibility.hpp>

#include <romujoco/simulation.hpp>

#include <chrono>

namespace romujoco {

// Caller-thread policy only: no worker, callback registration or internal sleep.
class Stepper {
 public:
  enum class Status { kOk, kNotDue, kPaused, kAutoReset, kDiverged };

  ROMUJOCO_PUBLIC bool step_due(const Simulation& simulation) const noexcept;
  ROMUJOCO_PUBLIC std::chrono::steady_clock::time_point next_step_deadline(
      const Simulation& simulation) const noexcept;
  // At most one step: kNotDue/kPaused do not step, kOk is a normal step.
  // AutoReset/Diverged pause and require caller intervention. Never catch up.
  [[nodiscard]] ROMUJOCO_PUBLIC Status advance(Simulation& simulation);
  ROMUJOCO_PUBLIC void resync(const Simulation& simulation) noexcept;
  ROMUJOCO_PUBLIC void set_paced(bool paced) noexcept;
  ROMUJOCO_PUBLIC void pause() noexcept;
  ROMUJOCO_PUBLIC void resume() noexcept;
  ROMUJOCO_PUBLIC bool is_paused() const noexcept;
  ROMUJOCO_PUBLIC void request_single_step() noexcept;
  ROMUJOCO_PUBLIC void set_speed(float percent_real_time) noexcept;
  ROMUJOCO_PUBLIC float get_speed() const noexcept;
  ROMUJOCO_PUBLIC float get_speed_measured() const noexcept;

 private:
  using Clock = std::chrono::steady_clock;
  bool basis_changed(const Simulation& simulation) const noexcept;
  bool due(const Simulation& simulation, Clock::time_point now) const noexcept;
  void invalidate_anchor() noexcept;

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
