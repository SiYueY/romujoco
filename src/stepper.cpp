#include <romujoco/stepper.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace romujoco {
namespace {
using Clock = std::chrono::steady_clock;
Clock::duration wall_period(mjtNum timestep, float speed) noexcept {
  const long double seconds = static_cast<long double>(timestep) * 100 / speed;
  const long double ticks = seconds * Clock::period::den / Clock::period::num;
  if (!std::isfinite(ticks) || ticks >= Clock::duration::max().count()) {
    return Clock::duration::max();
  }
  if (ticks <= 1) {
    return Clock::duration(1);
  }
  return Clock::duration(static_cast<Clock::rep>(ticks));
}
Clock::time_point add_period(Clock::time_point base, Clock::duration period) noexcept {
  return period >= Clock::time_point::max() - base ? Clock::time_point::max() : base + period;
}
bool bad_positions(const mjModel& model, const mjData& data) noexcept {
  for (mjtSize i = 0; i < model.nq; ++i) {
    if (mju_isBad(data.qpos[i])) {
      return true;
    }
  }
  return false;
}
bool bad_velocities(const mjModel& model, const mjData& data) noexcept {
  const bool sleeping = (model.opt.enableflags & mjENBL_SLEEP) && data.nv_awake < model.nv;
  const mjtSize count = sleeping ? data.nv_awake : model.nv;
  for (mjtSize j = 0; j < count; ++j) {
    const auto i = sleeping ? data.dof_awake_ind[j] : j;
    if (mju_isBad(data.qvel[i])) {
      return true;
    }
  }
  return false;
}
}  // namespace

bool Stepper::basis_changed(const Simulation& simulation) const noexcept {
  return !anchored_ || simulation.time() != last_time_ ||
         simulation.model().opt.timestep != last_timestep_;
}
bool Stepper::due(const Simulation& simulation, Clock::time_point now) const noexcept {
  if (paused_ && !pending_single_step_) {
    return false;
  }
  return pending_single_step_ || !paced_ || basis_changed(simulation) || now >= deadline_;
}
bool Stepper::step_due(const Simulation& simulation) const noexcept {
  return due(simulation, Clock::now());
}
Clock::time_point Stepper::next_step_deadline(const Simulation& simulation) const noexcept {
  if (paused_ && !pending_single_step_) {
    return Clock::time_point::max();
  }
  const auto now = Clock::now();
  return due(simulation, now) ? now : deadline_;
}
void Stepper::invalidate_anchor() noexcept {
  anchored_ = false;
  speed_measured_ = -1;
}
void Stepper::resync(const Simulation& simulation) noexcept {
  invalidate_anchor();
  last_time_ = simulation.time();
  last_timestep_ = simulation.model().opt.timestep;
  pending_single_step_ = false;
}
void Stepper::set_paced(bool paced) noexcept {
  if (paced_ != paced) {
    paced_ = paced;
    invalidate_anchor();
  }
}
void Stepper::pause() noexcept {
  paused_ = true;
  invalidate_anchor();
}
void Stepper::resume() noexcept {
  if (paused_) {
    paused_ = false;
    pending_single_step_ = false;
    invalidate_anchor();
  }
}
bool Stepper::is_paused() const noexcept {
  return paused_;
}
void Stepper::request_single_step() noexcept {
  if (paused_) {
    pending_single_step_ = true;
  }
}
void Stepper::set_speed(float percent_real_time) noexcept {
  if (!std::isfinite(percent_real_time)) {
    return;
  }
  const auto speed = std::clamp(percent_real_time, .1f, 100.f);
  if (speed != speed_) {
    speed_ = speed;
    invalidate_anchor();
  }
}
float Stepper::get_speed() const noexcept {
  return speed_;
}
float Stepper::get_speed_measured() const noexcept {
  return speed_measured_;
}

Stepper::Status Stepper::advance(Simulation& simulation) {
  const auto start = Clock::now();
  if (paused_ && !pending_single_step_) {
    return Status::kPaused;
  }
  if (!due(simulation, start)) {
    return Status::kNotDue;
  }
  const auto& model = simulation.model();
  const auto& data = simulation.data();
  const auto before_time = data.time;
  const auto timestep = model.opt.timestep;
  if (!std::isfinite(before_time) || !std::isfinite(timestep) || timestep <= 0) {
    pause();
    pending_single_step_ = false;
    return Status::kDiverged;
  }
  if (basis_changed(simulation)) {
    deadline_ = start;
    measure_wall_time_ = start;
    measure_sim_time_ = before_time;
  }
  const auto period = wall_period(timestep, speed_);
  const bool overloaded = start >= deadline_ && start - deadline_ >= period;
  constexpr std::array<int, 3> kWarnings{mjWARN_BADQPOS, mjWARN_BADQVEL, mjWARN_BADQACC};
  std::array<mjWarningStat, 3> before_warnings{};
  bool historical_warning = false;
  for (std::size_t i = 0; i < kWarnings.size(); ++i) {
    before_warnings[i] = data.warning[kWarnings[i]];
    historical_warning |= before_warnings[i].number != 0;
  }
  const bool bad_before = bad_positions(model, data) || bad_velocities(model, data);
  simulation.step();
  const auto finish = Clock::now();
  pending_single_step_ = false;
  bool changed_warning = false;
  for (std::size_t i = 0; i < kWarnings.size(); ++i) {
    const auto& after = data.warning[kWarnings[i]];
    changed_warning |=
        after.number != before_warnings[i].number || after.lastinfo != before_warnings[i].lastinfo;
  }
  const bool bad_after = bad_positions(model, data) || bad_velocities(model, data);
  const bool time_changed = !std::isfinite(data.time) || data.time != before_time + timestep;
  const bool ambiguous = before_time == 0 && historical_warning;
  if (bad_before || bad_after || changed_warning || time_changed || ambiguous) {
    const bool reset_proven = !(model.opt.disableflags & mjDSBL_AUTORESET) &&
                              (bad_before || changed_warning) && !bad_after &&
                              data.time == timestep;
    pause();
    return reset_proven ? Status::kAutoReset : Status::kDiverged;
  }
  deadline_ =
      overloaded ? std::max(add_period(start, period), finish) : add_period(deadline_, period);
  last_time_ = data.time;
  last_timestep_ = timestep;
  anchored_ = true;
  const auto wall_seconds = std::chrono::duration<double>(finish - measure_wall_time_).count();
  if (wall_seconds > 0) {
    speed_measured_ = static_cast<float>(100 * (data.time - measure_sim_time_) / wall_seconds);
  }
  return Status::kOk;
}
}  // namespace romujoco
