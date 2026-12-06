#pragma once

#include <romujoco/visibility.hpp>

#include <romujoco/simulation.hpp>

#include <memory>
#include <string>
#include <string_view>

namespace romujoco::viewer {
// UI-thread attach/render/destruction; writer-thread sync at exclusive boundaries.
// End all users and join the writer before destruction. Simulation outlives us.
class Simulate {
 public:
  ROMUJOCO_VIEWER_PUBLIC static std::unique_ptr<Simulate> attach(Simulation& simulation,
                                                                 std::string_view display_name,
                                                                 std::string& error);
  ROMUJOCO_VIEWER_PUBLIC ~Simulate();
  Simulate(const Simulate&) = delete;
  Simulate& operator=(const Simulate&) = delete;
  Simulate(Simulate&&) = delete;
  Simulate& operator=(Simulate&&) = delete;
  ROMUJOCO_VIEWER_PUBLIC void render_loop();
  ROMUJOCO_VIEWER_PUBLIC bool is_ready() const noexcept;
  ROMUJOCO_VIEWER_PUBLIC bool is_running() const noexcept;
  ROMUJOCO_VIEWER_PUBLIC void request_close() noexcept;
  struct SyncResult {
    bool reset_or_time_change;
    bool model_changed;
    bool requires_forward;
  };
  ROMUJOCO_VIEWER_PUBLIC SyncResult sync(bool state_only = false);

 private:
  Simulate();
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace romujoco::viewer
