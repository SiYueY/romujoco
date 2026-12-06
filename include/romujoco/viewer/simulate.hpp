#pragma once

#include <romujoco/simulation.hpp>

#include <memory>
#include <string>
#include <string_view>

namespace romujoco::viewer {
// UI-thread attach/render/destruction; writer-thread sync at exclusive boundaries.
// End all users and join the writer before destruction. Simulation outlives us.
class __attribute__((visibility("default"))) Simulate {
 public:
  static std::unique_ptr<Simulate> attach(Simulation& simulation, std::string_view display_name,
                                          std::string& error);
  ~Simulate();
  Simulate(const Simulate&) = delete;
  Simulate& operator=(const Simulate&) = delete;
  Simulate(Simulate&&) = delete;
  Simulate& operator=(Simulate&&) = delete;
  void render_loop();
  bool is_ready() const noexcept;
  bool is_running() const noexcept;
  void request_close() noexcept;
  struct SyncResult {
    bool reset_or_time_change;
    bool model_changed;
    bool requires_forward;
  };
  SyncResult sync(bool state_only = false);

 private:
  __attribute__((visibility("hidden"))) Simulate();
  struct __attribute__((visibility("hidden"))) Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace romujoco::viewer
