#pragma once

#include <romujoco/visibility.hpp>

#include <romujoco/simulation.hpp>

#include <memory>
#include <string>
#include <string_view>

namespace romujoco::viewer {

// UI-thread attach/render/destruction; writer-thread sync at exclusive boundaries.
// Simulation outlives us. MuJoCo calls in the entire process must be quiescent
// during RenderLoop startup (until is_ready()) and destruction: the official
// viewer installs/restores the process-global mjcb_time callback. Start all
// other MuJoCo workers only after readiness; stop/join before destruction.
// No uncoordinated GLFW owner or callback mutation during this lifetime.
class SimulateViewer {
 public:
  [[nodiscard]] ROMUJOCO_VIEWER_PUBLIC static std::unique_ptr<SimulateViewer> attach(
      Simulation& simulation, std::string_view display_name, std::string& error);
  ROMUJOCO_VIEWER_PUBLIC ~SimulateViewer();
  SimulateViewer(const SimulateViewer&) = delete;
  SimulateViewer& operator=(const SimulateViewer&) = delete;
  SimulateViewer(SimulateViewer&&) = delete;
  SimulateViewer& operator=(SimulateViewer&&) = delete;

  ROMUJOCO_VIEWER_PUBLIC void render_loop();
  ROMUJOCO_VIEWER_PUBLIC bool is_ready() const noexcept;
  ROMUJOCO_VIEWER_PUBLIC bool is_running() const noexcept;
  ROMUJOCO_VIEWER_PUBLIC void request_close() noexcept;

  // Returns true only when the official Sync completed normally. Outputs
  // report an actual Reset/Load Keyframe and actual opt/vis/stat/Save Keyframe
  // changes. Not-ready/exiting/loading or aliased output references return
  // false with outputs false.
  [[nodiscard]] ROMUJOCO_VIEWER_PUBLIC bool sync(bool& state_reset, bool& model_properties_changed,
                                                 bool state_only = false);

 private:
  SimulateViewer();
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace romujoco::viewer
