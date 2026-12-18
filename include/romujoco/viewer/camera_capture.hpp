#pragma once

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>
#include <span>

#include <array>
#include <memory>
#include <string>

namespace romujoco::viewer {

struct CameraFrameInfo {
  mjtNum time;
  std::array<mjtNum, 3> world_position;
  std::array<mjtNum, 9> world_from_optical;
  mjtNum fx, fy, cx, cy;
};

struct CameraConfig {
  int camera_id;
  int width;
  int height;
};

struct CameraFrame {
  int camera_id;
  std::span<unsigned char> rgb;
  std::span<float> depth;
  std::span<int> geom_ids;
  CameraFrameInfo info;
};

// Borrows a compiled model; create/capture/destroy on the same thread.
// Fresh, correctly paired data and output buffers are exclusively caller-owned.
// Model and data must remain live and topology unchanged. Frames, all output
// spans, native arrays and internal workspace must not overlap; view storage
// must remain valid throughout capture.
// Recreate after model rendering-resource/projection/visual-parameter changes.
// SDK EGL displays must not be shared with uncoordinated external owners.
// EGL context/surfaces/API are restored; same-thread GLX interop is unsupported.
class CameraCapture {
 public:
  [[nodiscard]] ROMUJOCO_VIEWER_PUBLIC static std::unique_ptr<CameraCapture> create(
      const mjModel& model, std::span<const CameraConfig> configs, std::string& error);
  ROMUJOCO_VIEWER_PUBLIC ~CameraCapture();
  CameraCapture(const CameraCapture&) = delete;
  CameraCapture& operator=(const CameraCapture&) = delete;
  CameraCapture(CameraCapture&&) = delete;
  CameraCapture& operator=(CameraCapture&&) = delete;

  // Frames select a nonempty subset of configured cameras in caller order.
  // For each frame, empty arrays omit that modality; at least one is required.
  // RGB is top-left RGB8; depth is optical Z in meters (+inf background);
  // geom_ids is a geom id or -1. Preflight failures write nothing; an execution
  // failure invalidates the whole owner, which must then be destroyed.
  [[nodiscard]] ROMUJOCO_VIEWER_PUBLIC bool capture(mjData& data, std::span<CameraFrame> frames);
  // Copies a valid native option for subsequent captures. Creation thread only.
  [[nodiscard]] ROMUJOCO_VIEWER_PUBLIC bool set_scene_option(const mjvOption& option) noexcept;

 private:
  CameraCapture();
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace romujoco::viewer
