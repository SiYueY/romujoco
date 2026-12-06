#pragma once

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>
#include <romujoco/view.hpp>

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

// Borrows a compiled model; create/capture/destroy on the same thread.
// Fresh, correctly paired data and output buffers are exclusively caller-owned.
// Recreate after model rendering-resource/projection/visual-parameter changes.
// SDK EGL displays must not be shared with uncoordinated external owners.
// EGL context/surfaces/API are restored; same-thread GLX interop is unsupported.
class CameraCapture {
 public:
  ROMUJOCO_VIEWER_PUBLIC static std::unique_ptr<CameraCapture> create(const mjModel& model,
                                                                      int camera_id, int width,
                                                                      int height,
                                                                      std::string& error);
  ROMUJOCO_VIEWER_PUBLIC ~CameraCapture();
  CameraCapture(const CameraCapture&) = delete;
  CameraCapture& operator=(const CameraCapture&) = delete;
  CameraCapture(CameraCapture&&) = delete;
  CameraCapture& operator=(CameraCapture&&) = delete;

  // Empty arrays omit that modality; at least one must be requested.
  // RGB is top-left RGB8; depth is optical Z in meters (+inf background);
  // segmentation is geom id or -1. Dimensions/finite-state validation fails
  // without writes. A rendering/context failure logs and invalidates outputs.
  ROMUJOCO_VIEWER_PUBLIC bool capture(mjData& data, ArrayView<unsigned char> rgb,
                                      ArrayView<float> depth, ArrayView<int> segmentation,
                                      CameraFrameInfo& info);

 private:
  CameraCapture();
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace romujoco::viewer
