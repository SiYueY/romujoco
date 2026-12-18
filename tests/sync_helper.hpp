#pragma once

#include <romujoco/viewer/simulate_viewer.hpp>

namespace romujoco_test {

struct SyncStatus {
  bool ok;
  bool state_reset;
  bool model_properties_changed;
};

inline SyncStatus sync(romujoco::viewer::SimulateViewer& viewer, bool state_only = false) {
  bool state_reset = false;
  bool model_properties_changed = false;
  const bool ok = viewer.sync(state_reset, model_properties_changed, state_only);
  return {ok, state_reset, model_properties_changed};
}

}  // namespace romujoco_test
