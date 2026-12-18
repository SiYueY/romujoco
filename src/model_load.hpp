#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <string>
#include <string_view>
#include <utility>

namespace romujoco::detail {

using NativeModel = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using NativeSpec = std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)>;

struct NativeInput {
  NativeInput() { mj_defaultVFS(&vfs); }
  ~NativeInput() {
    model.reset();
    spec.reset();
    mj_deleteVFS(&vfs);
  }
  NativeInput(const NativeInput&) = delete;
  NativeInput& operator=(const NativeInput&) = delete;
  NativeModel model{nullptr, mj_deleteModel};
  NativeSpec spec{nullptr, mj_deleteSpec};
  mjVFS vfs;
};

inline bool needs_embedding(const mjModel& model) noexcept {
  for (mjtSize i = 0; i < model.ntex; ++i) {
    if (model.tex_adr[i] < 0) {
      return true;
    }
  }
  return false;
}

inline NativeModel embedded_copy(const mjModel& model, std::string& error) {
  char diagnostic[4096]{};
  NativeModel result(mj_embedAssets(&model, diagnostic, sizeof(diagnostic)), mj_deleteModel);
  if (!result) {
    error = diagnostic[0] ? diagnostic : "MuJoCo could not embed model assets";
  }
  return result;
}

// Keep the source spec and VFS alive for CLI conversion. Warning delivery is
// selected by the caller; the native loading path has one implementation.
template <class Warning>
bool load_native(std::string_view filename, NativeInput& input, std::string& error,
                 Warning warning) {
  error.clear();
  if (mj_version() != mjVERSION_HEADER || mjVERSION_HEADER != 3017000) {
    error = "RoMuJoCo requires MuJoCo header/runtime 3.17.0";
    return false;
  }
  if (filename.empty() || filename.find('\0') != std::string_view::npos) {
    error = "Model path must be nonempty and contain no NUL bytes";
    return false;
  }
  const std::string path(filename);
  char diagnostic[4096]{};
  if (filename.ends_with(".mjb")) {
    input.model.reset(mj_loadModel(path.c_str(), &input.vfs));
    if (!input.model) {
      error = "MuJoCo could not load MJB: " + path;
      return false;
    }
  } else {
    input.spec.reset(mj_parse(path.c_str(), nullptr, &input.vfs, diagnostic, sizeof(diagnostic)));
    if (!input.spec) {
      error = diagnostic[0] ? diagnostic : "MuJoCo could not parse model: " + path;
      return false;
    }
    input.model.reset(mj_compile(input.spec.get(), &input.vfs));
    for (int i = 0; i < mjs_numWarnings(input.spec.get()); ++i) {
      warning(mjs_getWarning(input.spec.get(), i));
    }
    if (!input.model) {
      const char* message = mjs_getError(input.spec.get());
      error = message && *message ? message : "MuJoCo could not compile model: " + path;
      return false;
    }
  }
  if (needs_embedding(*input.model)) {
    auto embedded = embedded_copy(*input.model, error);
    if (!embedded) {
      return false;
    }
    input.model = std::move(embedded);
  }
  return true;
}

}  // namespace romujoco::detail
