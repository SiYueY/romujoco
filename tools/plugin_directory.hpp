#pragma once

#include <mujoco/mujoco.h>

#include <filesystem>
#include <stdexcept>

namespace romujoco::tool {
inline void load_bundled_plugins() {
  const auto directory =
      std::filesystem::canonical("/proc/self/exe").parent_path() / ROMUJOCO_PLUGIN_INSTALL_RELATIVE;
  if (!std::filesystem::is_directory(directory)) {
    throw std::runtime_error("Bundled MuJoCo plugin directory missing: " + directory.string());
  }
  mj_loadAllPluginLibraries(directory.c_str(), nullptr);
}
}  // namespace romujoco::tool
