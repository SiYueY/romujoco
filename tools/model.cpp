#include <mujoco/mujoco.h>

#include "initial_state.hpp"
#include "model_load.hpp"

#include <unistd.h>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace {
using Input = romujoco::detail::NativeInput;

void error(std::string_view message) {
  std::cerr << "error: " << message << '\n';
  // Native path normalization can collapse the double slash in its diagnostic.
  if (message.find("package:/") != std::string_view::npos) {
    std::cerr << "error: unresolved package:// resource; prepare native-resolvable assets before "
                 "invoking this tool\n";
  }
}

bool load(const std::string& path, Input& input) {
  std::string diagnostic;
  if (!romujoco::detail::load_native(path, input, diagnostic, [](const char* warning) {
        std::cerr << "warning: " << warning << '\n';
      })) {
    error(diagnostic);
    return false;
  }
  return true;
}

const char* name(const mjModel& model, mjtObj type, int id) {
  const auto* value = mj_id2name(&model, type, id);
  return value ? value : "";
}

const char* joint_type(int type) {
  switch (type) {
    case mjJNT_FREE:
      return "free";
    case mjJNT_BALL:
      return "ball";
    case mjJNT_SLIDE:
      return "slide";
    case mjJNT_HINGE:
      return "hinge";
    default:
      return "unknown";
  }
}

bool validate(const mjModel& model, std::string_view keyframe) {
  if (keyframe.empty()) {
    if (romujoco::detail::validate_scalar_qpos(model, model.qpos0, "default qpos0")) {
      return true;
    }
    std::cerr << "Select a named initial state if appropriate; default validation did not pass.\n";
    romujoco::detail::print_keyframes(model);
    return false;
  }
  const int id = mj_name2id(&model, mjOBJ_KEY, std::string(keyframe).c_str());
  if (id < 0) {
    error("Unknown keyframe: " + std::string(keyframe));
    romujoco::detail::print_keyframes(model);
    return false;
  }
  const auto* qpos =
      model.nq ? model.key_qpos + static_cast<mjtSize>(id) * model.nq : model.key_qpos;
  return romujoco::detail::validate_scalar_qpos(model, qpos, "keyframe " + std::string(keyframe));
}

void resources(const mjModel& model) {
  const auto print = [&](const char* kind, mjtObj type, int count, const int* addresses) {
    for (int i = 0; i < count; ++i) {
      std::cout << "resource " << kind << " id=" << i
                << " name=" << std::quoted(name(model, type, i))
                << " path=" << std::quoted(addresses[i] < 0 ? "" : model.paths + addresses[i])
                << '\n';
    }
  };
  print("mesh", mjOBJ_MESH, model.nmesh, model.mesh_pathadr);
  print("texture", mjOBJ_TEXTURE, model.ntex, model.tex_pathadr);
  print("hfield", mjOBJ_HFIELD, model.nhfield, model.hfield_pathadr);
}

void inspect(const mjModel& m) {
  std::cout << std::setprecision(17) << "counts nq=" << m.nq << " nv=" << m.nv << " nu=" << m.nu
            << " na=" << m.na << " nbody=" << m.nbody << " njnt=" << m.njnt << " ngeom=" << m.ngeom
            << " nactuator=" << m.nactuator << " nsensor=" << m.nsensor
            << " nsensordata=" << m.nsensordata << " nmesh=" << m.nmesh << " ntex=" << m.ntex
            << " nhfield=" << m.nhfield << " ncam=" << m.ncam << " nkey=" << m.nkey << '\n';
  for (int i = 0; i < m.nbody; ++i) {
    std::cout << "body id=" << i << " name=" << std::quoted(name(m, mjOBJ_BODY, i))
              << " parent=" << m.body_parentid[i] << " joint_adr=" << m.body_jntadr[i]
              << " joint_num=" << m.body_jntnum[i] << '\n';
  }
  for (int i = 0; i < m.njnt; ++i) {
    const auto type = m.jnt_type[i];
    std::cout << "joint id=" << i << " name=" << std::quoted(name(m, mjOBJ_JOINT, i))
              << " body=" << m.jnt_bodyid[i] << " type=" << joint_type(type)
              << " qpos_adr=" << m.jnt_qposadr[i] << " qpos_num="
              << (type == mjJNT_FREE   ? 7
                  : type == mjJNT_BALL ? 4
                                       : 1)
              << " dof_adr=" << m.jnt_dofadr[i] << " dof_num="
              << (type == mjJNT_FREE   ? 6
                  : type == mjJNT_BALL ? 3
                                       : 1)
              << " limited=" << int(m.jnt_limited[i]) << " range=[" << m.jnt_range[2 * i] << ','
              << m.jnt_range[2 * i + 1] << "]\n";
  }
  for (int i = 0; i < m.nactuator; ++i) {
    std::cout << "actuator id=" << i << " name=" << std::quoted(name(m, mjOBJ_ACTUATOR, i))
              << " ctrl_adr=" << m.actuator_ctrladr[i] << " ctrl_num=" << m.actuator_ctrlnum[i]
              << " act_adr=" << m.actuator_actadr[i] << " act_num=" << m.actuator_actnum[i]
              << " force_adr=" << m.actuator_outadr[i] << " force_num=" << m.actuator_outnum[i]
              << " transmission=" << m.actuator_trntype[i] << " target=[" << m.actuator_trnid[2 * i]
              << ',' << m.actuator_trnid[2 * i + 1]
              << "] ctrl_limited=" << int(m.actuator_ctrllimited[i]) << " ctrl_range=["
              << m.actuator_ctrlrange[2 * i] << ',' << m.actuator_ctrlrange[2 * i + 1] << "]\n";
  }
  for (int i = 0; i < m.nsensor; ++i) {
    std::cout << "sensor id=" << i << " name=" << std::quoted(name(m, mjOBJ_SENSOR, i))
              << " type=" << m.sensor_type[i] << " adr=" << m.sensor_adr[i]
              << " dim=" << m.sensor_dim[i] << " object_type=" << m.sensor_objtype[i]
              << " object_id=" << m.sensor_objid[i] << '\n';
  }
  resources(m);
  for (int i = 0; i < m.ncam; ++i) {
    std::cout << "camera id=" << i << " name=" << std::quoted(name(m, mjOBJ_CAMERA, i))
              << " body=" << m.cam_bodyid[i] << " mode=" << m.cam_mode[i]
              << " fovy=" << m.cam_fovy[i] << '\n';
  }
  for (int i = 0; i < m.nkey; ++i) {
    std::cout << "keyframe id=" << i << " name=" << std::quoted(name(m, mjOBJ_KEY, i))
              << " time=" << m.key_time[i] << '\n';
  }
}

struct TemporaryOutput {
  explicit TemporaryOutput(const std::filesystem::path& output) {
    const auto pattern = output.string() + ".tmp-XXXXXX" + output.extension().string();
    std::vector<char> writable(pattern.begin(), pattern.end());
    writable.push_back('\0');
    const int fd = mkstemps(writable.data(), static_cast<int>(output.extension().string().size()));
    if (fd < 0) {
      throw std::runtime_error("cannot create output temporary file: " +
                               std::string(std::strerror(errno)));
    }
    try {
      path = writable.data();
    } catch (...) {
      close(fd);
      unlink(writable.data());
      throw;
    }
    if (close(fd) != 0) {
      const int saved = errno;
      unlink(path.c_str());
      throw std::runtime_error("cannot close output temporary file: " +
                               std::string(std::strerror(saved)));
    }
  }
  ~TemporaryOutput() { unlink(path.c_str()); }
  TemporaryOutput(const TemporaryOutput&) = delete;
  TemporaryOutput& operator=(const TemporaryOutput&) = delete;
  std::filesystem::path path;
};

bool convert(Input& input, const std::filesystem::path& destination) {
  const auto output = std::filesystem::absolute(destination);
  const auto extension = output.extension();
  if (extension != ".xml" && extension != ".mjb") {
    error("unsupported output format; use .xml (MJCF) or .mjb");
    return false;
  }
  if (extension == ".xml" && !input.spec) {
    error("MJB to MJCF is unsupported: binary input has no source spec");
    return false;
  }
  // symlink_status catches dangling symlinks as existing outputs as well.
  if (std::filesystem::symlink_status(output).type() != std::filesystem::file_type::not_found) {
    error("output already exists; refusing to overwrite: " + output.string());
    return false;
  }
  TemporaryOutput temporary(output);
  char diagnostic[4096]{};
  if (extension == ".xml") {
    if (mj_saveXML(input.spec.get(), temporary.path.c_str(), diagnostic, sizeof(diagnostic)) != 0) {
      error(diagnostic);
      return false;
    }
  } else {
    const auto size = mj_sizeModel(input.model.get());
    if (size <= 0 ||
        static_cast<unsigned long long>(size) >
            static_cast<unsigned long long>(std::numeric_limits<std::streamsize>::max())) {
      error("invalid MJB serialization size");
      return false;
    }
    std::vector<char> bytes(static_cast<std::size_t>(size));
    mj_saveModel(input.model.get(), nullptr, bytes.data(), size);
    std::ofstream stream(temporary.path, std::ios::binary | std::ios::trunc);
    stream.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    stream.close();
    if (!stream) {
      error("failed writing MJB temporary output");
      return false;
    }
  }
  Input reloaded;
  if (!load(temporary.path.string(), reloaded)) {
    error("output reload failed in target directory; no output committed");
    return false;
  }
  if (extension == ".xml") {
    // The target-directory reload is the authority for resource availability.
    std::cout << "XML external resource references (empty paths are generated/embedded assets):\n";
    resources(*reloaded.model);
  } else {
    for (int i = 0; i < reloaded.model->ntex; ++i) {
      if (reloaded.model->tex_adr[i] < 0) {
        error("MJB output retains a by-reference texture");
        return false;
      }
    }
  }
  // Same-directory hard-link creation is atomic and fails if ANY output exists,
  // including one created after the initial check. Destructor removes only temp.
  if (link(temporary.path.c_str(), output.c_str()) != 0) {
    error("cannot commit output without overwrite: " + std::string(std::strerror(errno)));
    return false;
  }
  std::cout << "converted: " << output.string() << '\n';
  return true;
}
}  // namespace

int main(int argc, char** argv) {
  const std::string_view command = argc > 1 ? argv[1] : "";
  if (!((argc == 3 && (command == "inspect" || command == "validate")) ||
        (argc == 4 && command == "convert") ||
        (argc == 5 && command == "validate" && std::string_view(argv[3]) == "--keyframe" &&
         *argv[4]))) {
    std::cerr << "Usage: romujoco-model inspect INPUT | validate INPUT [--keyframe NAME] | convert "
                 "INPUT OUTPUT\n";
    return 2;
  }
  try {
    if (mj_version() != mjVERSION_HEADER || mjVERSION_HEADER != 3017000) {
      error("MuJoCo header/runtime 3.17.0 required");
      return 1;
    }
    // Resolve from our executable, never from the working directory.
    const auto directory = std::filesystem::canonical("/proc/self/exe").parent_path() /
                           ROMUJOCO_PLUGIN_INSTALL_RELATIVE;
    if (!std::filesystem::is_directory(directory)) {
      error("Bundled MuJoCo plugin directory missing: " + directory.string());
      return 1;
    }
    mj_loadAllPluginLibraries(directory.c_str(), nullptr);
    Input input;
    if (!load(argv[2], input)) {
      return 1;
    }
    if (command == "convert") {
      return convert(input, argv[3]) ? 0 : 1;
    }
    if (command == "inspect") {
      inspect(*input.model);
    } else {
      if (!validate(*input.model, argc == 5 ? argv[4] : "")) {
        return 1;
      }
      std::cout << "valid: native parse/compile and limited scalar joint "
                << (argc == 5 ? "selected keyframe" : "default") << "/range checks passed\n";
    }
    return 0;
  } catch (const std::exception& exception) {
    error(exception.what());
    return 1;
  }
}
