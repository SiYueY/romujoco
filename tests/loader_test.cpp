#include <lodepng.h>
#include <romujoco/simulation.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
namespace fs = std::filesystem;
std::vector<std::string> warnings;
void capture_log(const mjLogMessage* message) {
  if (message->level == mjLOG_WARNING) {
    warnings.emplace_back(message->subject);
  }
}
void check(bool value, const std::string& message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
void write(const fs::path& path, const std::string& text) {
  std::ofstream stream(path, std::ios::binary);
  stream << text;
  check(bool(stream), "Cannot write fixture " + path.string());
}
using SpecOwner = std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)>;
struct LogScope {
  LogScope() : previous(mju_setLogHandler(capture_log)) {}
  ~LogScope() { mju_setLogHandler(previous); }
  mjfLogHandler previous;
};
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  LogScope logging;
  const fs::path directory = fs::absolute(argv[1]);
  fs::create_directories(directory);
  const auto cwd = fs::current_path();
  const auto texture = directory / "texture.png";
  std::vector<unsigned char> pixels(4 * 4 * 4, 255);
  check(lodepng::encode(texture.string(), pixels, 4, 4) == 0, "PNG generation");
  const std::string textured = R"(<mujoco>
    <compiler passthrough="textures"/>
    <asset><texture name="texture" type="2d" file="texture.png"/>
      <material name="material" texture="texture"/></asset>
    <worldbody><geom type="sphere" size=".1" material="material"/></worldbody>
  </mujoco>)";
  write(directory / "model.xml", textured);
  std::string error;
  auto embedded = romujoco::Simulation::load((directory / "model.xml").string(), error);
  check(embedded && error.empty(), "Textured XML: " + error);
  check(embedded->model().tex_adr[0] >= 0 && embedded->model().ntexdata > 0,
        "load must embed by-reference texture");
  char diagnostic[2048]{};
  SpecOwner spec(
      mj_parse((directory / "model.xml").c_str(), nullptr, nullptr, diagnostic, sizeof(diagnostic)),
      mj_deleteSpec);
  check(bool(spec), diagnostic);
  romujoco::mjModelPtr native(mj_compile(spec.get(), nullptr));
  check(native && native->tex_adr[0] < 0, "Native reference fixture");
  auto* original = native.get();
  auto supplied = romujoco::Simulation::from_model(native, error);
  check(supplied && !native && &supplied->model() == original && supplied->model().tex_adr[0] < 0,
        "from_model must not embed/copy caller model");
  mj_saveModel(&supplied->model(), (directory / "reference.mjb").c_str(), nullptr, 0);
  auto binary = romujoco::Simulation::load((directory / "reference.mjb").string(), error);
  check(binary && binary->model().tex_adr[0] >= 0, "MJB texture embedding: " + error);
  check(mj_encode(spec.get(), &supplied->model(), (directory / "archive.mjz").c_str(), nullptr,
                  nullptr, diagnostic, sizeof(diagnostic)) > 0,
        diagnostic);
  fs::copy_file(directory / "archive.mjz", directory / "archive.zip",
                fs::copy_options::overwrite_existing);
  mj_saveModel(&embedded->model(), (directory / "embedded.mjb").c_str(), nullptr, 0);
  fs::remove(texture);
  fs::remove(directory / "model.xml");
  for (const char* filename : {"archive.mjz", "archive.zip", "embedded.mjb"}) {
    auto loaded = romujoco::Simulation::load((directory / filename).string(), error);
    check(loaded && error.empty() && loaded->model().ntexdata > 0,
          std::string(filename) + ": " + error);
    loaded->step();
  }
  check(
      !romujoco::Simulation::load((directory / "reference.mjb").string(), error) && !error.empty(),
      "Missing by-reference MJB resource must fail");

  write(directory / "model.urdf", R"(<robot name="single_joint">
    <link name="base"/><link name="moving">
      <inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>
      <collision><geometry><sphere radius="0.1"/></geometry></collision>
    </link><joint name="joint" type="continuous"><parent link="base"/>
      <child link="moving"/><axis xyz="0 0 1"/></joint></robot>)");
  auto urdf = romujoco::Simulation::load((directory / "model.urdf").string(), error);
  check(urdf && urdf->model().nq == 1, "URDF: " + error);
  write(directory / "warning.xml", R"(<mujoco><worldbody><body name="parent">
    <geom size="1"/><flexcomp name="grid" type="grid" count="3 3 1"
    spacing=".1 .1 .1" dim="2" radius=".01"/>
  </body></worldbody></mujoco>)");
  warnings.clear();
  auto warned = romujoco::Simulation::load((directory / "warning.xml").string(), error);
  check(warned && error.empty(), "Compile warning remains success: " + error);
  check(std::any_of(
            warnings.begin(), warnings.end(),
            [](const auto& warning) { return warning.find("not rigid") != std::string::npos; }),
        "Compiler warnings must reach native logging");
  write(directory / "invalid.xml", "<mujoco><worldbody>");
  write(directory / "compile.xml", "<mujoco><worldbody><geom size='-1'/></worldbody></mujoco>");
  write(directory / "missing.xml", textured);
  write(directory / "empty.urdf", "<robot/>");
  check(bool(romujoco::Simulation::load((directory / "empty.urdf").string(), error)),
        "Native parser accepts an empty robot");
  write(directory / "invalid.urdf", "<robot><link>");
  write(directory / "invalid.mjb", "not an MJB");
  write(directory / "invalid.mjz", "not a ZIP");
  write(directory / "invalid.zip", "not a ZIP");
  for (const char* filename : {"invalid.xml", "compile.xml", "missing.xml", "invalid.urdf",
                               "invalid.mjb", "invalid.mjz", "invalid.zip", "absent.xml"}) {
    error = "stale";
    check(!romujoco::Simulation::load((directory / filename).string(), error) && !error.empty() &&
              error != "stale",
          std::string("Expected diagnostic: ") + filename);
  }
  check(fs::current_path() == cwd, "Loader must preserve cwd");
  std::cout
      << "XML/URDF/MJZ/ZIP/MJB, hermetic textures, caller resources, warnings and failures PASS\n";
}
