#include <romujoco/viewer/web_viewer.hpp>

#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
  if (argc != 4) {
    return 1;
  }
  mj_loadPluginLibrary(argv[1]);
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[2], error);
  if (!simulation || simulation->model().nplugin == 0) {
    throw std::runtime_error("Native cable fixture: " + error);
  }
  simulation->step();
  const auto time = simulation->time();
  romujoco::viewer::WebViewer::Config config;
  config.assets_directory = argv[3];
  auto web = romujoco::viewer::WebViewer::start(*simulation, config, error);
  if (web || error.find("plugin") == std::string::npos) {
    throw std::runtime_error("Unsupported official WASM plugin model accepted");
  }
  simulation->step();
  if (simulation->time() <= time) {
    throw std::runtime_error("Rejected Web destroyed native physics");
  }
  std::cout << "Actual native elasticity plugin steps; fixed official Web client rejects "
               "unsupported model: "
            << error << '\n';
}
