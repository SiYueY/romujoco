// Test-only process driver. Every SDK call stays on the application owner;
// requests/WS are exercised externally through the real public transport.
#include <romujoco/viewer/web.hpp>

#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
  using Web = romujoco::viewer::Web;
  if (argc != 5) return 1;
  std::string error;
  std::unique_ptr<romujoco::Simulation> simulation;
  if (std::string(argv[4]) == "reference") {
    char diagnostic[2048]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(mj_parse(argv[1], nullptr, nullptr, diagnostic, sizeof(diagnostic)), mj_deleteSpec);
    if (!spec) throw std::runtime_error(diagnostic);
    romujoco::mjModelPtr model(mj_compile(spec.get(), nullptr));
    simulation = romujoco::Simulation::from_model(model, error);
  } else simulation = romujoco::Simulation::load(argv[1], error);
  if (!simulation) throw std::runtime_error(error);
  Web::Config config; config.assets_directory = argv[2]; config.port = static_cast<std::uint16_t>(std::stoi(argv[3]));
  auto web = Web::start(*simulation, config, error);
  if (!web) throw std::runtime_error(error);
  const auto status = [&](bool ok) {
    std::cout << "RESULT {\"ok\":" << (ok ? "true" : "false") << ",\"state\":" << static_cast<int>(web->state())
              << ",\"time\":" << std::setprecision(17) << simulation->time()
              << ",\"nq\":" << simulation->model().nq << ",\"nv\":" << simulation->model().nv
              << ",\"physics_values\":" << mj_stateSize(&simulation->model(), mjSTATE_INTEGRATION)
              << ",\"texture_address\":" << (simulation->model().ntex ? simulation->model().tex_adr[0] : 0)
              << ",\"has_error\":" << (web->last_error().empty() ? "false" : "true") << "}" << std::endl;
  };
  status(true);
  for (std::string line; std::getline(std::cin, line);) {
    bool ok = true;
    if (line == "step") { simulation->step(); simulation->forward(); ok = web->publish(); }
    else if (line == "publish") ok = web->publish();
    else if (line == "restart") ok = web->restart_model(error);
    else if (line == "change") { simulation->model().opt.timestep *= .5; ok = web->restart_model(error); }
    else if (line == "bad") {
      auto& model = simulation->model();
      if (!model.ntex || !model.nmesh || model.mesh_pathadr[0] < 0) throw std::runtime_error("Fixture has no asset failure case");
      const auto address = model.tex_adr[0];
      const auto path = model.tex_pathadr[0];
      model.tex_adr[0] = -1; model.tex_pathadr[0] = model.mesh_pathadr[0];
      ok = web->restart_model(error);
      model.tex_adr[0] = address; model.tex_pathadr[0] = path;
    } else if (line.compare(0, 7, "decode ") == 0) {
      romujoco::mjModelPtr decoded(mj_loadModel(line.substr(7).c_str(), nullptr));
      ok = decoded && decoded->nq == simulation->model().nq && decoded->nv == simulation->model().nv;
      if (decoded) {
        for (int i = 0; i < decoded->ntex; ++i) ok = ok && decoded->tex_adr[i] >= 0;
      }
    } else if (line == "stop") { web->stop(); status(true); return 0; }
    else if (line != "status") throw std::runtime_error("Unknown test command");
    status(ok);
  }
  web->stop();
}
