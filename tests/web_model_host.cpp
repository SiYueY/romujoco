// Test-only process driver. Every SDK call stays on the application owner;
// requests/WS are exercised externally through the real public transport.
#include <romujoco/stepper.hpp>
#include <romujoco/viewer/web_viewer.hpp>

#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
  using Web = romujoco::viewer::WebViewer;
  if (argc != 5) {
    return 1;
  }
  std::string error;
  std::unique_ptr<romujoco::Simulation> simulation;
  if (std::string(argv[4]) == "reference") {
    char diagnostic[2048]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parse(argv[1], nullptr, nullptr, diagnostic, sizeof(diagnostic)), mj_deleteSpec);
    if (!spec) {
      throw std::runtime_error(diagnostic);
    }
    romujoco::mjModelPtr model(mj_compile(spec.get(), nullptr));
    simulation = romujoco::Simulation::from_model(model, error);
  } else {
    simulation = romujoco::Simulation::load(argv[1], error);
  }
  if (!simulation) {
    throw std::runtime_error(error);
  }
  Web::Config config;
  config.assets_directory = argv[2];
  config.port = static_cast<std::uint16_t>(std::stoi(argv[3]));
  auto web = Web::start(*simulation, config, error);
  if (!web) {
    throw std::runtime_error(error);
  }
  romujoco::Stepper stepper;
  stepper.set_paced(false);
  stepper.pause();
  Web::ControlRequest claimed;
  int boundaries = 0, advances = 0, resets = 0, pre_steps = 0;
  const auto execute_boundary = [&] {
    ++boundaries;
    if (claimed.run == Web::RunIntent::kRun) {
      stepper.resume();
    }
    if (claimed.run == Web::RunIntent::kPause) {
      stepper.pause();
    }
    if (claimed.event == Web::Event::kReset) {
      simulation->reset();
      stepper.resync(*simulation);
      ++resets;
    } else {
      if (claimed.event == Web::Event::kSingleStep) {
        stepper.pause();
        stepper.request_single_step();
      }
      if (stepper.step_due(*simulation)) {
        ++pre_steps;
        if (simulation->model().nu) {
          simulation->data().ctrl[0] = 1;
        }
        const auto outcome = stepper.advance(*simulation);
        if (outcome == romujoco::Stepper::Status::kOk) {
          ++advances;
        } else if (outcome != romujoco::Stepper::Status::kPaused &&
                   outcome != romujoco::Stepper::Status::kNotDue) {
          stepper.pause();
        }
      }
    }
    simulation->forward();
    web->publish();
  };
  const auto status = [&](bool ok) {
    std::cout << "RESULT {\"ok\":" << (ok ? "true" : "false")
              << ",\"state\":" << static_cast<int>(web->state())
              << ",\"time\":" << std::setprecision(17) << simulation->time()
              << ",\"qpos0\":" << (simulation->model().nq ? simulation->data().qpos[0] : 0)
              << ",\"paused\":" << (stepper.is_paused() ? "true" : "false")
              << ",\"claimed_run\":" << static_cast<int>(claimed.run)
              << ",\"claimed_event\":" << static_cast<int>(claimed.event)
              << ",\"boundaries\":" << boundaries << ",\"advances\":" << advances
              << ",\"resets\":" << resets << ",\"pre_steps\":" << pre_steps
              << ",\"nq\":" << simulation->model().nq << ",\"nv\":" << simulation->model().nv
              << ",\"physics_values\":" << mj_stateSize(&simulation->model(), mjSTATE_INTEGRATION)
              << ",\"texture_address\":"
              << (simulation->model().ntex ? simulation->model().tex_adr[0] : 0)
              << ",\"has_error\":" << (web->last_error().empty() ? "false" : "true") << "}"
              << std::endl;
  };
  status(true);
  for (std::string line; std::getline(std::cin, line);) {
    bool ok = true;
    if (line == "boundary" || line == "claim_boundary") {
      claimed = web->poll_control();
      if (line == "claim_boundary") {
        status(true);
        if (!std::getline(std::cin, line) || line != "finish_boundary") {
          throw std::runtime_error("Incomplete test boundary");
        }
      }
      execute_boundary();
    } else if (line == "jump") {
      if (simulation->model().nq != 1) {
        throw std::runtime_error("Visual jump requires scalar fixture");
      }
      simulation->data().qpos[0] = simulation->data().qpos[0] == 0 ? .5 : 0;
      simulation->forward();
      ok = web->publish();
    } else if (line == "step") {
      simulation->step();
      simulation->forward();
      ok = web->publish();
    } else if (line == "publish") {
      ok = web->publish();
    } else if (line == "restart") {
      ok = web->refresh_model(error);
    } else if (line == "change") {
      simulation->model().opt.timestep *= .5;
      ok = web->refresh_model(error);
    } else if (line == "bad") {
      auto& model = simulation->model();
      if (!model.ntex || !model.nmesh || model.mesh_pathadr[0] < 0) {
        throw std::runtime_error("Fixture has no asset failure case");
      }
      const auto address = model.tex_adr[0];
      const auto path = model.tex_pathadr[0];
      model.tex_adr[0] = -1;
      model.tex_pathadr[0] = model.mesh_pathadr[0];
      ok = web->refresh_model(error);
      model.tex_adr[0] = address;
      model.tex_pathadr[0] = path;
    } else if (line.compare(0, 7, "decode ") == 0) {
      romujoco::mjModelPtr decoded(mj_loadModel(line.substr(7).c_str(), nullptr));
      ok =
          decoded && decoded->nq == simulation->model().nq && decoded->nv == simulation->model().nv;
      if (decoded) {
        for (int i = 0; i < decoded->ntex; ++i) {
          ok = ok && decoded->tex_adr[i] >= 0;
        }
      }
    } else if (line == "stop" || line == "stop_check") {
      web->stop();
      if (line == "stop_check") {
        const auto pending = web->poll_control();
        const auto time = simulation->time();
        simulation->step();
        ok = pending.run == Web::RunIntent::kNone && pending.event == Web::Event::kNone &&
             simulation->time() > time;
      }
      status(ok);
      return ok ? 0 : 1;
    } else if (line != "status") {
      throw std::runtime_error("Unknown test command");
    }
    status(ok);
  }
  web->stop();
}
