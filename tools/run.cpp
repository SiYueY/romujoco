#include <romujoco/stepper.hpp>
#include <romujoco/viewer/simulate_viewer.hpp>
#include <romujoco/viewer/web_viewer.hpp>

#include "initial_state.hpp"
#include "plugin_directory.hpp"

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using romujoco::Simulation;
using romujoco::Stepper;
using romujoco::viewer::SimulateViewer;
using romujoco::viewer::WebViewer;

std::atomic_bool interrupted{false};
static_assert(std::atomic_bool::is_always_lock_free);
void interrupt(int) {
  interrupted.store(true, std::memory_order_relaxed);
}
int usage(int status) {
  std::cerr << "Usage: romujoco-run MODEL [--keyframe NAME] [--mode headless|native|web]"
               " [--steps N] [--seconds N] [--port N]\n"
               "Headless defaults to 1000 unpaced steps; Native is paced; Web starts paused.\n"
               "No robot controller is generated. Commands retain the native actuator semantics.\n";
  return status;
}
int positive(std::string_view text) {
  int value = 0;
  const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
  if (result.ec != std::errc{} || result.ptr != text.data() + text.size() || value <= 0) {
    throw std::invalid_argument("Expected positive integer: " + std::string(text));
  }
  return value;
}
enum class Mode { kHeadless, kNative, kWeb };

struct Options {
  Mode mode = Mode::kHeadless;
  std::string keyframe;
  int steps = 0, seconds = 0, port = 8080;
};

bool valid(const Simulation& sim) {
  return romujoco::detail::validate_scalar_qpos(sim.model(), sim.data().qpos, "initial qpos");
}

bool reset(Simulation& sim, const Options& o) {
  if (o.keyframe.empty()) {
    sim.reset();
  } else if (!sim.reset(o.keyframe)) {
    std::cerr << "Unknown keyframe: " << o.keyframe << '\n';
    romujoco::detail::print_keyframes(sim.model());
    return false;
  }
  if (!valid(sim)) {
    romujoco::detail::print_keyframes(sim.model());
    return false;
  }
  return true;
}

void run(Simulation& sim, const Options& o, SimulateViewer* native, WebViewer* web,
         const std::atomic_bool& ui_done) {
  if (native) {
    const auto deadline = Clock::now() + 15s;
    while (!native->is_ready() && !ui_done && !interrupted && Clock::now() < deadline) {
      std::this_thread::sleep_for(5ms);
    }
    if (ui_done || interrupted) {
      return;
    }
    if (!native->is_ready()) {
      throw std::runtime_error("Native readiness timeout");
    }
  }
  Stepper stepper;
  stepper.set_paced(o.mode != Mode::kHeadless);
  if (web) {
    stepper.pause();
  }
  auto next = Clock::now();
  const auto start = next;
  std::uint64_t steps = 0, resets = 0;
  while (!interrupted && !ui_done && (!native || native->is_running()) &&
         (!o.steps || steps < static_cast<std::uint64_t>(o.steps)) &&
         (!o.seconds || Clock::now() - start < std::chrono::seconds(o.seconds))) {
    bool reset_this_tick = false;
    if (web) {
      const auto command = web->poll_control();
      if (command.run == WebViewer::RunIntent::kRun) {
        stepper.resume();
      }
      if (command.run == WebViewer::RunIntent::kPause) {
        stepper.pause();
      }
      if (command.event == WebViewer::Event::kReset) {
        if (!reset(sim, o)) {
          throw std::runtime_error("Invalid selected reset state");
        }
        stepper.resync(sim);
        reset_this_tick = true;
        ++resets;
      } else if (command.event == WebViewer::Event::kSingleStep) {
        stepper.pause();
        stepper.request_single_step();
      }
      if (command.run != WebViewer::RunIntent::kNone || command.event != WebViewer::Event::kNone) {
        std::cout << "control run=" << static_cast<int>(command.run)
                  << " event=" << static_cast<int>(command.event) << " time=" << sim.time()
                  << " paused=" << stepper.is_paused() << std::endl;
      }
    }
    if (native && Clock::now() >= next) {
      sim.forward();
      bool state_reset = false, model_changed = false;
      if (!native->sync(state_reset, model_changed)) {
        if (!native->is_running()) {
          break;
        }
        throw std::runtime_error("Native sync did not complete");
      }
      sim.forward();
      if (state_reset) {
        if (!valid(sim)) {
          throw std::runtime_error(
              "UI reset outside initial limits; restart with a valid keyframe");
        }
        stepper.resync(sim);
        ++resets;
      }
      if (model_changed) {
        stepper.resync(sim);
      }
      next = Clock::now() + 33ms;
    }
    if (!reset_this_tick && stepper.step_due(sim)) {
      if (stepper.advance(sim) != Stepper::Status::kOk) {
        throw std::runtime_error("Physics fault; inspect the model and restore a valid state");
      }
      ++steps;
    }
    if (web && Clock::now() >= next) {
      if (!web->publish()) {
        throw std::runtime_error(web->last_error());
      }
      next = Clock::now() + 33ms;
    }
    if (o.mode != Mode::kHeadless) {
      std::this_thread::sleep_until(
          std::min({stepper.next_step_deadline(sim), next, Clock::now() + 5ms}));
    }
  }
  std::cout << "summary steps=" << steps << " resets=" << resets << " time=" << sim.time()
            << " paused=" << stepper.is_paused() << std::endl;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::string_view(argv[1]) == "--help") {
    return usage(0);
  }
  if (argc < 2) {
    return usage(2);
  }
  try {
    Options o;
    for (int i = 2; i < argc; ++i) {
      const std::string_view key = argv[i];
      if (++i == argc) {
        return usage(2);
      }
      const std::string_view value = argv[i];
      if (key == "--keyframe" && !value.empty()) {
        o.keyframe = value;
      } else if (key == "--mode" && (value == "headless" || value == "native" || value == "web")) {
        o.mode = value == "native" ? Mode::kNative : value == "web" ? Mode::kWeb : Mode::kHeadless;
      } else if (key == "--steps") {
        o.steps = positive(value);
      } else if (key == "--seconds") {
        o.seconds = positive(value);
      } else if (key == "--port") {
        o.port = positive(value);
      } else {
        return usage(2);
      }
    }
    if (o.port > 65535) {
      return usage(2);
    }
    if (o.mode == Mode::kHeadless && !o.steps && !o.seconds) {
      o.steps = 1000;
    }
    romujoco::tool::load_bundled_plugins();
    std::string error;
    auto simulation = Simulation::load(argv[1], error);
    if (!simulation) {
      throw std::runtime_error(error);
    }
    if (!reset(*simulation, o)) {
      return 1;
    }
    if (std::signal(SIGINT, interrupt) == SIG_ERR || std::signal(SIGTERM, interrupt) == SIG_ERR) {
      throw std::runtime_error("Cannot install shutdown handlers");
    }
    std::atomic_bool ui_done{false};
    if (o.mode == Mode::kNative) {
      auto native = SimulateViewer::attach(*simulation, "RoMuJoCo", error);
      if (!native) {
        throw std::runtime_error(error);
      }
      std::exception_ptr failure;
      std::thread writer([&] {
        try {
          run(*simulation, o, native.get(), nullptr, ui_done);
        } catch (...) {
          failure = std::current_exception();
        }
        native->request_close();
      });
      try {
        native->render_loop();
      } catch (...) {
        ui_done = true;
        native->request_close();
        writer.join();
        throw;
      }
      ui_done = true;
      writer.join();
      native.reset();
      if (failure) {
        std::rethrow_exception(failure);
      }
    } else if (o.mode == Mode::kWeb) {
      WebViewer::Config config;
      config.port = static_cast<std::uint16_t>(o.port);
      auto web = WebViewer::start(*simulation, config, error);
      if (!web) {
        throw std::runtime_error(error);
      }
      std::cout << "ready url=" << web->url() << std::endl;
      run(*simulation, o, nullptr, web.get(), ui_done);
      web->stop();
    } else {
      run(*simulation, o, nullptr, nullptr, ui_done);
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
}
