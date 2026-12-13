#include <romujoco/stepper.hpp>
#include <romujoco/viewer/simulate_viewer.hpp>
#include <romujoco/viewer/web_viewer.hpp>
#include "unitree_g1/controller.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <thread>

namespace {
std::atomic_bool interrupted{false};
static_assert(std::atomic_bool::is_always_lock_free);
void interrupt(int) {
  interrupted.store(true, std::memory_order_relaxed);
}
bool number(std::string_view text, int& value) {
  const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
  return !text.empty() && result.ec == std::errc{} && result.ptr == text.data() + text.size();
}
}  // namespace

int main(int argc, char** argv) {
  using Clock = std::chrono::steady_clock;
  using Web = romujoco::viewer::WebViewer;
  Web::Config config;
  int seconds = 0;
  const auto usage = [] {
    std::cerr
        << "Usage: multi_viewer G1_MODEL [--assets DIR] [--port 1..65535] [--seconds 1..86400]\n";
    return 1;
  };
  if (argc < 2) {
    return usage();
  }
  for (int i = 2; i < argc; ++i) {
    const std::string_view option(argv[i]);
    if (++i == argc) {
      return usage();
    }
    if (option == "--assets") {
      config.assets_directory = argv[i];
    } else {
      int value = 0;
      if (!number(argv[i], value)) {
        return usage();
      }
      if (option == "--port" && value > 0 && value <= 65535) {
        config.port = static_cast<std::uint16_t>(value);
      } else if (option == "--seconds" && value > 0 && value <= 86400) {
        seconds = value;
      } else {
        return usage();
      }
    }
  }
  try {
    std::string error;
    auto simulation = romujoco::Simulation::load(argv[1], error);
    if (!simulation) {
      std::cerr << error << '\n';
      return 1;
    }
    if (!simulation->reset("stand")) {
      std::cerr << "G1 stand keyframe missing\n";
      return 1;
    }
    example::G1Controller controller(*simulation);
    romujoco::Stepper stepper;
    stepper.pause();
    const auto pelvis = simulation->model_info().body("pelvis");
    auto web = Web::start(*simulation, config, error);
    if (!web) {
      std::cerr << error << '\n';
      return 1;
    }
    // Web's network thread owns bytes/sockets, never MuJoCo. All MuJoCo calls
    // are quiescent during Native creation/start and final timer restoration.
    auto native = romujoco::viewer::SimulateViewer::attach(*simulation, "G1 Native + Web", error);
    if (!native) {
      std::cerr << error << '\n';
      return 1;
    }
    if (std::signal(SIGINT, interrupt) == SIG_ERR || std::signal(SIGTERM, interrupt) == SIG_ERR) {
      return 1;
    }
    const auto begin = Clock::now();
    auto next_sync = begin, next_publish = begin;
    std::array<mjtNum, 6> ui_wrench{};
    int steps = 0, syncs = 0, publications = 0, restarts = 0, resets = 0;
    std::atomic_bool ui_done{false};
    std::atomic_int failure{0};
    const auto active = [&] {
      return !interrupted.load(std::memory_order_relaxed) && !failure.load() &&
             (!seconds || Clock::now() - begin < std::chrono::seconds(seconds));
    };
    // Called only by the current sole application writer. Ownership transfers
    // to main only after the UI writer is joined and Native is destroyed.
    const auto boundary = [&] {
      const auto now = Clock::now();
      if (native && now >= next_sync) {
        simulation->forward();
        bool state_reset = false;
        bool model_properties_changed = false;
        const bool synced = native->sync(state_reset, model_properties_changed, false);
        ++syncs;
        if (synced) {
          simulation->forward();
        }
        const auto wrench = pelvis.xfrc_applied(simulation->data());
        std::copy(wrench.begin(), wrench.end(), ui_wrench.begin());
        if (state_reset) {
          stepper.resync(*simulation);
          controller.reset();
          next_publish = Clock::now();
          ++resets;
        }
        if (model_properties_changed) {
          if (!web->refresh_model(error)) {
            throw std::runtime_error(error);
          }
          ++restarts;
          std::cout << "Native model changed; rebuilt Web generation" << std::endl;
        }
        next_sync = Clock::now() + std::chrono::milliseconds(20);
      }
      const auto command = web->poll_control();
      if (command.run == Web::RunIntent::kRun) {
        stepper.resume();
      }
      if (command.run == Web::RunIntent::kPause) {
        stepper.pause();
      }
      if (command.event == Web::Event::kReset) {
        simulation->reset();
        stepper.resync(*simulation);
        controller.reset();
        ui_wrench.fill(0);
        ++resets;
      } else {
        if (command.event == Web::Event::kSingleStep) {
          stepper.pause();
          stepper.request_single_step();
        }
        if (stepper.step_due(*simulation)) {
          auto wrench = pelvis.xfrc_applied(simulation->data());
          std::copy(ui_wrench.begin(), ui_wrench.end(), wrench.begin());
          wrench[0] += 1;  // Reapply application force after each Native Sync.
          if (!controller.update() ||
              stepper.advance(*simulation) != romujoco::Stepper::Status::kOk) {
            throw std::runtime_error(
                "Physics fault; restore state/controller/timing before resume");
          }
          ++steps;
        }
      }
      if (Clock::now() >= next_publish) {
        if (!web->publish()) {
          throw std::runtime_error(web->last_error());
        }
        ++publications;
        next_publish = Clock::now() + std::chrono::milliseconds(33);
      }
      std::this_thread::sleep_until(std::min({stepper.next_step_deadline(*simulation), next_publish,
                                              native ? next_sync : Clock::time_point::max(),
                                              Clock::now() + std::chrono::milliseconds(5)}));
    };
    std::cout << "G1 multi ready url=" << web->url() << " initial_paused=1" << std::endl;
    std::thread writer([&] {
      try {
        const auto startup_deadline = Clock::now() + std::chrono::seconds(15);
        while (!native->is_ready() && !ui_done.load() && active() &&
               Clock::now() < startup_deadline) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (!native->is_ready()) {
          if (!active() || ui_done.load()) {
            native->request_close();
            return;
          }
          throw std::runtime_error("Native startup exited or timed out");
        }
        std::cout << "G1 multi Native ready" << std::endl;
        while (active() && !ui_done.load() && native->is_running()) {
          boundary();
        }
      } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        failure.store(1);
      }
      native->request_close();
    });
    try {
      native->render_loop();
    } catch (...) {
      ui_done.store(true);
      native->request_close();
      writer.join();
      throw;
    }
    ui_done.store(true);
    writer.join();
    native.reset();  // Globally quiescent: restore process timer before stepping again.
    ui_wrench.fill(0);
    if (active()) {
      std::cout << "Native closed; continuing Web with the same Simulation" << std::endl;
    }
    while (active()) {
      boundary();
    }
    web->stop();
    std::cout << "G1 multi summary steps=" << steps << " time=" << simulation->time()
              << " native_syncs=" << syncs << " publications=" << publications
              << " restarts=" << restarts << " resets=" << resets << std::endl;
    return failure.load();
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
