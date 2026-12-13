#include <romujoco/stepper.hpp>
#include <romujoco/viewer/web_viewer.hpp>
#include "controller.hpp"

#include <sys/resource.h>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <csignal>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <string_view>
#include <thread>

namespace {
std::atomic_bool interrupted{false};
static_assert(std::atomic_bool::is_always_lock_free);
void interrupt(int) {
  interrupted.store(true, std::memory_order_relaxed);
}
bool number(std::string_view text, int& value) {
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value);
  return !text.empty() && parsed.ec == std::errc{} && parsed.ptr == text.data() + text.size();
}
}  // namespace

int main(int argc, char** argv) {
  using Web = romujoco::viewer::WebViewer;
  using Clock = std::chrono::steady_clock;
  Web::Config config;
  int rate = 30, seconds = 0;
  bool trace = false;
  const auto usage = [] {
    std::cerr << "Usage: g1_web MODEL [--assets DIR] [--port 1..65535] [--rate 30|60] [--seconds "
                 "1..86400] [--trace]\n";
    return 1;
  };
  if (argc < 2) {
    return usage();
  }
  for (int i = 2; i < argc; ++i) {
    const std::string_view option(argv[i]);
    if (option == "--trace") {
      trace = true;
      continue;
    }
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
      } else if (option == "--rate" && (value == 30 || value == 60)) {
        rate = value;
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
    const auto bootstrap_start = Clock::now();
    auto web = Web::start(*simulation, config, error);
    if (!web) {
      std::cerr << error << '\n';
      return 1;
    }
    const auto bootstrap_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - bootstrap_start).count();
    if (std::signal(SIGINT, interrupt) == SIG_ERR || std::signal(SIGTERM, interrupt) == SIG_ERR) {
      std::cerr << "Cannot register application exit signals\n";
      return 1;
    }
    std::cout << std::setprecision(17) << "G1 web ready url=" << web->url() << " rate=" << rate
              << " bootstrap_ms=" << bootstrap_ms << std::endl;
    int steps = 0, resets = 0, publications = 0;
    double capture_seconds = 0, max_capture_seconds = 0;
    const auto period =
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / rate));
    const auto begin = Clock::now();
    const auto cpu_begin = std::clock();
    auto next_publish = begin;
    while (!interrupted.load(std::memory_order_relaxed) &&
           (!seconds || Clock::now() - begin < std::chrono::seconds(seconds))) {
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
        ++resets;
      } else {
        if (command.event == Web::Event::kSingleStep) {
          stepper.pause();
          stepper.request_single_step();
        }
        if (stepper.step_due(*simulation)) {
          if (!controller.update() ||
              stepper.advance(*simulation) != romujoco::Stepper::Status::kOk) {
            std::cerr << "Physics fault; restore state/controller/timing before resume\n";
            return 1;
          }
          ++steps;
        }
      }
      if (command.run != Web::RunIntent::kNone || command.event != Web::Event::kNone) {
        std::cout << "G1 web control run=" << static_cast<int>(command.run)
                  << " event=" << static_cast<int>(command.event) << " steps=" << steps
                  << " resets=" << resets << " time=" << simulation->time()
                  << " paused=" << stepper.is_paused() << std::endl;
      }
      if (Clock::now() >= next_publish) {
        const auto capture_start = Clock::now();
        if (!web->publish()) {
          std::cerr << web->last_error() << '\n';
          return 1;
        }
        const auto capture_end = Clock::now();
        const auto cost = std::chrono::duration<double>(capture_end - capture_start).count();
        capture_seconds += cost;
        max_capture_seconds = std::max(max_capture_seconds, cost);
        ++publications;
        if (trace) {
          // Application diagnostics only: no extra payload tags or SDK API.
          std::cout << "G1 web capture sequence=" << publications << " time=" << simulation->time()
                    << " begin_wall="
                    << std::chrono::duration<double>(capture_start.time_since_epoch()).count()
                    << " wall="
                    << std::chrono::duration<double>(capture_end.time_since_epoch()).count()
                    << std::endl;
        }
        next_publish += period;
        if (next_publish <= capture_end) {
          next_publish = capture_end + period;
        }
      }
      std::this_thread::sleep_until(std::min({stepper.next_step_deadline(*simulation), next_publish,
                                              Clock::now() + std::chrono::milliseconds(5)}));
    }
    web->stop();  // Browser closure does not stop physics; application exit does.
    rusage resources{};
    if (getrusage(RUSAGE_SELF, &resources)) {
      std::cerr << "Cannot read process resource diagnostics\n";
      return 1;
    }
    const auto wall = std::chrono::duration<double>(Clock::now() - begin).count();
    std::cout << "G1 web summary steps=" << steps << " resets=" << resets
              << " time=" << simulation->time() << " publications=" << publications
              << " rate=" << rate << " wall_s=" << wall
              << " cpu_s=" << double(std::clock() - cpu_begin) / CLOCKS_PER_SEC
              << " capture_avg_us=" << (publications ? 1e6 * capture_seconds / publications : 0)
              << " capture_max_us=" << 1e6 * max_capture_seconds
              << " peak_rss_kb=" << resources.ru_maxrss << std::endl;
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
