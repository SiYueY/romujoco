// Test-only owner/real-UI driver. No private adapter/session fields are used.
#include <romujoco/stepper.hpp>
#include <romujoco/viewer/simulate_viewer.hpp>
#include <romujoco/viewer/web_viewer.hpp>

#define GLFW_EXPOSE_NATIVE_X11
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#undef Status
#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include "sync_helper.hpp"

namespace {
void check(bool value, const std::string& message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
mjtNum timer() {
  return 123;
}
void key(Display* display, Window window, KeySym symbol, unsigned int modifiers = 0) {
  XSetInputFocus(display, window, RevertToParent, CurrentTime);
  XEvent event{};
  event.xkey.display = display;
  event.xkey.window = window;
  event.xkey.root = DefaultRootWindow(display);
  event.xkey.same_screen = True;
  const auto emit = [&](KeySym code, bool press, unsigned int state) {
    event.xkey.keycode = XKeysymToKeycode(display, code);
    event.xkey.state = state;
    event.type = press ? KeyPress : KeyRelease;
    XSendEvent(display, window, True, press ? KeyPressMask : KeyReleaseMask, &event);
  };
  if (modifiers & Mod1Mask) {
    emit(XK_Alt_L, true, 0);
  }
  emit(symbol, true, modifiers);
  emit(symbol, false, modifiers);
  if (modifiers & Mod1Mask) {
    emit(XK_Alt_L, false, modifiers);
  }
  XFlush(display);
}
void click(Display* display, Window window, int x, int y) {
  XWarpPointer(display, None, window, 0, 0, 0, 0, x, y);
  XEvent event{};
  event.xbutton.display = display;
  event.xbutton.window = window;
  event.xbutton.root = DefaultRootWindow(display);
  event.xbutton.same_screen = True;
  event.xbutton.x = x;
  event.xbutton.y = y;
  event.xbutton.button = Button1;
  event.type = ButtonPress;
  XSendEvent(display, window, True, ButtonPressMask, &event);
  event.type = ButtonRelease;
  event.xbutton.state = Button1Mask;
  XSendEvent(display, window, True, ButtonReleaseMask, &event);
  XFlush(display);
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
}
}  // namespace
int main(int argc, char** argv) {
  using Clock = std::chrono::steady_clock;
  using Web = romujoco::viewer::WebViewer;
  check(argc == 5, "usage: native_web_host model assets port mode");
  check(XInitThreads(), "X11 thread initialization");
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error);
  const auto original_timer = mjcb_time;
  mjcb_time = timer;
  Web::Config config;
  config.assets_directory = argv[2];
  config.port = static_cast<std::uint16_t>(std::stoi(argv[3]));
  auto web = Web::start(*simulation, config, error);
  check(bool(web), error);
  auto native =
      romujoco::viewer::SimulateViewer::attach(*simulation, "Native + Web qualification", error);
  check(bool(native), error);
  auto* window = glfwGetCurrentContext();
  check(window, "Actual Native GLFW context");
  const Window xid = glfwGetX11Window(window);
  romujoco::Stepper stepper;
  stepper.pause();
  stepper.set_paced(false);
  int syncs = 0, restarts = 0, resets = 0, advances = 0;
  bool model_changed = false, reset_changed = false, force_cleared = false;
  bool finish = false;
  std::atomic_bool ui_done{false};
  std::atomic_int failure{0};
  const auto status = [&] {
    std::cout << std::setprecision(17)
              << "RESULT {\"ok\":true,\"state\":" << static_cast<int>(web->state())
              << ",\"time\":" << simulation->time()
              << ",\"timestep\":" << simulation->model().opt.timestep
              << ",\"qpos0\":" << simulation->data().qpos[0]
              << ",\"qvel0\":" << simulation->data().qvel[0]
              << ",\"force\":" << simulation->data().xfrc_applied[6]
              << ",\"force_cleared\":" << (force_cleared ? "true" : "false")
              << ",\"native_active\":" << (native && native->is_running() ? "true" : "false")
              << ",\"timer_restored\":" << (mjcb_time == timer ? "true" : "false")
              << ",\"model_changed\":" << (model_changed ? "true" : "false")
              << ",\"reset_changed\":" << (reset_changed ? "true" : "false")
              << ",\"syncs\":" << syncs << ",\"restarts\":" << restarts << ",\"resets\":" << resets
              << ",\"advances\":" << advances
              << ",\"paused\":" << (stepper.is_paused() ? "true" : "false") << "}" << std::endl;
  };
  const auto sync = [&] {
    model_changed = reset_changed = false;
    if (!native) {
      return;
    }
    const auto previous_force = simulation->data().xfrc_applied[6];
    const auto previous_time = simulation->time();
    const auto previous_timestep = simulation->model().opt.timestep;
    simulation->forward();
    const auto changed = romujoco_test::sync(*native, false);
    ++syncs;
    force_cleared = previous_force != 0 && simulation->data().xfrc_applied[6] == 0;
    if (changed.ok) {
      simulation->forward();
    }
    reset_changed = changed.state_reset || simulation->time() != previous_time ||
                    simulation->model().opt.timestep != previous_timestep;
    model_changed = changed.model_properties_changed;
    if (reset_changed) {
      stepper.resync(*simulation);
      ++resets;
    }
    if (model_changed && web->state() != Web::State::kStopped) {
      check(web->refresh_model(error), error);
      ++restarts;
    }
  };
  const auto advance = [&] {
    simulation->data().xfrc_applied[6] = 7;  // Explicit reapplication after Native Sync.
    check(stepper.advance(*simulation) == romujoco::Stepper::Status::kOk, "Actual physics advance");
    ++advances;
  };
  const auto command = [&](const std::string& line, Display* display) {
    if (line == "native_close" || line == "stop") {
      finish = line == "stop";
      if (native) {
        native->request_close();
        return false;
      }
      web->stop();
      status();
      return false;
    }
    if (line == "native_reset" || line == "native_timestep") {
      check(native && display, "Native UI must be active");
      if (line == "native_reset") {
        key(display, xid, XK_BackSpace);
      } else {
        for (KeySym symbol : {XK_f, XK_o, XK_s, XK_p}) {
          key(display, xid, symbol, Mod1Mask);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        click(display, xid, 180, 341);
        key(display, xid, XK_End);
        for (int i = 0; i < 8; ++i) {
          key(display, xid, XK_BackSpace);
        }
        for (KeySym symbol : {XK_0, XK_period, XK_0, XK_0, XK_4}) {
          key(display, xid, symbol);
        }
        key(display, xid, XK_Return);
      }
      const auto deadline = Clock::now() + std::chrono::seconds(3);
      bool seen = false;
      while (Clock::now() < deadline) {
        sync();
        if (line == "native_reset" ? reset_changed
                                   : model_changed && simulation->model().opt.timestep == .004) {
          seen = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      check(seen, "Actual Native UI edit must be consumed by Sync");
    } else if (line == "web_stop") {
      web->stop();
    } else if (line == "boundary" || line == "step") {
      sync();
      if (line == "step") {
        stepper.pause();
        stepper.request_single_step();
        advance();
      } else {
        const auto request = web->poll_control();
        if (request.run == Web::RunIntent::kRun) {
          stepper.resume();
        }
        if (request.run == Web::RunIntent::kPause) {
          stepper.pause();
        }
        if (request.event == Web::Event::kReset) {
          simulation->reset();
          stepper.resync(*simulation);
          ++resets;
        } else {
          if (request.event == Web::Event::kSingleStep) {
            stepper.pause();
            stepper.request_single_step();
          }
          if (stepper.step_due(*simulation)) {
            advance();
          }
        }
      }
    } else {
      check(line == "status" || line == "publish", "Known test command");
    }
    simulation->forward();
    if (web->state() == Web::State::kRunning) {
      check(web->publish(), "Web publication");
    }
    status();
    return true;
  };
  std::thread writer([&] {
    Display* display = nullptr;
    try {
      const auto deadline = Clock::now() + std::chrono::seconds(15);
      while (!native->is_ready() && !ui_done.load() && Clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      check(native->is_ready(), "Native readiness");
      display = XOpenDisplay(nullptr);
      check(display, "Actual X11 event connection");
      status();
      while (!ui_done.load()) {
        pollfd input{STDIN_FILENO, POLLIN, 0};
        const auto result = poll(&input, 1, 50);
        check(result >= 0, "stdin poll");
        if (!result) {
          continue;
        }
        std::string line;
        if (!std::getline(std::cin, line) || !command(line, display)) {
          break;
        }
      }
    } catch (const std::exception& exception) {
      std::cerr << exception.what() << '\n';
      failure.store(1);
    }
    if (display) {
      XCloseDisplay(display);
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
  native.reset();  // No concurrent MuJoCo calls while restoring global timer.
  if (!failure.load()) {
    if (finish) {
      web->stop();
    }
    status();  // Response to native_close/stop after completed ownership transfer.
    if (!finish) {
      for (std::string line; std::getline(std::cin, line);) {
        if (!command(line, nullptr)) {
          break;
        }
      }
    }
  }
  web->stop();
  check(mjcb_time == timer, "Native restored the original timer while Web survived");
  mjcb_time = original_timer;
  return failure.load();
}
