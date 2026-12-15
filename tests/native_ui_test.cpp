#include <romujoco/viewer/simulate_viewer.hpp>

#define GLFW_EXPOSE_NATIVE_X11
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include <lodepng.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>
#include "sync_helper.hpp"

namespace {
std::atomic_int unsupported_warnings{0};
thread_local romujoco::viewer::SimulateViewer* close_on_warning = nullptr;
void capture_log(const mjLogMessage* message) {
  if (std::strstr(message->subject, "RoMuJoCo Native:")) {
    ++unsupported_warnings;
    if (close_on_warning) {
      close_on_warning->request_close();
    }
  }
  if (message->level >= mjLOG_WARNING) {
    std::cerr << message->subject << '\n';
  }
}
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
void send_key(Display* display, Window window, KeySym key, unsigned int modifiers = 0) {
  XSetInputFocus(display, window, RevertToParent, CurrentTime);
  XEvent event{};
  event.xkey.display = display;
  event.xkey.window = window;
  event.xkey.root = DefaultRootWindow(display);
  event.xkey.same_screen = True;
  const auto emit = [&](KeySym symbol, bool press, unsigned int state) {
    event.xkey.keycode = XKeysymToKeycode(display, symbol);
    event.xkey.state = state;
    event.type = press ? KeyPress : KeyRelease;
    XSendEvent(display, window, True, press ? KeyPressMask : KeyReleaseMask, &event);
  };
  if (modifiers & Mod1Mask) {
    emit(XK_Alt_L, true, 0);
  }
  if (modifiers & ControlMask) {
    emit(XK_Control_L, true, 0);
  }
  emit(key, true, modifiers);
  emit(key, false, modifiers);
  if (modifiers & ControlMask) {
    emit(XK_Control_L, false, modifiers);
  }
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
  // GLFW queries the current cursor in its button callback. Keep the pointer
  // at this click until the real UI poll has consumed the event pair.
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
}
unsigned char channel(unsigned long pixel, unsigned long mask) {
  if (!mask) {
    return 0;
  }
  while (!(mask & 1)) {
    mask >>= 1;
    pixel >>= 1;
  }
  return static_cast<unsigned char>((pixel & mask) * 255 / mask);
}
void screenshot(Display* display, Window window, const char* path) {
  XWindowAttributes attributes{};
  check(XGetWindowAttributes(display, window, &attributes), "Window attributes");
  XImage* image =
      XGetImage(display, window, 0, 0, attributes.width, attributes.height, AllPlanes, ZPixmap);
  check(image != nullptr, "Actual X11 framebuffer capture");
  std::vector<unsigned char> rgb(3 * attributes.width * attributes.height);
  for (int y = 0; y < attributes.height; ++y) {
    for (int x = 0; x < attributes.width; ++x) {
      const auto pixel = XGetPixel(image, x, y);
      const auto offset = 3 * (y * attributes.width + x);
      rgb[offset] = channel(pixel, image->red_mask);
      rgb[offset + 1] = channel(pixel, image->green_mask);
      rgb[offset + 2] = channel(pixel, image->blue_mask);
    }
  }
  XDestroyImage(image);
  check(lodepng::encode(path, rgb, attributes.width, attributes.height, LCT_RGB) == 0,
        "Screenshot PNG");
}
std::array<int, 3> right_headers(Display* display, Window window) {
  // Locate the three fixed official right-panel section headers in the actual
  // framebuffer. Section folding changes their positions after UI mutations.
  XImage* image = XGetImage(display, window, 630, 0, 1, 500, AllPlanes, ZPixmap);
  check(image != nullptr, "Right-panel pixels");
  std::array<int, 3> headers{};
  int count = 0, begin = -1;
  for (int y = 0; y < 500 && count < 3; ++y) {
    const auto pixel = XGetPixel(image, 0, y);
    const int r = channel(pixel, image->red_mask), g = channel(pixel, image->green_mask),
              b = channel(pixel, image->blue_mask);
    const bool red = r > g + 15 && r > b + 15;
    if (red && begin < 0) {
      begin = y;
    }
    if (!red && begin >= 0) {
      if (y - begin > 12) {
        headers[count++] = (begin + y) / 2;
      }
      begin = -1;
    }
  }
  XDestroyImage(image);
  check(count == 3, "Expected fixed Joint/Control/Equality headers");
  return headers;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) {
    return 1;
  }
  check(XInitThreads(), "X11 test thread support");
  const auto old_log = mju_setLogHandler(capture_log);
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  auto native =
      romujoco::viewer::SimulateViewer::attach(*simulation, "Native UI qualification", error);
  check(bool(native), error.c_str());
  GLFWwindow* glfw_window = glfwGetCurrentContext();
  check(glfw_window != nullptr, "Native owns actual GLFW window");
  const Window window = glfwGetX11Window(glfw_window);
  std::atomic_int failed{0};
  std::thread writer([&] {
    Display* display = nullptr;
    try {
      using Clock = std::chrono::steady_clock;
      const auto startup_deadline = Clock::now() + std::chrono::seconds(10);
      while (!native->is_ready() && Clock::now() < startup_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      check(native->is_ready(), "UI startup timeout");
      display = XOpenDisplay(nullptr);
      check(display != nullptr, "UI event connection");
      auto& data = simulation->data();
      const auto info = simulation->model_info();
      const auto body = info.body("moving");
      auto wrench = body.xfrc_applied(data);
      wrench[0] = 7;
      const auto result = romujoco_test::sync(*native, false);
      check(result.ok && wrench[0] == 0, "Official passive Sync clears full applied wrench");
      simulation->forward();
      wrench[0] += 1;  // Application explicitly adds its force after UI perturbation.
      simulation->step();
      check(data.qvel[0] > 0, "Reapplied wrench acts in the next actual step");
      simulation->reset();
      data.qpos[0] = .75;
      const auto previous_x = body.xpos(data)[0];
      const auto state_only = romujoco_test::sync(*native, true);
      check(state_only.ok && body.xpos(data)[0] == previous_x,
            "state_only Sync does not promise fresh authoritative derived state");
      simulation->forward();
      check(std::abs(body.xpos(data)[0] - .75) < 1e-12, "Explicit forward after state edit");
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      screenshot(display, window, argv[2]);
      send_key(display, window, XK_BackSpace);
      bool reset_seen = false;
      const auto reset_deadline = Clock::now() + std::chrono::seconds(2);
      while (Clock::now() < reset_deadline) {
        const auto change = romujoco_test::sync(*native);
        if (change.state_reset) {
          reset_seen = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      check(reset_seen && data.time == 0 && data.qpos[0] == 0,
            "Actual Backspace UI reset is reported even when time remains zero");
      romujoco_test::sync(*native);
      simulation->forward();
      click(display, window, 540, 20);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      const auto joint_image = std::string(argv[2]) + "-joint.png";
      screenshot(display, window, joint_image.c_str());
      click(display, window, 610, 51);
      const auto edit_deadline = Clock::now() + std::chrono::seconds(2);
      bool edit_seen = false;
      while (Clock::now() < edit_deadline) {
        const auto change = romujoco_test::sync(*native, true);
        if (data.qpos[0] != 0) {
          check(change.ok && body.xpos(data)[0] == 0 && data.time == 0,
                "Actual same-time Joint slider edit leaves authoritative derived pose stale");
          edit_seen = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      check(edit_seen, "Actual Joint slider must write back through passive Sync");
      simulation->forward();
      check(std::abs(body.xpos(data)[0] - data.qpos[0]) < 1e-12, "Post-UI explicit forward");
      send_key(display, window, XK_f, Mod1Mask);
      send_key(display, window, XK_o, Mod1Mask);
      send_key(display, window, XK_s, Mod1Mask);
      send_key(display, window, XK_p, Mod1Mask);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      const auto physics_image = std::string(argv[2]) + "-physics.png";
      screenshot(display, window, physics_image.c_str());
      click(display, window, 180, 341);
      send_key(display, window, XK_End);
      for (int i = 0; i < 8; ++i) {
        send_key(display, window, XK_BackSpace);
      }
      for (KeySym key : {XK_0, XK_period, XK_0, XK_0, XK_4}) {
        send_key(display, window, key);
      }
      send_key(display, window, XK_Return);
      bool option_seen = false;
      const auto option_deadline = Clock::now() + std::chrono::seconds(2);
      while (Clock::now() < option_deadline) {
        const auto change = romujoco_test::sync(*native);
        if (simulation->model().opt.timestep == .004) {
          check(change.model_properties_changed && change.ok && !change.state_reset,
                "Actual Timestep UI mutation must invalidate model properties, not report Reset");
          option_seen = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      check(option_seen, "Actual Timestep edit writes back");
      send_key(display, window, XK_p, Mod1Mask);
      send_key(display, window, XK_s, Mod1Mask);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      const auto key_image = std::string(argv[2]) + "-key.png";
      screenshot(display, window, key_image.c_str());
      click(display, window, 135, 239);  // Fixed 3.17 UI: select key 0.
      const auto selected_key_image = std::string(argv[2]) + "-selected-key.png";
      screenshot(display, window, selected_key_image.c_str());
      click(display, window, 60, 269);
      bool key_seen = false;
      const auto key_deadline = Clock::now() + std::chrono::seconds(2);
      while (Clock::now() < key_deadline) {
        const auto change = romujoco_test::sync(*native);
        if (change.state_reset && data.qpos[0] == .5) {
          check(data.time == 0 && change.ok, "Actual same-time keyframe load");
          key_seen = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      check(key_seen, "Actual Load key UI path");
      data.qpos[0] = .25;
      simulation->forward();
      romujoco_test::sync(*native);
      click(display, window, 180, 269);
      bool saved_key = false;
      const auto save_deadline = Clock::now() + std::chrono::seconds(2);
      while (Clock::now() < save_deadline) {
        const auto change = romujoco_test::sync(*native);
        if (change.model_properties_changed && simulation->model().key_qpos[0] == .25) {
          saved_key = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      check(saved_key, "Save key is a model mutation");
      auto headers = right_headers(display, window);
      if (headers[1] - headers[0] > 50) {
        click(display, window, 540, headers[0]);
      }
      headers = right_headers(display, window);
      if (headers[2] - headers[1] < 50) {
        click(display, window, 540, headers[1]);
      }
      headers = right_headers(display, window);
      const auto control_image = std::string(argv[2]) + "-control.png";
      screenshot(display, window, control_image.c_str());
      click(display, window, 610, headers[1] + 60);
      bool ctrl_seen = false;
      const auto ctrl_deadline = Clock::now() + std::chrono::seconds(2);
      while (Clock::now() < ctrl_deadline) {
        romujoco_test::sync(*native);
        if (data.ctrl[0] != 0) {
          ctrl_seen = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      check(ctrl_seen, "Actual Ctrl slider writes native input");
      auto mocap = info.body("mocap");
      const auto mocap_x = mocap.xpos(data)[0];
      mocap.mocap_pos(data)[0] = .2;
      romujoco_test::sync(*native, true);
      check(mocap.xpos(data)[0] == mocap_x,
            "Same-time mocap input still requires explicit forward");
      simulation->forward();
      check(mocap.xpos(data)[0] == .2, "Fresh mocap pose after forward");
      send_key(display, window, XK_f, Mod1Mask);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      const auto existing_xml = std::filesystem::exists("mjmodel.xml");
      const auto before_warning = unsupported_warnings.load();
      click(display, window, 60, 50);
      const auto xml_deadline = Clock::now() + std::chrono::seconds(2);
      while (unsupported_warnings.load() == before_warning && Clock::now() < xml_deadline) {
        romujoco_test::sync(*native);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      check(unsupported_warnings.load() > before_warning &&
                std::filesystem::exists("mjmodel.xml") == existing_xml,
            "Actual Save XML UI request is warned and not executed");
      const auto retained_qpos = data.qpos[0];
      send_key(display, window, XK_l, ControlMask);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      romujoco_test::sync(*native);
      check(data.qpos[0] == retained_qpos && data.time == 0,
            "Disabled passive Reload has no owner effect");
      // Exercise reentrant close while the SDK is processing a real unsupported
      // UI request. The second admission check must reject the actual Sync.
      send_key(display, window, XK_f, Mod1Mask);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      const auto warning_before_close = unsupported_warnings.load();
      click(display, window, 60, 50);
      close_on_warning = native.get();
      bool closed_during_warning = false;
      const auto close_deadline = Clock::now() + std::chrono::seconds(2);
      while (Clock::now() < close_deadline) {
        const auto result = romujoco_test::sync(*native);
        if (unsupported_warnings.load() > warning_before_close) {
          closed_during_warning =
              !result.ok && !result.state_reset && !result.model_properties_changed;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      close_on_warning = nullptr;
      check(closed_during_warning, "Reentrant warning close rejects Sync");
      native->request_close();
    } catch (const std::exception& exception) {
      std::cerr << exception.what() << '\n';
      failed.store(1);
      native->request_close();
    }
    if (display) {
      XCloseDisplay(display);
    }
  });
  try {
    native->render_loop();
  } catch (...) {
    native->request_close();
    writer.join();
    throw;
  }
  writer.join();
  native.reset();
  mju_setLogHandler(old_log);
  check(failed.load() == 0, "Native UI qualification failed");
  std::cout
      << "Actual Native reset/key/slider/model/XML UI, state_only freshness and wrench PASS\n";
}
