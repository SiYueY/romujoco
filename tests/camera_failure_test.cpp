#include <EGL/egl.h>
#include <GL/gl.h>
#include <dlfcn.h>
#include <romujoco/simulation.hpp>
#include <romujoco/viewer/camera_capture.hpp>

#include <algorithm>
#include <array>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
enum class Fault { none, readback, restore };
Fault fault = Fault::none;
bool injected = false;
int make_current_calls = 0;
EGLint restore_error = EGL_SUCCESS;

void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
}  // namespace

// Test executable only: call the actual driver and native readback. Inject a
// genuine GL error after native readback or an invalid EGL argument at restore.
// The production library is neither replaced nor built with test hooks.
extern "C" void mjr_readPixels(unsigned char* rgb, float* depth, mjrRect viewport,
                               const mjrContext* context) {
  using Read = decltype(&mjr_readPixels);
  static auto real = reinterpret_cast<Read>(dlsym(RTLD_NEXT, "mjr_readPixels"));
  real(rgb, depth, viewport, context);
  if (fault == Fault::readback && !injected) {
    injected = true;
    glEnable(static_cast<GLenum>(0xffffffffu));
  }
}

extern "C" EGLBoolean eglMakeCurrent(EGLDisplay display, EGLSurface draw, EGLSurface read,
                                     EGLContext context) {
  using Make = decltype(&eglMakeCurrent);
  static auto real = reinterpret_cast<Make>(dlsym(RTLD_NEXT, "eglMakeCurrent"));
  if (fault == Fault::restore && ++make_current_calls == 2) {
    injected = true;
    // Unbinding a context with nonempty surfaces is invalid per EGL.
    const auto surface = eglGetCurrentSurface(EGL_DRAW);
    const auto result = real(display, surface, surface, EGL_NO_CONTEXT);
    restore_error = eglGetError();
    return result;
  }
  return real(display, draw, read, context);
}

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  try {
    using namespace romujoco::viewer;
    std::string error;
    auto simulation = romujoco::Simulation::load(argv[1], error);
    check(bool(simulation), error.c_str());
    const std::array<CameraConfig, 1> configs{{{0, 64, 64}}};
    std::vector<unsigned char> rgb(64 * 64 * 3, 123);
    std::array<CameraFrame, 1> frames{{{0, rgb, {}, {}, {}}}};
    mjvOption option;
    mjv_defaultOption(&option);
    for (Fault kind : {Fault::readback, Fault::restore}) {
      auto camera = CameraCapture::create(simulation->model(), configs, error);
      check(bool(camera), error.c_str());
      fault = kind;
      injected = false;
      make_current_calls = 0;
      check(!camera->capture(simulation->data(), frames), "Driver failure must reject whole batch");
      fault = Fault::none;
      check(injected, "Actual injection must have executed");
      if (kind == Fault::restore) {
        check(restore_error == EGL_BAD_MATCH, "Actual EGL restore error");
        // Recovery is explicit: caller cannot assume previous context is valid.
        auto display = eglGetCurrentDisplay();
        check(display != EGL_NO_DISPLAY &&
                  eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT),
              "Release failed current context explicitly");
      }
      std::fill(rgb.begin(), rgb.end(), 123);
      frames[0].info.time = 999;
      check(!camera->capture(simulation->data(), frames) && !camera->set_scene_option(option) &&
                frames[0].info.time == 999 &&
                std::all_of(rgb.begin(), rgb.end(), [](unsigned char x) { return x == 123; }),
            "Failed owner remains invalid without writes");
      camera.reset();
      camera = CameraCapture::create(simulation->model(), configs, error);
      check(camera && camera->capture(simulation->data(), frames),
            "Explicit reconstruction must recover");
      check(frames[0].info.time == simulation->time(), "Recovered frame timestamp");
    }
    std::cout
        << "Actual GL readback error/EGL restore error, invalidated owner and recreate PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
