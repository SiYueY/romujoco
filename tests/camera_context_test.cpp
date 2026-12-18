#include <EGL/egl.h>
#include <romujoco/simulation.hpp>
#include <romujoco/viewer/camera_capture.hpp>

#include <array>
#include <climits>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
}  // namespace
int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  try {
    // This X11 display is distinct from the SDK's surfaceless display. Its
    // ownership remains entirely with this application; sharing SDK display
    // handles with uncoordinated external owners is explicitly unsupported.
    const auto display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    check(display != EGL_NO_DISPLAY && eglInitialize(display, nullptr, nullptr),
          "external X11 display");
    const EGLint attributes[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE,
                                 EGL_OPENGL_ES2_BIT, EGL_NONE};
    EGLConfig config{};
    EGLint count = 0;
    check(eglChooseConfig(display, attributes, &config, 1, &count) && count, "external config");
    const EGLint size[] = {EGL_WIDTH, 8, EGL_HEIGHT, 8, EGL_NONE};
    const auto draw = eglCreatePbufferSurface(display, config, size),
               read = eglCreatePbufferSurface(display, config, size);
    check(draw != EGL_NO_SURFACE && read != EGL_NO_SURFACE && eglBindAPI(EGL_OPENGL_ES_API),
          "external surfaces/API");
    const EGLint version[] = {EGL_CONTEXT_CLIENT_VERSION, 2, EGL_NONE};
    const auto context = eglCreateContext(display, config, EGL_NO_CONTEXT, version);
    check(context != EGL_NO_CONTEXT && eglMakeCurrent(display, draw, read, context),
          "external context");
    const auto restored = [&] {
      check(eglGetCurrentDisplay() == display && eglGetCurrentContext() == context &&
                eglGetCurrentSurface(EGL_DRAW) == draw && eglGetCurrentSurface(EGL_READ) == read &&
                eglQueryAPI() == EGL_OPENGL_ES_API,
            "caller EGL display/context/draw/read/API not restored");
    };
    std::string error;
    auto sim = romujoco::Simulation::load(argv[1], error);
    check(bool(sim), error.c_str());
    const std::array<romujoco::viewer::CameraConfig, 1> configs{{{0, 64, 64}}};
    auto camera = romujoco::viewer::CameraCapture::create(sim->model(), configs, error);
    check(bool(camera), error.c_str());
    restored();
    const std::array<romujoco::viewer::CameraConfig, 1> huge{{{0, INT_MAX, INT_MAX}}};
    check(!romujoco::viewer::CameraCapture::create(sim->model(), huge, error) && !error.empty(),
          "failed create");
    restored();
    std::vector<float> depth(64 * 64);
    std::array<romujoco::viewer::CameraFrame, 1> frames{{{0, {}, depth, {}, {}}}};
    check(camera->capture(sim->data(), frames), "capture");
    restored();
    camera.reset();
    restored();
    check(eglMakeCurrent(display, draw, read, context), "external context still alive");
    eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    eglDestroyContext(display, context);
    eglDestroySurface(display, draw);
    eglDestroySurface(display, read);
    eglTerminate(display);
    std::cout << "External distinct-display EGL context/draw/read/client API restored through "
                 "create/capture/destroy PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
