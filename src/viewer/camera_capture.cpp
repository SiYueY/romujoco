#include <romujoco/viewer/camera_capture.hpp>

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>
#include <GL/glext.h>

#include <algorithm>
#include <cassert>
#include <climits>
#include <cmath>
#include <limits>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace romujoco::viewer {
namespace {
// Only SDK-owned display leases are coordinated. External ownership of the
// same native EGLDisplay cannot be discovered reliably and is a precondition.
std::mutex display_mutex;
EGLDisplay shared_display = EGL_NO_DISPLAY;
std::size_t display_leases = 0;

EGLDisplay acquire_display(std::string& error) {
  const std::lock_guard<std::mutex> lock(display_mutex);
  if (!display_leases) {
    auto get_platform = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
        eglGetProcAddress("eglGetPlatformDisplayEXT"));
    auto display = get_platform
                       ? get_platform(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr)
                       : EGL_NO_DISPLAY;
    if (display == EGL_NO_DISPLAY) {
      display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    }
    if (display == EGL_NO_DISPLAY || !eglInitialize(display, nullptr, nullptr)) {
      error = "CameraCapture could not initialize an SDK-owned EGL display";
      return EGL_NO_DISPLAY;
    }
    shared_display = display;
  }
  ++display_leases;
  return shared_display;
}
void release_display() {
  const std::lock_guard<std::mutex> lock(display_mutex);
  assert(display_leases);
  if (--display_leases == 0) {
    if (!eglTerminate(shared_display)) {
      mju_warning("CameraCapture EGL display termination failed");
    }
    shared_display = EGL_NO_DISPLAY;
  }
}

class CurrentContext {
 public:
  CurrentContext(EGLDisplay display, EGLSurface surface, EGLContext context)
      : target_(display),
        display_(eglGetCurrentDisplay()),
        context_(eglGetCurrentContext()),
        draw_(eglGetCurrentSurface(EGL_DRAW)),
        read_(eglGetCurrentSurface(EGL_READ)),
        api_(eglQueryAPI()) {
    active_ = true;
    valid_ = eglBindAPI(EGL_OPENGL_API) && eglMakeCurrent(display, surface, surface, context);
  }
  ~CurrentContext() {
    if (active_) {
      restore();
    }
  }
  bool valid() const noexcept { return valid_; }
  bool restore() noexcept {
    if (!active_) {
      return true;
    }
    active_ = false;
    const bool restored =
        context_ == EGL_NO_CONTEXT
            ? eglMakeCurrent(target_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT)
            : eglMakeCurrent(display_, draw_, read_, context_);
    const bool rebound = eglBindAPI(api_);
    if (!restored || !rebound) {
      mju_warning("CameraCapture could not restore caller EGL context/API");
    }
    return restored && rebound;
  }

 private:
  EGLDisplay target_, display_;
  EGLContext context_;
  EGLSurface draw_, read_;
  EGLenum api_;
  bool active_ = false, valid_ = false;
};

bool finite_camera(const mjvGLCamera& camera) {
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(camera.pos[i]) || !std::isfinite(camera.forward[i]) ||
        !std::isfinite(camera.up[i])) {
      return false;
    }
  }
  return std::isfinite(camera.frustum_near) && std::isfinite(camera.frustum_far) &&
         std::isfinite(camera.frustum_bottom) && std::isfinite(camera.frustum_top) &&
         std::isfinite(camera.frustum_center) && std::isfinite(camera.frustum_width) &&
         camera.frustum_near > 0 && camera.frustum_far > camera.frustum_near &&
         camera.frustum_top > camera.frustum_bottom;
}
}  // namespace

struct CameraCapture::Impl {
  const mjModel* model = nullptr;
  int camera_id = -1, width = 0, height = 0;
  std::thread::id thread = std::this_thread::get_id();
  EGLDisplay display = EGL_NO_DISPLAY;
  EGLContext context = EGL_NO_CONTEXT;
  EGLSurface surface = EGL_NO_SURFACE;
  mjvScene scene{};
  mjrContext render{};
  mjvOption option{};
  mjvCamera camera{};
  std::vector<unsigned char> rgb;
  std::vector<float> depth;
  std::vector<unsigned char> segmentation_rgb;
  std::vector<int> segmentation_map;

  Impl() {
    mjv_defaultScene(&scene);
    mjr_defaultContext(&render);
    mjv_defaultOption(&option);
    mjv_defaultCamera(&camera);
  }
  ~Impl() {
    assert(thread == std::this_thread::get_id());
    if (context != EGL_NO_CONTEXT) {
      CurrentContext current(display, surface, context);
      if (current.valid()) {
        mjr_freeContext(&render);
      } else {
        mju_warning("CameraCapture could not bind context during destruction");
      }
      current.restore();
      eglDestroyContext(display, context);
    }
    mjv_freeScene(&scene);
    if (surface != EGL_NO_SURFACE) {
      eglDestroySurface(display, surface);
    }
    if (display != EGL_NO_DISPLAY) {
      release_display();
    }
  }
};

CameraCapture::CameraCapture() = default;
CameraCapture::~CameraCapture() = default;

std::unique_ptr<CameraCapture> CameraCapture::create(const mjModel& model, int camera_id, int width,
                                                     int height, std::string& error) {
  error.clear();
  static_assert(sizeof(int) == 4, "Camera segmentation requires 32-bit int");
  if (camera_id < 0 || camera_id >= model.ncam || width <= 0 || height <= 0) {
    error = "CameraCapture requires a valid camera id and positive dimensions";
    return nullptr;
  }
  if (model.cam_projection[camera_id] != mjPROJ_PERSPECTIVE) {
    error = "CameraCapture supports only mono perspective projection";
    return nullptr;
  }
  const auto w = static_cast<std::size_t>(width), h = static_cast<std::size_t>(height);
  if (w > std::numeric_limits<std::size_t>::max() / h / (3 * sizeof(float))) {
    error = "CameraCapture dimensions overflow buffer sizes";
    return nullptr;
  }
  if (eglGetCurrentContext() == EGL_NO_CONTEXT && glGetString(GL_VERSION)) {
    error = "CameraCapture does not support a non-EGL GL context on the same thread";
    return nullptr;
  }
  auto result = std::unique_ptr<CameraCapture>(new CameraCapture);
  result->impl_ = std::make_unique<Impl>();
  auto& impl = *result->impl_;
  impl.model = &model;
  impl.camera_id = camera_id;
  impl.width = width;
  impl.height = height;
  impl.display = acquire_display(error);
  if (impl.display == EGL_NO_DISPLAY) {
    return nullptr;
  }
  const EGLint attributes[] = {EGL_SURFACE_TYPE,
                               EGL_PBUFFER_BIT,
                               EGL_RENDERABLE_TYPE,
                               EGL_OPENGL_BIT,
                               EGL_RED_SIZE,
                               8,
                               EGL_GREEN_SIZE,
                               8,
                               EGL_BLUE_SIZE,
                               8,
                               EGL_DEPTH_SIZE,
                               24,
                               EGL_NONE};
  EGLConfig config{};
  EGLint count = 0;
  if (!eglChooseConfig(impl.display, attributes, &config, 1, &count) || !count) {
    error = "CameraCapture could not choose an EGL OpenGL pbuffer config";
    return nullptr;
  }
  const EGLint pbuffer[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
  impl.surface = eglCreatePbufferSurface(impl.display, config, pbuffer);
  const auto previous_api = eglQueryAPI();
  if (!eglBindAPI(EGL_OPENGL_API)) {
    error = "CameraCapture could not bind OpenGL EGL API";
    return nullptr;
  }
  impl.context = eglCreateContext(impl.display, config, EGL_NO_CONTEXT, nullptr);
  if (!eglBindAPI(previous_api)) {
    error = "CameraCapture could not restore caller EGL API after context creation";
    return nullptr;
  }
  if (impl.surface == EGL_NO_SURFACE || impl.context == EGL_NO_CONTEXT) {
    error = "CameraCapture could not create EGL surface/context";
    return nullptr;
  }
  CurrentContext current(impl.display, impl.surface, impl.context);
  if (!current.valid()) {
    error = "CameraCapture could not make EGL context current";
    return nullptr;
  }
  GLint max_buffer = 0, max_texture = 0;
  glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &max_buffer);
  glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_texture);
  const int limit = std::min(max_buffer, max_texture);
  if (limit <= 0 || width > limit || height > limit || model.vis.global.offwidth > limit ||
      model.vis.global.offheight > limit) {
    error = "CameraCapture dimensions exceed actual OpenGL offscreen capability";
    return nullptr;
  }
  const auto capacity =
      std::max<mjtSize>(1000, 64 + 4 * model.ngeom + 4 * model.nsite + 2 * model.ntendon);
  if (capacity > INT_MAX) {
    error = "CameraCapture scene capacity exceeds native index bounds";
    return nullptr;
  }
  mjv_makeScene(&model, &impl.scene, static_cast<int>(capacity));
  mjr_makeContext(&model, &impl.render, mjFONTSCALE_100);
  mjr_resizeOffscreen(width, height, &impl.render);
  mjr_setBuffer(mjFB_OFFSCREEN, &impl.render);
  impl.render.readDepthMap = mjDEPTH_ZERONEAR;
  if (impl.render.currentBuffer != mjFB_OFFSCREEN || impl.render.offWidth < width ||
      impl.render.offHeight < height || glGetError() != GL_NO_ERROR) {
    error = "CameraCapture could not allocate requested offscreen framebuffer";
    return nullptr;
  }
  impl.rgb.resize(3 * w * h);
  impl.depth.resize(w * h);
  impl.segmentation_rgb.resize(3 * w * h);
  impl.segmentation_map.resize(static_cast<std::size_t>(capacity));
  impl.camera.type = mjCAMERA_FIXED;
  impl.camera.fixedcamid = camera_id;
  if (!current.restore()) {
    error = "CameraCapture could not restore caller context";
    return nullptr;
  }
  return result;
}

bool CameraCapture::capture(mjData& data, ArrayView<unsigned char> rgb, ArrayView<float> depth,
                            ArrayView<int> segmentation, CameraFrameInfo& info) {
  auto& impl = *impl_;
  if (impl.thread != std::this_thread::get_id()) {
    mju_warning("CameraCapture called from a different thread");
    return false;
  }
  const auto pixels = impl.depth.size();
  if ((rgb.empty() && depth.empty() && segmentation.empty()) ||
      (!rgb.empty() && (rgb.size() != 3 * pixels || !rgb.data())) ||
      (!depth.empty() && (depth.size() != pixels || !depth.data())) ||
      (!segmentation.empty() && (segmentation.size() != pixels || !segmentation.data())) ||
      !std::isfinite(data.time)) {
    return false;
  }
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(data.cam_xpos[3 * impl.camera_id + i])) {
      return false;
    }
  }
  for (int i = 0; i < 9; ++i) {
    if (!std::isfinite(data.cam_xmat[9 * impl.camera_id + i])) {
      return false;
    }
  }
  CurrentContext current(impl.display, impl.surface, impl.context);
  if (!current.valid()) {
    mju_warning("CameraCapture could not bind EGL context");
    return false;
  }
  mjv_updateScene(impl.model, &data, &impl.option, nullptr, &impl.camera, mjCAT_ALL, &impl.scene);
  if (impl.scene.ngeom >= impl.scene.maxgeom) {
    mju_warning("CameraCapture scene capacity reached; refusing truncated image");
    return false;
  }
  const auto camera = mjv_averageCamera(&impl.scene.camera[0], &impl.scene.camera[1]);
  if (!finite_camera(camera) || camera.orthographic) {
    return false;
  }
  impl.scene.camera[0] = impl.scene.camera[1] = camera;
  impl.scene.stereo = mjSTEREO_NONE;
  CameraFrameInfo snapshot{};
  snapshot.time = data.time;
  mjtNum forward[3], up[3], right[3];
  for (int i = 0; i < 3; ++i) {
    snapshot.world_position[i] = camera.pos[i];
    forward[i] = camera.forward[i];
    up[i] = camera.up[i];
  }
  if (mju_normalize3(forward) < mjMINVAL) {
    return false;
  }
  mju_cross(right, forward, up);
  if (mju_normalize3(right) < mjMINVAL) {
    return false;
  }
  mju_cross(up, right, forward);
  for (int i = 0; i < 3; ++i) {
    snapshot.world_from_optical[3 * i] = right[i];
    snapshot.world_from_optical[3 * i + 1] = -up[i];
    snapshot.world_from_optical[3 * i + 2] = forward[i];
  }
  const mjtNum n = camera.frustum_near, f = camera.frustum_far;
  const mjtNum vertical = camera.frustum_top - camera.frustum_bottom;
  const mjtNum halfwidth =
      camera.frustum_width ? camera.frustum_width : .5 * impl.width / impl.height * vertical;
  if (!std::isfinite(halfwidth) || halfwidth <= 0) {
    return false;
  }
  const mjtNum left = camera.frustum_center - halfwidth;
  snapshot.fx = n * impl.width / (2 * halfwidth);
  snapshot.fy = n * impl.height / vertical;
  snapshot.cx = -left * impl.width / (2 * halfwidth);
  snapshot.cy = camera.frustum_top * impl.height / vertical;
  const mjrRect viewport{0, 0, impl.width, impl.height};
  impl.scene.flags[mjRND_SEGMENT] = impl.scene.flags[mjRND_IDCOLOR] = 0;
  if (!rgb.empty() || !depth.empty()) {
    mjr_render(viewport, &impl.scene, &impl.render);
    mjr_readPixels(rgb.empty() ? nullptr : impl.rgb.data(),
                   depth.empty() ? nullptr : impl.depth.data(), viewport, &impl.render);
  }
  if (!segmentation.empty()) {
    impl.scene.flags[mjRND_SEGMENT] = impl.scene.flags[mjRND_IDCOLOR] = 1;
    mjr_render(viewport, &impl.scene, &impl.render);
    mjr_readPixels(impl.segmentation_rgb.data(), nullptr, viewport, &impl.render);
    std::fill(impl.segmentation_map.begin(), impl.segmentation_map.end(), -1);
    for (int i = 0; i < impl.scene.ngeom; ++i) {
      const auto& geom = impl.scene.geoms[i];
      if (geom.segid >= 0 && geom.segid < impl.scene.maxgeom && geom.objtype == mjOBJ_GEOM) {
        impl.segmentation_map[geom.segid] = geom.objid;
      }
    }
  }
  if (glGetError() != GL_NO_ERROR) {
    mju_warning("CameraCapture OpenGL rendering/readback failed");
    return false;
  }
  if (!current.restore()) {
    return false;
  }
  for (int row = 0; row < impl.height; ++row) {
    const auto source = static_cast<std::size_t>(impl.height - 1 - row) * impl.width;
    const auto destination = static_cast<std::size_t>(row) * impl.width;
    if (!rgb.empty()) {
      std::copy_n(impl.rgb.data() + 3 * source, 3 * impl.width, rgb.data() + 3 * destination);
    }
    for (int col = 0; col < impl.width; ++col) {
      if (!depth.empty()) {
        const auto z = impl.depth[source + col];
        depth[destination + col] = !std::isfinite(z) || z < 0 || z >= 1
                                       ? std::numeric_limits<float>::infinity()
                                       : static_cast<float>(n * f / (f - z * (f - n)));
      }
      if (!segmentation.empty()) {
        const auto* color = impl.segmentation_rgb.data() + 3 * (source + col);
        const int segid = color[0] + 256 * color[1] + 65536 * color[2] - 1;
        segmentation[destination + col] =
            segid >= 0 && segid < impl.scene.maxgeom ? impl.segmentation_map[segid] : -1;
      }
    }
  }
  info = snapshot;
  return true;
}

}  // namespace romujoco::viewer
