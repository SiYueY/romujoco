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
  if (!display_leases) {
    return;
  }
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

bool same_modality(const ArrayView<unsigned char>& view, std::size_t expected) noexcept {
  return view.empty() || (view.data() && view.size() == expected);
}
bool same_modality(const ArrayView<float>& view, std::size_t expected) noexcept {
  return view.empty() || (view.data() && view.size() == expected);
}
bool same_modality(const ArrayView<int>& view, std::size_t expected) noexcept {
  return view.empty() || (view.data() && view.size() == expected);
}
}  // namespace

struct CameraCapture::Impl {
  struct Camera {
    CameraConfig config{};
    mjvScene scene{};
    mjvCamera camera{};
  };

  const mjModel* model = nullptr;
  std::thread::id thread = std::this_thread::get_id();
  EGLDisplay display = EGL_NO_DISPLAY;
  EGLContext context = EGL_NO_CONTEXT;
  EGLSurface surface = EGL_NO_SURFACE;
  mjrContext render{};
  mjvOption option{};
  std::vector<Camera> cameras;
  int max_width = 0, max_height = 0;
  std::vector<unsigned char> rgb;
  std::vector<float> depth;
  std::vector<unsigned char> segmentation_rgb;
  std::vector<int> segmentation_map;
  bool failed = false;

  Impl() {
    mjr_defaultContext(&render);
    mjv_defaultOption(&option);
  }
  ~Impl() {
    assert(thread == std::this_thread::get_id());
    for (auto& camera : cameras) {
      mjv_freeScene(&camera.scene);
    }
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
    if (surface != EGL_NO_SURFACE) {
      eglDestroySurface(display, surface);
    }
    if (display != EGL_NO_DISPLAY) {
      release_display();
    }
  }

  Camera* find(int camera_id) noexcept {
    for (auto& camera : cameras) {
      if (camera.config.camera_id == camera_id) {
        return &camera;
      }
    }
    return nullptr;
  }
  const Camera* find(int camera_id) const noexcept {
    return const_cast<Impl*>(this)->find(camera_id);
  }
};

CameraCapture::CameraCapture() = default;
CameraCapture::~CameraCapture() = default;

std::unique_ptr<CameraCapture> CameraCapture::create(const mjModel& model,
                                                     ArrayView<const CameraConfig> configs,
                                                     std::string& error) {
  error.clear();
  static_assert(sizeof(int) == 4, "Camera segmentation requires 32-bit int");
  if (configs.empty()) {
    error = "CameraCapture requires at least one nonempty camera configuration";
    return nullptr;
  }
  int max_width = 0, max_height = 0;
  for (std::size_t i = 0; i < configs.size(); ++i) {
    const auto& config = configs[i];
    if (config.camera_id < 0 || config.camera_id >= model.ncam || config.width <= 0 ||
        config.height <= 0) {
      error = "CameraCapture configuration " + std::to_string(i) +
              " requires a valid camera id and positive dimensions";
      return nullptr;
    }
    if (model.cam_projection[config.camera_id] != mjPROJ_PERSPECTIVE) {
      error = "CameraCapture supports only mono perspective projection";
      return nullptr;
    }
    for (std::size_t j = 0; j < i; ++j) {
      if (configs[j].camera_id == config.camera_id) {
        error = "CameraCapture camera ids must be unique";
        return nullptr;
      }
    }
    const auto w = static_cast<std::size_t>(config.width);
    const auto h = static_cast<std::size_t>(config.height);
    if (w > std::numeric_limits<std::size_t>::max() / h ||
        w * h > std::numeric_limits<std::size_t>::max() / (3 * sizeof(float))) {
      error = "CameraCapture dimensions overflow buffer sizes";
      return nullptr;
    }
    max_width = std::max(max_width, config.width);
    max_height = std::max(max_height, config.height);
  }
  if (eglGetCurrentContext() == EGL_NO_CONTEXT && glGetString(GL_VERSION)) {
    error = "CameraCapture does not support a non-EGL GL context on the same thread";
    return nullptr;
  }
  auto result = std::unique_ptr<CameraCapture>(new CameraCapture);
  result->impl_ = std::make_unique<Impl>();
  auto& impl = *result->impl_;
  impl.model = &model;
  impl.max_width = max_width;
  impl.max_height = max_height;
  impl.cameras.resize(configs.size());
  for (std::size_t i = 0; i < configs.size(); ++i) {
    impl.cameras[i].config = configs[i];
  }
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
  if (limit <= 0 || max_width > limit || max_height > limit || model.vis.global.offwidth > limit ||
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
  mjr_makeContext(&model, &impl.render, mjFONTSCALE_100);
  mjr_resizeOffscreen(max_width, max_height, &impl.render);
  mjr_setBuffer(mjFB_OFFSCREEN, &impl.render);
  impl.render.readDepthMap = mjDEPTH_ZERONEAR;
  if (impl.render.currentBuffer != mjFB_OFFSCREEN || impl.render.offWidth < max_width ||
      impl.render.offHeight < max_height || glGetError() != GL_NO_ERROR) {
    error = "CameraCapture could not allocate requested offscreen framebuffer";
    return nullptr;
  }
  const auto pixels = static_cast<std::size_t>(max_width) * static_cast<std::size_t>(max_height);
  impl.rgb.resize(3 * pixels);
  impl.depth.resize(pixels);
  impl.segmentation_rgb.resize(3 * pixels);
  impl.segmentation_map.resize(static_cast<std::size_t>(capacity));
  for (auto& camera : impl.cameras) {
    mjv_defaultScene(&camera.scene);
    mjv_makeScene(&model, &camera.scene, static_cast<int>(capacity));
    mjv_defaultCamera(&camera.camera);
    camera.camera.type = mjCAMERA_FIXED;
    camera.camera.fixedcamid = camera.config.camera_id;
  }
  if (!current.restore()) {
    error = "CameraCapture could not restore caller context";
    return nullptr;
  }
  return result;
}

bool CameraCapture::capture(mjData& data, ArrayView<CameraFrame> frames) {
  auto& impl = *impl_;
  if (impl.thread != std::this_thread::get_id()) {
    mju_warning("CameraCapture called from a different thread");
    return false;
  }
  if (impl.failed || frames.empty()) {
    return false;
  }
  if (!std::isfinite(data.time)) {
    return false;
  }
  // Preflight the entire batch before writing any output or metadata.
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const auto& frame = frames[i];
    const CameraCapture::Impl::Camera* camera = impl.find(frame.camera_id);
    if (!camera) {
      return false;
    }
    for (std::size_t j = 0; j < i; ++j) {
      if (frames[j].camera_id == frame.camera_id) {
        return false;
      }
    }
    if (frame.rgb.empty() && frame.depth.empty() && frame.geom_ids.empty()) {
      return false;
    }
    const auto w = static_cast<std::size_t>(camera->config.width);
    const auto h = static_cast<std::size_t>(camera->config.height);
    const auto pixels = w * h;
    if (!same_modality(frame.rgb, 3 * pixels) || !same_modality(frame.depth, pixels) ||
        !same_modality(frame.geom_ids, pixels)) {
      return false;
    }
    for (int axis = 0; axis < 3; ++axis) {
      if (!std::isfinite(data.cam_xpos[3 * frame.camera_id + axis])) {
        return false;
      }
    }
    for (int axis = 0; axis < 9; ++axis) {
      if (!std::isfinite(data.cam_xmat[9 * frame.camera_id + axis])) {
        return false;
      }
    }
  }
  CurrentContext current(impl.display, impl.surface, impl.context);
  if (!current.valid()) {
    impl.failed = true;
    mju_warning("CameraCapture could not bind EGL context");
    return false;
  }
  for (auto& frame : frames) {
    auto& camera = *impl.find(frame.camera_id);
    const int width = camera.config.width, height = camera.config.height;
    mjv_updateScene(impl.model, &data, &impl.option, nullptr, &camera.camera, mjCAT_ALL,
                    &camera.scene);
    if (camera.scene.ngeom >= camera.scene.maxgeom) {
      impl.failed = true;
      mju_warning("CameraCapture scene capacity reached; refusing truncated image");
      return false;
    }
    const auto mono = mjv_averageCamera(&camera.scene.camera[0], &camera.scene.camera[1]);
    if (!finite_camera(mono) || mono.orthographic) {
      impl.failed = true;
      return false;
    }
    camera.scene.camera[0] = camera.scene.camera[1] = mono;
    camera.scene.stereo = mjSTEREO_NONE;
    CameraFrameInfo snapshot{};
    snapshot.time = data.time;
    mjtNum forward[3], up[3], right[3];
    for (int axis = 0; axis < 3; ++axis) {
      snapshot.world_position[axis] = mono.pos[axis];
      forward[axis] = mono.forward[axis];
      up[axis] = mono.up[axis];
    }
    if (mju_normalize3(forward) < mjMINVAL) {
      impl.failed = true;
      return false;
    }
    mju_cross(right, forward, up);
    if (mju_normalize3(right) < mjMINVAL) {
      impl.failed = true;
      return false;
    }
    mju_cross(up, right, forward);
    for (int axis = 0; axis < 3; ++axis) {
      snapshot.world_from_optical[3 * axis] = right[axis];
      snapshot.world_from_optical[3 * axis + 1] = -up[axis];
      snapshot.world_from_optical[3 * axis + 2] = forward[axis];
    }
    const mjtNum n = mono.frustum_near, f = mono.frustum_far;
    const mjtNum vertical = mono.frustum_top - mono.frustum_bottom;
    const mjtNum halfwidth =
        mono.frustum_width ? mono.frustum_width : .5 * width / height * vertical;
    if (!std::isfinite(halfwidth) || halfwidth <= 0) {
      impl.failed = true;
      return false;
    }
    const mjtNum left = mono.frustum_center - halfwidth;
    snapshot.fx = n * width / (2 * halfwidth);
    snapshot.fy = n * height / vertical;
    snapshot.cx = -left * width / (2 * halfwidth);
    snapshot.cy = mono.frustum_top * height / vertical;
    const mjrRect viewport{0, 0, width, height};
    camera.scene.flags[mjRND_SEGMENT] = camera.scene.flags[mjRND_IDCOLOR] = 0;
    if (!frame.rgb.empty() || !frame.depth.empty()) {
      mjr_render(viewport, &camera.scene, &impl.render);
      mjr_readPixels(frame.rgb.empty() ? nullptr : impl.rgb.data(),
                     frame.depth.empty() ? nullptr : impl.depth.data(), viewport, &impl.render);
    }
    if (!frame.geom_ids.empty()) {
      camera.scene.flags[mjRND_SEGMENT] = camera.scene.flags[mjRND_IDCOLOR] = 1;
      mjr_render(viewport, &camera.scene, &impl.render);
      mjr_readPixels(impl.segmentation_rgb.data(), nullptr, viewport, &impl.render);
      std::fill(impl.segmentation_map.begin(), impl.segmentation_map.end(), -1);
      for (int geom = 0; geom < camera.scene.ngeom; ++geom) {
        const auto& entry = camera.scene.geoms[geom];
        if (entry.segid >= 0 && entry.segid < camera.scene.maxgeom && entry.objtype == mjOBJ_GEOM) {
          impl.segmentation_map[entry.segid] = entry.objid;
        }
      }
    }
    if (glGetError() != GL_NO_ERROR) {
      impl.failed = true;
      mju_warning("CameraCapture OpenGL rendering/readback failed");
      return false;
    }
    for (int row = 0; row < height; ++row) {
      const auto source = static_cast<std::size_t>(height - 1 - row) * width;
      const auto destination = static_cast<std::size_t>(row) * width;
      if (!frame.rgb.empty()) {
        std::copy_n(impl.rgb.data() + 3 * source, 3 * width, frame.rgb.data() + 3 * destination);
      }
      for (int col = 0; col < width; ++col) {
        if (!frame.depth.empty()) {
          const auto z = impl.depth[source + col];
          frame.depth[destination + col] = !std::isfinite(z) || z < 0 || z >= 1
                                               ? std::numeric_limits<float>::infinity()
                                               : static_cast<float>(n * f / (f - z * (f - n)));
        }
        if (!frame.geom_ids.empty()) {
          const auto* color = impl.segmentation_rgb.data() + 3 * (source + col);
          const int segid = color[0] + 256 * color[1] + 65536 * color[2] - 1;
          frame.geom_ids[destination + col] =
              segid >= 0 && segid < camera.scene.maxgeom ? impl.segmentation_map[segid] : -1;
        }
      }
    }
    frame.info = snapshot;
  }
  if (!current.restore()) {
    impl.failed = true;
    return false;
  }
  return true;
}

bool CameraCapture::set_scene_option(const mjvOption& option) noexcept {
  auto& impl = *impl_;
  if (impl.failed || impl.thread != std::this_thread::get_id()) {
    return false;
  }
  impl.option = option;
  return true;
}

}  // namespace romujoco::viewer
