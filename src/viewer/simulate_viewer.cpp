#include <romujoco/viewer/simulate_viewer.hpp>

#include "sync_detail.hpp"

#include <GLFW/glfw3.h>
#include <glfw_adapter.h>
#include <simulate.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cstring>
#include <mutex>
#include <thread>
#include <utility>

namespace romujoco::viewer {
namespace {
std::atomic_bool native_active{false};

struct GlfwPreflight {
  GlfwPreflight() = default;
  GlfwPreflight(const GlfwPreflight&) = delete;
  GlfwPreflight& operator=(const GlfwPreflight&) = delete;
  bool owns_initialization = false;
  ~GlfwPreflight() {
    if (owns_initialization) {
      glfwTerminate();
    }
  }
};

// Fixed 3.17 RenderLoop releases mtx before Render(), although Render and Sync
// both mutate pending UI flags. The official virtual entry/finalize hooks let
// this SDK adapter extend the same recursive lock over Render without copying
// RenderLoop or editing upstream. Release before the potentially blocking swap.
class LockedGlfwAdapter final : public mujoco::GlfwAdapter {
 public:
  void bind_mutex(std::recursive_mutex& mutex) noexcept { mutex_ = &mutex; }
  bool IsGPUAccelerated() const override {
    // The stock GLFW adapter always reports true. Use the official software
    // rendering path for a detected CPU rasterizer; UI render options remain
    // available, with upstream's software defaults for shadows/reflections.
    using GetString = const unsigned char* (*)(unsigned int);
    const auto get_string = reinterpret_cast<GetString>(glfwGetProcAddress("glGetString"));
    const auto* renderer = get_string ? get_string(GL_RENDERER) : nullptr;
    if (!renderer) {
      return true;
    }
    const std::string_view name(reinterpret_cast<const char*>(renderer));
    for (const auto software : {"llvmpipe", "softpipe", "Software Rasterizer", "SwiftShader"}) {
      if (name.find(software) != std::string_view::npos) {
        return false;
      }
    }
    return true;
  }
  bool EnsureContextSize() override {
    assert(mutex_ && !render_lock_.owns_lock());
    render_lock_ = std::unique_lock<std::recursive_mutex>(*mutex_);
    return mujoco::GlfwAdapter::EnsureContextSize();
  }
  void SwapBuffers() override {
    release_render();
    mujoco::GlfwAdapter::SwapBuffers();
  }
  void release_render() noexcept {
    if (render_lock_.owns_lock()) {
      render_lock_.unlock();
    }
    render_lock_ = {};
  }

 private:
  std::recursive_mutex* mutex_ = nullptr;
  std::unique_lock<std::recursive_mutex> render_lock_;
};
}  // namespace

struct SimulateViewer::Impl {
  Simulation* simulation = nullptr;
  std::thread::id ui_thread = std::this_thread::get_id();
  mjfTime old_timer = nullptr;
  mjvCamera camera{};
  mjvOption option{};
  mjvPerturb perturb{};
  std::unique_ptr<mujoco::Simulate> native;
  LockedGlfwAdapter* platform = nullptr;  // Owned by native, UI thread only.
  std::atomic_bool running{false};
  bool started = false;
  bool active = false;

  ~Impl() {
    if (!active) {
      return;
    }
    assert(std::this_thread::get_id() == ui_thread);
    assert(!running.load());
    native.reset();
    // Caller guarantees global MuJoCo quiescence here, including other owners.
    mjcb_time = old_timer;
    native_active.store(false);
  }
};

SimulateViewer::SimulateViewer() = default;
SimulateViewer::~SimulateViewer() = default;

std::unique_ptr<SimulateViewer> SimulateViewer::attach(Simulation& simulation,
                                                       std::string_view display_name,
                                                       std::string& error) {
  error.clear();
  if (display_name.find('\0') != std::string_view::npos ||
      display_name.size() >= mujoco::Simulate::kMaxFilenameLength) {
    error = "Native display name contains NUL or exceeds official filename capacity";
    return nullptr;
  }
  auto impl = std::make_unique<Impl>();
  bool expected = false;
  if (!native_active.compare_exchange_strong(expected, true)) {
    error = "Only one active Native Viewer is supported per process";
    return nullptr;
  }
  impl->active = true;
  impl->simulation = &simulation;
  impl->old_timer = mjcb_time;
  // Recoverable preflight before the official adapter's fatal-only constructor.
  GlfwPreflight preflight;
  preflight.owns_initialization = glfwInit();
  if (!preflight.owns_initialization || !glfwGetPrimaryMonitor() ||
      !glfwGetVideoMode(glfwGetPrimaryMonitor())) {
    const char* description = nullptr;
    glfwGetError(&description);
    error = std::string("GLFW initialization failed: ") +
            (description ? description : "no primary monitor");
    return nullptr;
  }
  mjv_defaultCamera(&impl->camera);
  mjv_defaultOption(&impl->option);
  mjv_defaultPerturb(&impl->perturb);
  auto platform = std::make_unique<LockedGlfwAdapter>();
  preflight.owns_initialization = false;  // Official adapter now owns termination.
  impl->platform = platform.get();
  impl->native = std::make_unique<mujoco::Simulate>(std::move(platform), &impl->camera,
                                                    &impl->option, &impl->perturb, true);
  impl->platform->bind_mutex(impl->native->mtx);
  // Official passive run controls are disabled. Keep its UI editing gate open;
  // passive Sync still uses its is_passive_ perturbation branch, and only the
  // application/Stepper advances authoritative physics.
  impl->native->run = 0;
  // Fixed 3.17 calls memcpy on empty UI blocks during our embedded viewer
  // integration. Retain this local allocation guard for the borrowed UI data,
  // not an upstream patch or a replacement for native qualification. Give those private
  // vectors valid backing storage without adding elements or changing any
  // model/data layout; this also keeps its empty user-geom copy well-defined.
  if (simulation.model().njnt == 0) {
    impl->native->jnt_type_.reserve(1);
    impl->native->jnt_group_.reserve(1);
    impl->native->jnt_qposadr_.reserve(1);
  }
  if (simulation.model().nq == 0) {
    impl->native->qpos_.reserve(1);
  }
  if (simulation.model().nu == 0) {
    impl->native->ctrl_.reserve(1);
  }
  if (simulation.model().neq == 0) {
    impl->native->eq_active_.reserve(1);
  }
  impl->native->user_scn_geoms_.reserve(1);
  {
    const std::lock_guard<std::recursive_mutex> lock(impl->native->mtx);
    impl->native->mnew_ = &simulation.model();
    impl->native->dnew_ = &simulation.data();
    std::copy(display_name.begin(), display_name.end(), impl->native->filename);
    impl->native->filename[display_name.size()] = '\0';
    impl->native->loadrequest = 2;
  }
  auto viewer = std::unique_ptr<SimulateViewer>(new SimulateViewer);
  viewer->impl_ = std::move(impl);
  return viewer;
}

void SimulateViewer::render_loop() {
  assert(std::this_thread::get_id() == impl_->ui_thread);
  assert(!impl_->started);
  impl_->started = true;
  impl_->running.store(true);
  try {
    impl_->native->RenderLoop();
    impl_->platform->release_render();
  } catch (...) {
    impl_->platform->release_render();
    // Official RenderLoop frees these raw passive resources only on its normal
    // return path. Preserve RAII if a standard allocation exception escapes.
    const std::lock_guard<std::recursive_mutex> lock(impl_->native->mtx);
    impl_->running.store(false);
    if (impl_->native->exitrequest.load() != 2) {
      impl_->native->exitrequest.store(1);
    }
    mjv_freeScene(&impl_->native->scn);
    mj_deleteData(impl_->native->d_passive_);
    impl_->native->d_passive_ = nullptr;
    mj_deleteModel(impl_->native->m_passive_);
    impl_->native->m_passive_ = nullptr;
    throw;
  }
  impl_->running.store(false);
}
bool SimulateViewer::is_ready() const noexcept {
  if (!impl_->running.load() || impl_->native->exitrequest.load()) {
    return false;
  }
  const std::lock_guard<std::recursive_mutex> lock(impl_->native->mtx);
  return impl_->running.load() && !impl_->native->exitrequest.load() &&
         impl_->native->loadrequest == 0 && impl_->native->m_ != nullptr;
}
bool SimulateViewer::is_running() const noexcept {
  return impl_->running.load();
}
void SimulateViewer::request_close() noexcept {
  if (!impl_ || !impl_->native) {
    return;
  }
  try {
    const std::lock_guard<std::recursive_mutex> lock(impl_->native->mtx);
    if (impl_->native->exitrequest.load() != 2) {
      impl_->native->exitrequest.store(1);
    }
  } catch (...) {
  }
}

bool SimulateViewer::sync(bool& state_reset, bool& model_properties_changed, bool state_only) {
  if (&state_reset == &model_properties_changed) {
    state_reset = false;
    return false;
  }
  state_reset = false;
  model_properties_changed = false;
  auto& native = *impl_->native;
  const std::lock_guard<std::recursive_mutex> lock(native.mtx);
  const auto admitted = [&] {
    return impl_->running.load() && !native.exitrequest.load() && native.loadrequest == 0 &&
           native.m_ != nullptr;
  };
  if (!admitted()) {
    return false;
  }
  bool unsupported = false;
  if (native.pending_.save_xml) {
    native.pending_.save_xml.reset();
    unsupported = true;
  }
  if (native.pending_.load_from_history) {
    native.pending_.load_from_history = false;
    unsupported = true;
  }
  if (native.pending_.update_threadpool) {
    native.pending_.update_threadpool = false;
    unsupported = true;
  }
  unsupported |= native.uiloadrequest.exchange(0) != 0;
  unsupported |= native.droploadrequest.exchange(0) != 0;
  unsupported |= detail::discard_invalid_keyframe(
      native.pending_.load_key, native.pending_.save_key, native.key, native.m_->nkey);
  if (unsupported) {
    mju_warning(
        "RoMuJoCo Native: Save XML, model reload/load, history scrub, UI threadpool changes and "
        "invalid keyframe requests are unsupported");
    // A logging handler may have requested close; admission must be rechecked.
    if (!admitted()) {
      return false;
    }
  }
  const bool reset_pending = native.pending_.reset;
  const bool load_pending = native.pending_.load_key;
  const bool save_pending = native.pending_.save_key;
  auto& model = impl_->simulation->model();
  std::array<unsigned char, sizeof(mjOption)> option{};
  std::array<unsigned char, sizeof(mjVisual)> visual{};
  std::array<unsigned char, sizeof(mjStatistic)> statistic{};
  std::memcpy(option.data(), &model.opt, option.size());
  std::memcpy(visual.data(), &model.vis, visual.size());
  std::memcpy(statistic.data(), &model.stat, statistic.size());
  native.Sync(state_only);
  state_reset = reset_pending || load_pending;
  model_properties_changed = save_pending ||
                             std::memcmp(option.data(), &model.opt, option.size()) ||
                             std::memcmp(visual.data(), &model.vis, visual.size()) ||
                             std::memcmp(statistic.data(), &model.stat, statistic.size());
  return true;
}
}  // namespace romujoco::viewer
