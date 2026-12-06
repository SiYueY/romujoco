#include <romujoco/simulation.hpp>

#include <utility>

namespace romujoco {

static_assert(mjVERSION_HEADER == 3017000, "RoMuJoCo requires MuJoCo 3.17.0 headers");

namespace {
struct Vfs {
  Vfs() { mj_defaultVFS(&value); }
  ~Vfs() { mj_deleteVFS(&value); }
  Vfs(const Vfs&) = delete;
  Vfs& operator=(const Vfs&) = delete;
  mjVFS value;
};
}  // namespace

void ModelDeleter::operator()(mjModel* model) const noexcept {
  mj_deleteModel(model);
}
void Simulation::DataDeleter::operator()(mjData* data) const noexcept {
  mj_deleteData(data);
}
Simulation::~Simulation() = default;

std::unique_ptr<Simulation> Simulation::from_model(mjModelPtr& model, std::string& error) {
  error.clear();
  if (!model) {
    error = "from_model requires a non-null model owner";
    return nullptr;
  }
  if (mj_version() != mjVERSION_HEADER || mj_version() != 3017000) {
    error = "RoMuJoCo requires MuJoCo header/runtime 3.17.0";
    return nullptr;
  }
  auto simulation = std::unique_ptr<Simulation>(new Simulation);
  simulation->data_.reset(mj_makeData(model.get()));
  if (!simulation->data_) {
    error = "MuJoCo could not create model data";
    return nullptr;
  }
  mj_forward(model.get(), simulation->data_.get());
  simulation->model_ = std::move(model);
  return simulation;
}

std::unique_ptr<Simulation> Simulation::load(std::string_view filename, std::string& error) {
  error.clear();
  if (mj_version() != mjVERSION_HEADER) {
    error = "RoMuJoCo requires MuJoCo header/runtime 3.17.0";
    return nullptr;
  }
  if (filename.empty() || filename.find('\0') != std::string_view::npos) {
    error = "Model path must be nonempty and contain no NUL bytes";
    return nullptr;
  }
  const std::string path(filename);
  Vfs vfs;
  char diagnostic[2048]{};
  mjModelPtr model;
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(nullptr, mj_deleteSpec);
  if (filename.size() >= 4 && filename.substr(filename.size() - 4) == ".mjb") {
    model.reset(mj_loadModel(path.c_str(), &vfs.value));
    if (!model) {
      error = "MuJoCo could not load MJB: " + path;
    }
  } else {
    spec.reset(mj_parse(path.c_str(), nullptr, &vfs.value, diagnostic, sizeof(diagnostic)));
    if (!spec) {
      error = diagnostic[0] ? diagnostic : "MuJoCo could not parse model: " + path;
      return nullptr;
    }
    model.reset(mj_compile(spec.get(), &vfs.value));
    if (!model) {
      const char* message = mjs_getError(spec.get());
      error = message && *message ? message : "MuJoCo could not compile model: " + path;
    }
    for (int i = 0; i < mjs_numWarnings(spec.get()); ++i) {
      mju_warning("%s", mjs_getWarning(spec.get(), i));
    }
  }
  if (!model) {
    return nullptr;
  }
  for (int i = 0; i < model->ntex; ++i) {
    if (model->tex_adr[i] < 0) {
      mjModelPtr embedded(mj_embedAssets(model.get(), diagnostic, sizeof(diagnostic)));
      if (!embedded) {
        error = diagnostic[0] ? diagnostic : "MuJoCo could not embed model assets: " + path;
        return nullptr;
      }
      model = std::move(embedded);
      break;
    }
  }
  return from_model(model, error);
}

void Simulation::reset() {
  mj_resetData(model_.get(), data_.get());
  forward();
}
bool Simulation::reset(int keyframe_id) {
  if (keyframe_id < 0 || keyframe_id >= model_->nkey) {
    return false;
  }
  mj_resetDataKeyframe(model_.get(), data_.get(), keyframe_id);
  forward();
  return true;
}
bool Simulation::reset(std::string_view keyframe_name) {
  if (keyframe_name.empty() || keyframe_name.find('\0') != std::string_view::npos) {
    return false;
  }
  const std::string name(keyframe_name);
  return reset(mj_name2id(model_.get(), mjOBJ_KEY, name.c_str()));
}
void Simulation::step() {
  mj_step(model_.get(), data_.get());
}
void Simulation::forward() {
  mj_forward(model_.get(), data_.get());
}
mjModel& Simulation::model() noexcept {
  return *model_;
}
const mjModel& Simulation::model() const noexcept {
  return *model_;
}
mjData& Simulation::data() noexcept {
  return *data_;
}
const mjData& Simulation::data() const noexcept {
  return *data_;
}
mjtNum Simulation::time() const noexcept {
  return data_->time;
}
ModelInfo Simulation::model_info() const noexcept {
  return ModelInfo(*model_, *data_);
}

}  // namespace romujoco
