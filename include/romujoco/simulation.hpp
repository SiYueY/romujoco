#pragma once

#include <mujoco/mujoco.h>
#include <romujoco/model.hpp>

#include <memory>
#include <string>
#include <string_view>

namespace romujoco {

struct __attribute__((visibility("default"))) ModelDeleter {
  void operator()(mjModel* model) const noexcept;
};
using mjModelPtr = std::unique_ptr<mjModel, ModelDeleter>;

// One authoritative model/data pair. All native references are borrowed.
// Use one writer; end consumers before destroying or replacing this owner.
// Native step/reset/delete/recompile on owned resources is unsupported.
class __attribute__((visibility("default"))) Simulation {
 public:
  static std::unique_ptr<Simulation> load(std::string_view filename, std::string& error);
  // Transfer only after data creation and initial forward have succeeded.
  static std::unique_ptr<Simulation> from_model(mjModelPtr& model, std::string& error);

  Simulation(const Simulation&) = delete;
  Simulation& operator=(const Simulation&) = delete;
  Simulation(Simulation&&) = delete;
  Simulation& operator=(Simulation&&) = delete;
  ~Simulation();

  void reset();
  bool reset(int keyframe_id);
  bool reset(std::string_view keyframe_name);
  // Exactly one native step, with native derived-state freshness semantics.
  void step();
  void forward();

  mjModel& model() noexcept;
  const mjModel& model() const noexcept;
  mjData& data() noexcept;
  const mjData& data() const noexcept;
  mjtNum time() const noexcept;
  ModelInfo model_info() const noexcept;

 private:
  Simulation() = default;
  struct __attribute__((visibility("hidden"))) DataDeleter {
    void operator()(mjData* data) const noexcept;
  };
  mjModelPtr model_;
  std::unique_ptr<mjData, DataDeleter> data_;
};

}  // namespace romujoco
