#pragma once

#include <romujoco/visibility.hpp>

#include <mujoco/mujoco.h>
#include <romujoco/model.hpp>

#include <memory>
#include <string>
#include <string_view>

namespace romujoco {

struct ModelDeleter {
  ROMUJOCO_PUBLIC void operator()(mjModel* model) const noexcept;
};
using mjModelPtr = std::unique_ptr<mjModel, ModelDeleter>;

// One authoritative model/data pair. All native references are borrowed.
// Use one writer; end consumers before destroying or replacing this owner.
// Native step/reset/delete/recompile on owned resources is unsupported.
class Simulation {
 public:
  ROMUJOCO_PUBLIC static std::unique_ptr<Simulation> load(std::string_view filename,
                                                          std::string& error);
  // Transfer only after data creation and initial forward have succeeded.
  ROMUJOCO_PUBLIC static std::unique_ptr<Simulation> from_model(mjModelPtr& model,
                                                                std::string& error);

  Simulation(const Simulation&) = delete;
  Simulation& operator=(const Simulation&) = delete;
  Simulation(Simulation&&) = delete;
  Simulation& operator=(Simulation&&) = delete;
  ROMUJOCO_PUBLIC ~Simulation();

  ROMUJOCO_PUBLIC void reset();
  ROMUJOCO_PUBLIC bool reset(int keyframe_id);
  ROMUJOCO_PUBLIC bool reset(std::string_view keyframe_name);
  // Exactly one native step, with native derived-state freshness semantics.
  ROMUJOCO_PUBLIC void step();
  ROMUJOCO_PUBLIC void forward();

  ROMUJOCO_PUBLIC mjModel& model() noexcept;
  ROMUJOCO_PUBLIC const mjModel& model() const noexcept;
  ROMUJOCO_PUBLIC mjData& data() noexcept;
  ROMUJOCO_PUBLIC const mjData& data() const noexcept;
  ROMUJOCO_PUBLIC mjtNum time() const noexcept;
  ROMUJOCO_PUBLIC ModelInfo model_info() const noexcept;

 private:
  Simulation() = default;
  struct DataDeleter {
    void operator()(mjData* data) const noexcept;
  };
  mjModelPtr model_;
  std::unique_ptr<mjData, DataDeleter> data_;
};

}  // namespace romujoco
