#pragma once

#include <romujoco/simulation.hpp>

#include <vector>

namespace example {
// Position hold for the fixed Menagerie G1 fixture, not a balance/walking policy.
class G1Controller {
 public:
  explicit G1Controller(romujoco::Simulation& simulation);
  void reset();
  bool update();

 private:
  romujoco::Simulation& simulation_;
  std::vector<romujoco::Joint> joints_;
  std::vector<romujoco::Actuator> actuators_;
  std::vector<mjtNum> positions_, velocities_, targets_;
};
}  // namespace example
