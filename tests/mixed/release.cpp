#include <romujoco/joint.hpp>
mjtNum release_access(const romujoco::Joint& j, const mjData& d) {
  return j.qpos(d)[0];
}
