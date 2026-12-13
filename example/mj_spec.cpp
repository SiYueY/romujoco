#include <romujoco/simulation.hpp>

#include <iostream>
#include <memory>
#include <string>

int main() {
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> base(mj_makeSpec(), mj_deleteSpec);
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> child(mj_makeSpec(), mj_deleteSpec);
  if (!base || !child) {
    std::cerr << "MjSpec allocation failed\n";
    return 1;
  }
  auto* base_world = mjs_findBody(base.get(), "world");
  auto* child_world = mjs_findBody(child.get(), "world");
  auto* base_body = mjs_addBody(base_world, nullptr);
  auto* child_body = mjs_addBody(child_world, nullptr);
  mjs_setName(base_body->element, "base");
  mjs_setName(child_body->element, "arm");
  mjs_addFreeJoint(child_body);
  auto* geom = mjs_addGeom(child_body, nullptr);
  geom->size[0] = .05;
  if (!mjs_attach(base_world->element, child.get()->element, "attached_", "")) {
    std::cerr << "MjSpec attach failed: " << mjs_getError(base.get()) << '\n';
    return 1;
  }
  romujoco::mjModelPtr model(mj_compile(base.get(), nullptr));
  if (!model) {
    std::cerr << mjs_getError(base.get()) << '\n';
    return 1;
  }
  std::string error;
  auto simulation = romujoco::Simulation::from_model(model, error);
  if (!simulation) {
    std::cerr << error << '\n';
    return 1;
  }
  const int attached = simulation->model_info().body_id("attached_arm");
  if (attached < 0) {
    std::cerr << "Attached body missing\n";
    return 1;
  }
  simulation->forward();
  std::cout << "MjSpec prefix attach/compile/from_model PASS; bodies=" << simulation->model().nbody
            << " attached=" << attached << '\n';
}
