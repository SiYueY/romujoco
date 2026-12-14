#include <romujoco/simulation.hpp>
#include <span>

#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <csignal>
#include <iostream>
#include <stdexcept>
#include <type_traits>

namespace {
void check(bool value, const char* message) {
  if (!value)
    throw std::runtime_error(message);
}
std::unique_ptr<romujoco::Simulation> make(const std::string& xml) {
  char diagnostic[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(xml.c_str(), nullptr, diagnostic, sizeof(diagnostic)), mj_deleteSpec);
  check(bool(spec), diagnostic);
  romujoco::mjModelPtr model(mj_compile(spec.get(), nullptr));
  check(bool(model), mjs_getError(spec.get()));
  std::string error;
  auto simulation = romujoco::Simulation::from_model(model, error);
  check(bool(simulation), error.c_str());
  return simulation;
}
template <class Function>
void rejects_name(Function bind) {
  for (const auto& name : {std::string{}, std::string("absent"), std::string("name\0tail", 9)}) {
    bool rejected = false;
    try {
      bind(name);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    check(rejected, "Name convenience must reject invalid name");
  }
}
#ifndef NDEBUG
template <class Function>
void asserts_in_child(Function access) {
  const pid_t pid = fork();
  check(pid >= 0, "fork");
  if (pid == 0) {
    const rlimit no_core{0, 0};
    setrlimit(RLIMIT_CORE, &no_core);
    access();
    _exit(0);
  }
  int status = 0;
  check(waitpid(pid, &status, 0) == pid, "waitpid");
  check(WIFSIGNALED(status) && WTERMSIG(status) == SIGABRT, "Expected Debug identity/id assertion");
}
#endif
}  // namespace

int main() {
  static_assert(!std::is_default_constructible_v<romujoco::Joint>);
  static_assert(!std::is_default_constructible_v<romujoco::Actuator>);
  static_assert(!std::is_default_constructible_v<romujoco::Sensor>);
  static_assert(!std::is_default_constructible_v<romujoco::Body>);
  static_assert(!std::is_default_constructible_v<romujoco::Site>);
  static_assert(!std::is_default_constructible_v<romujoco::Camera>);
  static_assert(std::is_trivially_copyable_v<romujoco::Joint>);
  static_assert(
      std::is_same_v<decltype(std::declval<romujoco::Body>().xpos(std::declval<mjData&>())),
                     std::span<const mjtNum>>);
  auto simulation = make(R"(<mujoco><option gravity="0 0 0"/>
    <worldbody><body name="body"><joint name="joint" type="slide"/>
    <geom name="geom" size=".1"/><site name="site"/><camera name="camera"/>
    </body></worldbody><actuator><motor name="actuator" joint="joint"/></actuator>
    <sensor><jointpos name="sensor" joint="joint"/></sensor>
    <keyframe><key name="keyframe"/></keyframe></mujoco>)");
  const auto info = simulation->model_info();
  check(info.joint_id("joint") == 0 && info.actuator_id("actuator") == 0 &&
            info.sensor_id("sensor") == 0 && info.body_id("body") == 1 &&
            info.site_id("site") == 0 && info.camera_id("camera") == 0 &&
            info.geom_id("geom") == 0 && info.keyframe_id("keyframe") == 0,
        "Native name lookup");
  const std::string substring = "joint not part of name";
  check(info.joint_id(std::string_view(substring.data(), 5)) == 0, "Substring lookup");
  for (auto lookup : {&romujoco::ModelInfo::joint_id, &romujoco::ModelInfo::actuator_id,
                      &romujoco::ModelInfo::sensor_id, &romujoco::ModelInfo::body_id,
                      &romujoco::ModelInfo::site_id, &romujoco::ModelInfo::camera_id,
                      &romujoco::ModelInfo::geom_id, &romujoco::ModelInfo::keyframe_id}) {
    check((info.*lookup)("") == -1 && (info.*lookup)("absent") == -1 &&
              (info.*lookup)(std::string_view("joint\0", 6)) == -1,
          "Invalid lookup returns -1");
  }
  rejects_name([&](auto name) { info.joint(name); });
  rejects_name([&](auto name) { info.actuator(name); });
  rejects_name([&](auto name) { info.sensor(name); });
  rejects_name([&](auto name) { info.body(name); });
  rejects_name([&](auto name) { info.site(name); });
  rejects_name([&](auto name) { info.camera(name); });
  check(info.joint("joint").id() == 0 && info.actuator("actuator").id() == 0 &&
            info.sensor("sensor").id() == 0 && info.body("body").id() == 1 &&
            info.site("site").id() == 0 && info.camera("camera").id() == 0,
        "Typed binding");
  using DataOwner = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
  DataOwner other(mj_makeData(&simulation->model()), mj_deleteData);
  check(bool(other), "Independent data");
  other->qpos[0] = .75;
  mj_forward(&simulation->model(), other.get());
  romujoco::ModelInfo independent(simulation->model(), *other);
  check(independent.joint("joint").qpos(*other)[0] == .75 &&
            info.joint("joint").qpos(simulation->data())[0] == 0,
        "Independent data rebind");
#ifndef NDEBUG
  asserts_in_child([&] { info.joint("joint").qpos(*other); });
  asserts_in_child([&] { info.actuator("actuator").ctrl(*other); });
  asserts_in_child([&] { info.body("body").xpos(*other); });
  asserts_in_child([&] { info.site("site").xpos(*other); });
  asserts_in_child([&] { info.camera("camera").xpos(*other); });
  asserts_in_child([&] { info.joint(-1); });
#endif
  const auto sensors = [](int dimension) {
    return std::string("<mujoco><sensor><user name='first' dim='") + std::to_string(dimension) +
           "'/><user name='second' dim='1'/></sensor></mujoco>";
  };
  auto narrow = make(sensors(1));
  auto wide = make(sensors(3));
  check(narrow->model().signature == wide->model().signature,
        "Native same-signature counterexample");
  check(narrow->model().sensor_adr[1] == 1 && wide->model().sensor_adr[1] == 3,
        "Same signature does not establish sensor layout");
  check(narrow->model_info().sensor("first").sensordata(narrow->data()).size() == 1 &&
            wide->model_info().sensor("first").sensordata(wide->data()).size() == 3,
        "Actual bound layout");
#ifndef NDEBUG
  asserts_in_child([&] { narrow->model_info().sensor("second").sensordata(wide->data()); });
#endif
  std::cout << "ModelInfo lookup, typed binding, independent data and exact identity PASS\n";
}
