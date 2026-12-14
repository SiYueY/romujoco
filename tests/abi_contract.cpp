#include <romujoco/lidar.hpp>
#include <romujoco/stepper.hpp>
#include <romujoco/timing.hpp>
#include <romujoco/viewer/camera_capture.hpp>
#include <romujoco/viewer/simulate_viewer.hpp>
#include <romujoco/viewer/web_viewer.hpp>
#include <span>

#include <link.h>

#include <cstddef>
#include <filesystem>
#include <iostream>
#include <map>
#include <set>
#include <type_traits>

using namespace romujoco;
using namespace romujoco::viewer;

#define SIGNATURE(Type, Method, Expected) \
  static_assert(std::is_same_v<decltype(&Type::Method), Expected>)

using JointRead = bool (JointGroup::*)(const mjData&, std::span<mjtNum>) const noexcept;
SIGNATURE(JointGroup, read_qpos, JointRead);
SIGNATURE(JointGroup, read_qvel, JointRead);
SIGNATURE(JointGroup, read_qacc, JointRead);
SIGNATURE(JointGroup, read_qfrc_bias, JointRead);
SIGNATURE(JointGroup, read_qfrc_actuator, JointRead);
using ActuatorRead = bool (ActuatorGroup::*)(const mjData&, std::span<mjtNum>) const noexcept;
SIGNATURE(ActuatorGroup, read_ctrl, ActuatorRead);
SIGNATURE(ActuatorGroup, read_act, ActuatorRead);
SIGNATURE(ActuatorGroup, read_force, ActuatorRead);
SIGNATURE(ActuatorGroup, read_length, ActuatorRead);
SIGNATURE(ActuatorGroup, read_velocity, ActuatorRead);
SIGNATURE(ActuatorGroup, write_ctrl,
          bool (ActuatorGroup::*)(mjData&, std::span<const mjtNum>) const noexcept);
SIGNATURE(SensorGroup, read_sensordata,
          bool (SensorGroup::*)(const mjData&, std::span<mjtNum>) const noexcept);
SIGNATURE(JointGroup, qpos_count, std::size_t (JointGroup::*)() const noexcept);
SIGNATURE(JointGroup, dof_count, std::size_t (JointGroup::*)() const noexcept);
SIGNATURE(ActuatorGroup, ctrl_count, std::size_t (ActuatorGroup::*)() const noexcept);
SIGNATURE(ActuatorGroup, act_count, std::size_t (ActuatorGroup::*)() const noexcept);
SIGNATURE(ActuatorGroup, out_count, std::size_t (ActuatorGroup::*)() const noexcept);
SIGNATURE(SensorGroup, sensordata_count, std::size_t (SensorGroup::*)() const noexcept);
static_assert(std::is_same_v<decltype(static_cast<std::span<const Joint> (JointGroup::*)()
                                                      const& noexcept>(&JointGroup::joints)),
                             std::span<const Joint> (JointGroup::*)() const& noexcept>);
static_assert(std::is_same_v<decltype(static_cast<std::span<const Actuator> (ActuatorGroup::*)()
                                                      const& noexcept>(&ActuatorGroup::actuators)),
                             std::span<const Actuator> (ActuatorGroup::*)() const& noexcept>);
static_assert(std::is_same_v<decltype(static_cast<std::span<const Sensor> (SensorGroup::*)()
                                                      const& noexcept>(&SensorGroup::sensors)),
                             std::span<const Sensor> (SensorGroup::*)() const& noexcept>);
SIGNATURE(CameraCapture, create,
          std::unique_ptr<CameraCapture> (*)(const mjModel&, std::span<const CameraConfig>,
                                             std::string&));
SIGNATURE(CameraCapture, capture, bool (CameraCapture::*)(mjData&, std::span<CameraFrame>));
SIGNATURE(CameraCapture, set_scene_option, bool (CameraCapture::*)(const mjvOption&) noexcept);
SIGNATURE(SimulateViewer, sync, bool (SimulateViewer::*)(bool&, bool&, bool));
SIGNATURE(SimulateViewer, request_close, void (SimulateViewer::*)() noexcept);
SIGNATURE(WebViewer, refresh_model, bool (WebViewer::*)(std::string&));
SIGNATURE(PeriodicTrigger, poll_due, bool (PeriodicTrigger::*)(mjtNum) noexcept);

static_assert(std::is_same_v<decltype(static_cast<JointGroup (ModelInfo::*)(std::span<const int>)
                                                      const>(&ModelInfo::bind_joints)),
                             JointGroup (ModelInfo::*)(std::span<const int>) const>);
static_assert(std::is_same_v<decltype(static_cast<ActuatorGroup (ModelInfo::*)(std::span<const int>)
                                                      const>(&ModelInfo::bind_actuators)),
                             ActuatorGroup (ModelInfo::*)(std::span<const int>) const>);
static_assert(std::is_same_v<decltype(static_cast<SensorGroup (ModelInfo::*)(std::span<const int>)
                                                      const>(&ModelInfo::bind_sensors)),
                             SensorGroup (ModelInfo::*)(std::span<const int>) const>);
using Ids = std::vector<int> (ModelInfo::*)(int) const;
SIGNATURE(ModelInfo, subtree_body_ids, Ids);
SIGNATURE(ModelInfo, subtree_joint_ids, Ids);
SIGNATURE(ModelInfo, subtree_site_ids, Ids);
SIGNATURE(ModelInfo, subtree_camera_ids, Ids);
SIGNATURE(ModelInfo, direct_joint_actuator_ids, Ids);
SIGNATURE(ModelInfo, actuator_transmission, ActuatorTransmission (ModelInfo::*)(int) const);
SIGNATURE(ModelInfo, sensor_association, SensorAssociation (ModelInfo::*)(int) const);
static_assert(std::is_same_v<decltype(static_cast<ActuatorGroup (ModelInfo::*)(const JointGroup&)
                                                      const>(&ModelInfo::bind_actuators)),
                             ActuatorGroup (ModelInfo::*)(const JointGroup&) const>);

#if defined(__linux__) && defined(__x86_64__) && defined(__GLIBCXX__) && _GLIBCXX_USE_CXX11_ABI == 1
// Compared against the actual Git 9319f77 public declarations by IR.
#define LAYOUT(Type, Size, Alignment) \
  static_assert(sizeof(Type) == Size && alignof(Type) == Alignment)
LAYOUT(std::span<mjtNum>, 16, 8);
LAYOUT(JointGroup, 48, 8);
LAYOUT(ActuatorGroup, 56, 8);
LAYOUT(SensorGroup, 40, 8);
LAYOUT(CameraFrame, 192, 8);
LAYOUT(Simulation, 16, 8);
LAYOUT(ModelInfo, 16, 8);
LAYOUT(Joint, 32, 8);
LAYOUT(Actuator, 40, 8);
LAYOUT(Sensor, 24, 8);
LAYOUT(Body, 16, 8);
LAYOUT(Site, 16, 8);
LAYOUT(Camera, 16, 8);
LAYOUT(Stepper, 56, 8);
LAYOUT(Stepper::Status, 4, 4);
LAYOUT(PeriodicTrigger, 48, 8);
LAYOUT(Lidar, 144, 8);
LAYOUT(LidarConfig, 56, 8);
LAYOUT(LidarFrameInfo, 104, 8);
LAYOUT(CameraCapture, 8, 8);
LAYOUT(CameraFrameInfo, 136, 8);
static_assert(offsetof(LidarConfig, angle_min) == 0 && offsetof(LidarConfig, angle_max) == 8 &&
              offsetof(LidarConfig, num_rays) == 16 && offsetof(LidarConfig, range_min) == 24 &&
              offsetof(LidarConfig, range_max) == 32 && offsetof(LidarConfig, geom_group) == 40 &&
              offsetof(LidarConfig, include_static) == 46 &&
              offsetof(LidarConfig, body_exclude) == 48);
static_assert(offsetof(LidarFrameInfo, time) == 0 &&
              offsetof(LidarFrameInfo, world_position) == 8 &&
              offsetof(LidarFrameInfo, world_from_sensor) == 32);
static_assert(offsetof(CameraFrameInfo, time) == 0 &&
              offsetof(CameraFrameInfo, world_position) == 8 &&
              offsetof(CameraFrameInfo, world_from_optical) == 32 &&
              offsetof(CameraFrameInfo, fx) == 104 && offsetof(CameraFrameInfo, fy) == 112 &&
              offsetof(CameraFrameInfo, cx) == 120 && offsetof(CameraFrameInfo, cy) == 128);
#endif

int main(int argc, char** argv) {
  if (argc == 3) {
    std::string error;
    auto simulation = Simulation::load(argv[1], error);
    if (!simulation || mj_version() != 3017000) {
      return 1;
    }
    // Actual calls force Core and Viewer into this process, not just a link
    // preview. Empty Camera configuration is a recoverable validation error.
    auto rejected = CameraCapture::create(simulation->model(), {}, error);
    if (rejected || error.empty()) {
      return 1;
    }
    using Paths = std::map<std::string, std::set<std::filesystem::path>>;
    Paths paths;
    dl_iterate_phdr(
        [](dl_phdr_info* info, std::size_t, void* user) {
          std::filesystem::path path(info->dlpi_name);
          const auto name = path.filename().string();
          if (name == "libromujoco.so.3.17.0" || name == "libromujoco_viewer.so.3.17.0" ||
              name == "libmujoco.so.3.17.0") {
            static_cast<Paths*>(user)->operator[](name).insert(std::filesystem::canonical(path));
          }
          return 0;
        },
        &paths);
    const std::filesystem::path prefix(argv[2]);
    for (const auto* name :
         {"libromujoco.so.3.17.0", "libromujoco_viewer.so.3.17.0", "libmujoco.so.3.17.0"}) {
      const auto folder =
          std::string_view(name) == "libmujoco.so.3.17.0" ? "third_party/mujoco/lib" : "lib";
      const auto expected = std::filesystem::canonical(prefix / folder / name);
      if (paths[name] != std::set<std::filesystem::path>{expected}) {
        std::cerr << "Unexpected process mapping for " << name << '\n';
        return 1;
      }
      std::cout << "Actual mapped " << expected << '\n';
    }
  }
  std::cout << "Frozen C++ declarations / retained type layouts PASS\n";
}
