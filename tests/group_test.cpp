#include <romujoco/simulation.hpp>

#include <algorithm>
#include <array>
#include <cstdlib>
#include <iostream>
#include <new>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace {
bool track_allocations = false;
std::size_t allocations = 0;
void check(bool value, const char* message) {
  if (!value)
    throw std::runtime_error(message);
}
template <class Function>
bool throws_invalid(Function&& function) {
  try {
    function();
  } catch (const std::invalid_argument&) {
    return true;
  }
  return false;
}
}  // namespace
void* operator new(std::size_t size) {
  if (track_allocations)
    ++allocations;
  if (void* memory = std::malloc(size ? size : 1))
    return memory;
  throw std::bad_alloc();
}
void operator delete(void* memory) noexcept {
  std::free(memory);
}
void operator delete(void* memory, std::size_t) noexcept {
  std::free(memory);
}

int main(int argc, char** argv) {
  if (argc != 4)
    return 1;
  try {
    std::string error;
    auto simulation = romujoco::Simulation::load(argv[1], error);
    check(bool(simulation), error.c_str());
    auto& model = simulation->model();
    auto& data = simulation->data();
    auto info = simulation->model_info();

    const std::array<std::string_view, 3> joint_names{"hinge", "ball", "hinge"};
    auto joints = info.bind_joints(joint_names);
    check(joints.size() == 3 && joints.qpos_count() == 6 && joints.dof_count() == 5,
          "JointGroup counts");
    check(joints.joints()[0].id() == info.joint_id("hinge") &&
              joints.joints()[1].id() == info.joint_id("ball") &&
              joints.joints()[2].id() == info.joint_id("hinge"),
          "JointGroup caller order");
    std::array<mjtNum, 6> group_qpos{}, gathered_qpos{};
    std::array<mjtNum, 5> group_qvel{}, gathered_qvel{};
    check(joints.read_qpos(data, group_qpos) && joints.read_qvel(data, group_qvel),
          "JointGroup read");
    check(romujoco::gather_qpos(joints.joints(), data, gathered_qpos) &&
              romujoco::gather_qvel(joints.joints(), data, gathered_qvel) &&
              group_qpos == gathered_qpos && group_qvel == gathered_qvel,
          "JointGroup equals gather");
    check(joints.read_qacc(data, group_qvel) && joints.read_qfrc_bias(data, group_qvel) &&
              joints.read_qfrc_actuator(data, group_qvel),
          "JointGroup derived reads");
    group_qpos.fill(33);
    check(!joints.read_qpos(data, {group_qpos.data(), group_qpos.size() - 1}) &&
              std::all_of(group_qpos.begin(), group_qpos.end(), [](auto x) { return x == 33; }),
          "JointGroup length failure no-write");

    const std::array<int, 3> actuator_ids{4, 2, 1};
    auto actuators = info.bind_actuators(actuator_ids);
    check(actuators.size() == 3 && actuators.ctrl_count() == 7 && actuators.act_count() == 1 &&
              actuators.out_count() == 5,
          "ActuatorGroup independent counts");
    std::array<mjtNum, 7> ctrl{1, 2, 3, .1, .2, .3, 4};
    check(actuators.write_ctrl(data, ctrl) && data.ctrl[model.actuator_ctrladr[4]] == 1 &&
              data.ctrl[model.actuator_ctrladr[2]] == .1 &&
              data.ctrl[model.actuator_ctrladr[1]] == 4,
          "ActuatorGroup caller-order write");
    std::array<mjtNum, 7> ctrl_read{};
    std::array<mjtNum, 5> force{}, length{}, velocity{};
    std::array<mjtNum, 1> act_only{};
    check(actuators.read_ctrl(data, ctrl_read) && ctrl_read == ctrl, "ActuatorGroup ctrl read");
    check(actuators.read_force(data, force) && actuators.read_length(data, length) &&
              actuators.read_velocity(data, velocity),
          "ActuatorGroup output reads");
    check(actuators.read_act(data, act_only), "ActuatorGroup activation read");
    force.fill(55);
    check(!actuators.read_force(data, {force.data(), force.size() - 1}) &&
              std::all_of(force.begin(), force.end(), [](auto x) { return x == 55; }),
          "ActuatorGroup length failure no-write");
    const std::array<int, 2> duplicate_ids{4, 4};
    check(throws_invalid([&] { info.bind_actuators(duplicate_ids); }),
          "ActuatorGroup rejects overlapping ctrl");
    const std::array<int, 2> zero_ids{0, 0};
    auto zero = info.bind_actuators(zero_ids);
    check(zero.size() == 2 && zero.ctrl_count() == 0 && zero.read_ctrl(data, {}) &&
              zero.write_ctrl(data, {}),
          "Zero-width ctrl blocks may repeat");

    auto empty = info.bind_joints(romujoco::ArrayView<const int>{});
    check(empty.size() == 0 && empty.qpos_count() == 0 && empty.joints().empty() &&
              empty.read_qpos(data, {}),
          "Valid empty JointGroup");
    auto moved = std::move(empty);
    check(empty.size() == 0 && !empty.read_qpos(data, {}) && moved.size() == 0,
          "Moved-from group rejects access");
    auto& alias = moved;
    moved = std::move(alias);
    check(moved.size() == 0 && moved.read_qpos(data, {}), "Self-move remains valid");

    auto other = romujoco::Simulation::load(argv[1], error);
    check(bool(other), error.c_str());
    group_qpos.fill(77);
    check(!joints.read_qpos(other->data(), group_qpos) &&
              std::all_of(group_qpos.begin(), group_qpos.end(), [](auto x) { return x == 77; }),
          "Wrong data identity rejected without write");

    const auto hinge_actuators = info.direct_joint_actuator_ids(info.joint_id("hinge"));
    check(hinge_actuators.size() == 2 && hinge_actuators[0] == 0 && hinge_actuators[1] == 3,
          "Direct joint actuator relationship");
    const auto transmission = info.actuator_transmission(4);
    check(transmission.type == model.actuator_trntype[4] &&
              transmission.target_ids[0] == model.actuator_trnid[8] &&
              transmission.target_ids[1] == model.actuator_trnid[9],
          "Native actuator transmission");
    check(throws_invalid([&] { info.bind_actuators(joints); }),
          "Strict pairing rejects multiple indirect candidates");
    check(throws_invalid([&] { info.direct_joint_actuator_ids(-1); }),
          "Invalid relationship id throws");

    const std::vector<int> world_bodies = info.subtree_body_ids(0);
    check(world_bodies.size() == static_cast<std::size_t>(model.nbody) &&
              world_bodies.front() == 0 && world_bodies.back() == model.nbody - 1,
          "World subtree includes every body in native order");
    const auto ball_body = info.body_id("ball");
    if (ball_body >= 0) {
      const auto subtree = info.subtree_body_ids(ball_body);
      check(!subtree.empty() && std::is_sorted(subtree.begin(), subtree.end()) &&
                std::binary_search(subtree.begin(), subtree.end(), ball_body),
            "Body subtree root-inclusive native order");
    }

    auto observation = romujoco::Simulation::load(argv[2], error);
    check(bool(observation), error.c_str());
    auto sensor_info = observation->model_info();
    const std::array<std::string_view, 5> sensor_names{"current", "position", "delayed", "history",
                                                       "interval"};
    auto sensors = sensor_info.bind_sensors(sensor_names);
    check(sensors.size() == 5 && sensors.sensordata_count() == 7, "SensorGroup dimensions");
    std::array<mjtNum, 7> sensordata{};
    observation->forward();
    check(sensors.read_sensordata(observation->data(), sensordata), "SensorGroup read");
    std::size_t offset = 0;
    for (const auto& sensor : sensors.sensors()) {
      const auto block = sensor.sensordata(observation->data());
      check(std::equal(block.begin(), block.end(), sensordata.begin() + offset),
            "SensorGroup native concatenation");
      offset += block.size();
    }
    const auto association = sensor_info.sensor_association(sensor_info.sensor_id("position"));
    const auto& omodel = observation->model();
    const int position_id = sensor_info.sensor_id("position");
    check(association.object_type == omodel.sensor_objtype[position_id] &&
              association.object_id == omodel.sensor_objid[position_id] &&
              association.reference_type == omodel.sensor_reftype[position_id] &&
              association.reference_id == omodel.sensor_refid[position_id],
          "Native sensor association");
    const auto moving = sensor_info.body_id("moving");
    check(sensor_info.subtree_joint_ids(moving).size() == 1 &&
              sensor_info.subtree_site_ids(moving).size() == 1 &&
              sensor_info.subtree_camera_ids(moving).size() == 1,
          "Subtree joints/sites/cameras");
    sensordata.fill(88);
    check(!sensors.read_sensordata(simulation->data(), sensordata) &&
              std::all_of(sensordata.begin(), sensordata.end(), [](auto x) { return x == 88; }),
          "SensorGroup wrong data no-write");

    auto paired = romujoco::Simulation::load(argv[3], error);
    check(bool(paired), error.c_str());
    auto paired_info = paired->model_info();
    const std::array<std::string_view, 1> slide_name{"slide"};
    auto paired_joints = paired_info.bind_joints(slide_name);
    auto paired_actuators = paired_info.bind_actuators(paired_joints);
    check(paired_actuators.size() == 1 && paired_actuators.ctrl_count() == 1 &&
              paired_actuators.act_count() == 0,
          "Strict direct joint/actuator pairing");
    const std::array<mjtNum, 1> target{.25};
    check(paired_actuators.write_ctrl(paired->data(), target) && paired->data().ctrl[0] == .25,
          "Strict paired control write");
    auto paired_empty =
        paired_info.bind_actuators(paired_info.bind_joints(romujoco::ArrayView<const int>{}));
    check(paired_empty.size() == 0 && paired_empty.ctrl_count() == 0,
          "Strict pairing accepts an empty group");

    track_allocations = true;
    for (int i = 0; i < 1000; ++i) {
      check(joints.read_qpos(data, group_qpos) && joints.read_qvel(data, group_qvel) &&
                actuators.read_ctrl(data, ctrl_read) &&
                sensors.read_sensordata(observation->data(), sensordata),
            "Group hot path");
    }
    track_allocations = false;
    check(allocations == 0, "Group hot path must not allocate");
    std::cout << "Joint/Actuator/SensorGroup, relations, strict pairing and no-allocation PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
