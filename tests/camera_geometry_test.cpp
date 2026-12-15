#include <lodepng.h>
#include <romujoco/simulation.hpp>
#include <romujoco/viewer/camera_capture.hpp>
#include <span>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
void near(mjtNum a, mjtNum b, mjtNum tolerance = 1e-4) {
  if (!(std::abs(a - b) < tolerance)) {
    std::cerr << "near mismatch: " << a << " vs " << b << '\n';
  }
  check(std::abs(a - b) < tolerance, "numeric geometry mismatch");
}
std::unique_ptr<romujoco::Simulation> scene(const std::string& xml) {
  char diagnostic[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXMLString(xml.c_str(), nullptr, diagnostic, sizeof(diagnostic)), mj_deleteSpec);
  check(bool(spec), diagnostic);
  romujoco::mjModelPtr model(mj_compile(spec.get(), nullptr));
  check(bool(model), mjs_getError(spec.get()));
  std::string error;
  auto sim = romujoco::Simulation::from_model(model, error);
  check(bool(sim), error.c_str());
  return sim;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  try {
    using Config = romujoco::viewer::CameraConfig;
    using Frame = romujoco::viewer::CameraFrame;
    using Info = romujoco::viewer::CameraFrameInfo;
    const auto make = [](const mjModel& model, int camera_id, int width, int height,
                         std::string& error) {
      const std::array<Config, 1> configs{{{camera_id, width, height}}};
      return romujoco::viewer::CameraCapture::create(model, configs, error);
    };
    const auto grab = [](romujoco::viewer::CameraCapture& capture, mjData& data, int camera_id,
                         std::span<unsigned char> rgb, std::span<float> depth, std::span<int> ids,
                         Info& info) {
      std::array<Frame, 1> frames{{{camera_id, rgb, depth, ids, {}}}};
      if (!capture.capture(data, frames)) {
        return false;
      }
      info = frames[0].info;
      return true;
    };
    constexpr int kWidth = 128, kHeight = 80;
    auto sim = scene(R"(<mujoco><statistic extent="1"/>
      <visual><global offwidth="128" offheight="80"/><map znear=".01" zfar="50"/></visual>
      <worldbody><camera name="intrinsic" pos="0 0 3" sensorsize=".036 .024" resolution="640 480"
          focal=".04 .03" principal=".0054 -.0024" ipd=".2"/>
        <body mocap="true" pos="1 2 3" quat="1 0 0 1"><camera name="pose"/></body>
        <camera name="overhead" pos="0 0 3"/>
        <light pos="0 0 4"/>
        <geom name="red" type="sphere" size=".3" rgba="1 0 0 1"/>
        <geom name="green" type="box" pos="-.6 .45 0" size=".12 .12 .1" rgba="0 1 0 1"/>
        <geom name="blue" type="box" pos=".6 -.45 0" size=".12 .12 .1" rgba="0 0 1 1"/>
      </worldbody></mujoco>)");
    std::string error;
    const int pose_id = mj_name2id(&sim->model(), mjOBJ_CAMERA, "pose");
    const int overhead_id = mj_name2id(&sim->model(), mjOBJ_CAMERA, "overhead");
    check(pose_id >= 0 && overhead_id >= 0, "fixture cameras");
    auto capture = make(sim->model(), 0, kWidth, kHeight, error);
    check(bool(capture), error.c_str());
    std::vector<unsigned char> rgb(3 * kWidth * kHeight);
    std::vector<float> depth(kWidth * kHeight);
    std::vector<int> ids(kWidth * kHeight);
    romujoco::viewer::CameraFrameInfo info{};
    sim->data().time = 1.25;
    check(grab(*capture, sim->data(), 0, rgb, depth, ids, info), "intrinsic capture");
    near(info.time, 1.25);
    near(info.world_position[0], 0);
    near(info.world_position[1], 0);
    near(info.world_position[2], 3);
    near(info.fx, .04 * kWidth / .036);
    near(info.fy, .03 * kHeight / .024);
    near(info.cx, 44.8);
    near(info.cy, 48);
    near(info.world_from_optical[0], 1);
    near(info.world_from_optical[4], -1);
    near(info.world_from_optical[8], -1);
    double u_sum = 0, v_sum = 0;
    int pixels = 0, boundary_pixels = 0;
    for (int v = 0; v < kHeight; ++v) {
      for (int u = 0; u < kWidth; ++u) {
        const auto i = v * kWidth + u;
        check(ids[i] >= -1 && ids[i] <= 2, "non-geom/background mapping");
        if (ids[i] == 0) {
          u_sum += u + .5;
          v_sum += v + .5;
          ++pixels;
        }
        if (ids[i] == -1 && !std::isinf(depth[i])) {
          // Native color/depth uses MSAA; ID-color explicitly disables it.
          // Their silhouette coverage can differ by one pixel at a geom edge.
          bool adjacent = false;
          for (int dv = -1; dv <= 1; ++dv) {
            for (int du = -1; du <= 1; ++du) {
              if (v + dv >= 0 && v + dv < kHeight && u + du >= 0 && u + du < kWidth &&
                  ids[(v + dv) * kWidth + u + du] >= 0) {
                adjacent = true;
              }
            }
          }
          check(adjacent, "finite depth in clear background");
          ++boundary_pixels;
        }
      }
    }
    check(pixels > 100, "red sphere pixels");
    check(ids[0] == -1 && std::isinf(depth[0]) && ids.back() == -1 && std::isinf(depth.back()),
          "clear background mapping");
    near(u_sum / pixels, info.cx, .2);
    near(v_sum / pixels, info.cy, .2);
    const auto check_marker = [&](mjtNum x, mjtNum y, int id, int channel) {
      const auto u = static_cast<int>(std::floor(info.fx * x / 3 + info.cx));
      const auto v = static_cast<int>(std::floor(info.fy * (-y) / 3 + info.cy));
      const auto index = v * kWidth + u;
      check(ids[index] == id, "top-left/projected marker segmentation");
      check(rgb[3 * index + channel] > rgb[3 * index + (channel + 1) % 3] + 20,
            "top-left RGB channel/row order");
      near(depth[index], 2.9, .003);
    };
    check_marker(-.6, .45, 1, 1);
    check_marker(.6, -.45, 2, 2);
    for (int u : {43, 47, 51}) {
      const int v = 48;
      const auto index = v * kWidth + u;
      const auto x = (u + .5 - info.cx) / info.fx, y = (v + .5 - info.cy) / info.fy;
      const auto a = 1 + x * x + y * y;
      const auto expected = (3 - std::sqrt(9 - a * (9 - .09))) / a;
      check(ids[index] == 0, "analytic sphere sample");
      near(depth[index], expected, .006);
    }
    check(lodepng::encode(argv[1], rgb, kWidth, kHeight, LCT_RGB) == 0, "image evidence");
    std::cout
        << "Nonzero frustum width, averaged mono IPD=.2, noncenter/aspect/pixel centers PASS; fx="
        << info.fx << " fy=" << info.fy << " cx=" << info.cx << " cy=" << info.cy
        << " centroid=" << u_sum / pixels << ',' << v_sum / pixels
        << " depth=" << depth[48 * kWidth + 44]
        << " native_msaa_boundary_pixels=" << boundary_pixels << '\n';
    capture.reset();
    auto pose = make(sim->model(), pose_id, 64, 64, error);
    check(bool(pose), error.c_str());
    std::vector<float> pose_depth(64 * 64);
    check(grab(*pose, sim->data(), pose_id, {}, pose_depth, {}, info), "pose capture");
    near(info.world_position[0], 1);
    near(info.world_position[1], 2);
    near(info.world_position[2], 3);
    near(info.world_from_optical[0], 0);
    near(info.world_from_optical[3], 1);
    near(info.world_from_optical[1], 1);
    const auto old_fx = info.fx;
    pose.reset();
    sim->model().cam_fovy[pose_id] = 30;  // Contract requires explicit recreation.
    pose = make(sim->model(), pose_id, 64, 64, error);
    check(pose && grab(*pose, sim->data(), pose_id, {}, pose_depth, {}, info),
          "projection recreate");
    check(info.fx > old_fx, "projection changed");
    sim->data().mocap_pos[0] = 2;
    check(grab(*pose, sim->data(), pose_id, {}, pose_depth, {}, info), "stale derived capture");
    near(info.world_position[0], 1);
    sim->forward();
    check(grab(*pose, sim->data(), pose_id, {}, pose_depth, {}, info), "fresh derived capture");
    near(info.world_position[0], 2);
    near(info.time, 1.25);
    auto nongeom = scene(R"(<mujoco><worldbody><camera pos="0 0 3"/>
      <site name="a" pos="-.3 0 0"/><site name="b" pos=".3 0 0"/>
      </worldbody><tendon><spatial width=".05"><site site="a"/><site site="b"/></spatial></tendon></mujoco>)");
    auto tendon_camera = make(nongeom->model(), 0, 64, 64, error);
    check(bool(tendon_camera), error.c_str());
    std::vector<int> nongeom_ids(64 * 64);
    check(grab(*tendon_camera, nongeom->data(), 0, {}, pose_depth, nongeom_ids, info),
          "nongeom capture");
    check(std::all_of(nongeom_ids.begin(), nongeom_ids.end(), [](auto id) { return id == -1; }),
          "tendon is not a geom ID");
    check(std::any_of(pose_depth.begin(), pose_depth.end(),
                      [](auto value) { return std::isfinite(value); }),
          "nongeom depth");
    // One native spatial tendon can generate more visual segments than the
    // conservative scene capacity. This is actual truncation, not a mock.
    std::string large =
        R"(<mujoco><worldbody><camera pos="0 0 3"/><site name="a" pos="0 0 0"/><site name="b" pos=".1 0 0"/></worldbody><tendon><spatial width=".001">)";
    for (int i = 0; i < 1500; ++i) {
      large += i % 2 ? "<site site=\"b\"/>" : "<site site=\"a\"/>";
    }
    large += "</spatial></tendon></mujoco>";
    auto crowded = scene(large);
    auto limited = make(crowded->model(), 0, 64, 64, error);
    check(bool(limited), error.c_str());
    std::fill(pose_depth.begin(), pose_depth.end(), 123);
    info.time = 123;
    check(!grab(*limited, crowded->data(), 0, {}, pose_depth, {}, info),
          "truncated scene published");
    check(info.time == 123 && std::all_of(pose_depth.begin(), pose_depth.end(),
                                          [](auto value) { return value == 123; }),
          "truncation wrote output");
    check(!grab(*limited, crowded->data(), 0, {}, pose_depth, {}, info),
          "failed owner stays invalid");
    check(info.time == 123 && std::all_of(pose_depth.begin(), pose_depth.end(),
                                          [](auto value) { return value == 123; }),
          "invalidated owner does not write");
    // Heterogeneous multi-camera batch, caller-ordered subset and duplicate rejection.
    const std::array<Config, 2> multi_configs{{{0, 128, 80}, {overhead_id, 64, 48}}};
    auto multi = romujoco::viewer::CameraCapture::create(sim->model(), multi_configs, error);
    check(bool(multi), error.c_str());
    std::vector<unsigned char> near_rgb(3 * 64 * 48), far_rgb(3 * 128 * 80);
    std::vector<float> near_depth(64 * 48), far_depth(128 * 80);
    std::vector<int> near_ids(64 * 48), far_ids(128 * 80);
    std::array<Frame, 2> multi_frames{
        {{overhead_id, near_rgb, near_depth, near_ids, {}}, {0, far_rgb, far_depth, far_ids, {}}}};
    check(multi->capture(sim->data(), multi_frames), "heterogeneous multi-camera batch");
    check(multi_frames[0].info.time == sim->time() && multi_frames[1].info.time == sim->time(),
          "multi-camera capture time");
    check(std::isfinite(multi_frames[0].info.fx) && std::isfinite(multi_frames[1].info.fx) &&
              multi_frames[0].info.fx > 0 && multi_frames[1].info.fx > 0,
          "multi-camera intrinsics");
    const auto near_finite = std::count_if(near_depth.begin(), near_depth.end(),
                                           [](auto value) { return std::isfinite(value); });
    const auto far_finite = std::count_if(far_depth.begin(), far_depth.end(),
                                          [](auto value) { return std::isfinite(value); });
    check(near_finite > 0 && far_finite > 0, "multi-camera independent scenes");
    std::array<Frame, 1> subset{{{0, far_rgb, far_depth, far_ids, {}}}};
    check(multi->capture(sim->data(), subset), "multi-camera subset");
    far_ids.assign(far_ids.size(), 66);
    std::array<Frame, 2> duplicate{
        {{0, far_rgb, far_depth, far_ids, {}}, {0, far_rgb, far_depth, far_ids, {}}}};
    check(!multi->capture(sim->data(), duplicate) &&
              std::all_of(far_ids.begin(), far_ids.end(), [](auto value) { return value == 66; }),
          "duplicate camera ids reject without writes");
    // A later invalid frame must not touch even the earlier valid frame.
    std::fill(far_rgb.begin(), far_rgb.end(), 44);
    std::fill(far_depth.begin(), far_depth.end(), 44);
    std::fill(far_ids.begin(), far_ids.end(), 44);
    std::array<Frame, 2> late_invalid{{
        {0, far_rgb, far_depth, far_ids, {44, {}, {}, 44, 44, 44, 44}},
        {overhead_id, {near_rgb.data(), 1}, {}, {}, {}},
    }};
    check(!multi->capture(sim->data(), late_invalid) &&
              std::all_of(far_rgb.begin(), far_rgb.end(), [](auto v) { return v == 44; }) &&
              std::all_of(far_depth.begin(), far_depth.end(), [](auto v) { return v == 44; }) &&
              std::all_of(far_ids.begin(), far_ids.end(), [](auto v) { return v == 44; }) &&
              late_invalid[0].info.time == 44 && late_invalid[0].info.fx == 44,
          "Later bad frame must leave the entire batch untouched");
    check(multi->capture(sim->data(), multi_frames), "Preflight failure keeps owner valid");

    auto overlay = scene(R"(<mujoco><worldbody><camera pos="0 0 3"/>
      <light pos="0 0 4"/><body><joint type="slide" axis="1 0 0"/>
      <geom size=".3" rgba="1 0 0 1"/><site pos=".6 0 0" size=".15" rgba="0 1 0 1"/>
      </body></worldbody></mujoco>)");
    auto overlay_camera = make(overlay->model(), 0, 64, 64, error);
    check(bool(overlay_camera), error.c_str());
    std::vector<unsigned char> overlay_rgb(3 * 64 * 64);
    check(grab(*overlay_camera, overlay->data(), 0, overlay_rgb, pose_depth, nongeom_ids, info),
          "Default dynamic scene");
    const auto opaque_rgb = overlay_rgb;
    mjvOption option;
    mjv_defaultOption(&option);
    option.flags[mjVIS_TRANSPARENT] = 1;
    option.flags[mjVIS_JOINT] = 1;
    check(overlay_camera->set_scene_option(option), "Set transparency and joint overlay");
    mjv_defaultOption(&option);  // Owner must have copied, not borrowed, the option.
    check(grab(*overlay_camera, overlay->data(), 0, overlay_rgb, pose_depth, nongeom_ids, info) &&
              overlay_rgb != opaque_rgb &&
              std::all_of(nongeom_ids.begin(), nongeom_ids.end(),
                          [](auto v) { return v == -1 || v == 0; }),
          "Actual configured transparent/auxiliary rendering, only model geom IDs");
    check(
        overlay_camera->set_scene_option(option) &&
            grab(*overlay_camera, overlay->data(), 0, overlay_rgb, pose_depth, nongeom_ids, info) &&
            overlay_rgb == opaque_rgb,
        "Default option restores rendering");
    std::cout << "Pose/projection recreate/capacity/multi-camera subset PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
