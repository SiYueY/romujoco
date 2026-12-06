#include <lodepng.h>
#include <romujoco/simulation.hpp>
#include <romujoco/viewer/camera_capture.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void check(bool value, const char* message) {
  if (!value)
    throw std::runtime_error(message);
}
void near(mjtNum a, mjtNum b, mjtNum tolerance = 1e-4) {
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
  if (argc != 2)
    return 1;
  try {
    constexpr int kWidth = 128, kHeight = 80;
    auto sim = scene(R"(<mujoco><statistic extent="1"/>
      <visual><global offwidth="128" offheight="80"/><map znear=".01" zfar="50"/></visual>
      <worldbody><camera name="intrinsic" pos="0 0 3" sensorsize=".036 .024" resolution="640 480"
          focal=".04 .03" principal=".0054 -.0024" ipd=".2"/>
        <body mocap="true" pos="1 2 3" quat="1 0 0 1"><camera name="pose"/></body>
        <light pos="0 0 4"/>
        <geom name="red" type="sphere" size=".3" rgba="1 0 0 1"/>
        <geom name="green" type="box" pos="-.6 .45 0" size=".12 .12 .1" rgba="0 1 0 1"/>
        <geom name="blue" type="box" pos=".6 -.45 0" size=".12 .12 .1" rgba="0 0 1 1"/>
      </worldbody></mujoco>)");
    std::string error;
    auto capture = romujoco::viewer::CameraCapture::create(sim->model(), 0, kWidth, kHeight, error);
    check(bool(capture), error.c_str());
    std::vector<unsigned char> rgb(3 * kWidth * kHeight);
    std::vector<float> depth(kWidth * kHeight);
    std::vector<int> ids(kWidth * kHeight);
    romujoco::viewer::CameraFrameInfo info{};
    sim->data().time = 1.25;
    check(capture->capture(sim->data(), rgb, depth, ids, info), "intrinsic capture");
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
    for (int v = 0; v < kHeight; ++v)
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
          for (int dv = -1; dv <= 1; ++dv)
            for (int du = -1; du <= 1; ++du) {
              if (v + dv >= 0 && v + dv < kHeight && u + du >= 0 && u + du < kWidth &&
                  ids[(v + dv) * kWidth + u + du] >= 0)
                adjacent = true;
            }
          check(adjacent, "finite depth in clear background");
          ++boundary_pixels;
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
    auto pose = romujoco::viewer::CameraCapture::create(sim->model(), 1, 64, 64, error);
    check(bool(pose), error.c_str());
    std::vector<float> pose_depth(64 * 64);
    check(pose->capture(sim->data(), {}, pose_depth, {}, info), "pose capture");
    near(info.world_position[0], 1);
    near(info.world_position[1], 2);
    near(info.world_position[2], 3);
    near(info.world_from_optical[0], 0);
    near(info.world_from_optical[3], 1);
    near(info.world_from_optical[1], 1);
    const auto old_fx = info.fx;
    pose.reset();
    sim->model().cam_fovy[1] = 30;  // Contract requires explicit recreation.
    pose = romujoco::viewer::CameraCapture::create(sim->model(), 1, 64, 64, error);
    check(pose && pose->capture(sim->data(), {}, pose_depth, {}, info), "projection recreate");
    check(info.fx > old_fx, "projection changed");
    sim->data().mocap_pos[0] = 2;
    check(pose->capture(sim->data(), {}, pose_depth, {}, info), "stale derived capture");
    near(info.world_position[0], 1);
    sim->forward();
    check(pose->capture(sim->data(), {}, pose_depth, {}, info), "fresh derived capture");
    near(info.world_position[0], 2);
    near(info.time, 1.25);
    auto nongeom = scene(R"(<mujoco><worldbody><camera pos="0 0 3"/>
      <site name="a" pos="-.3 0 0"/><site name="b" pos=".3 0 0"/>
      </worldbody><tendon><spatial width=".05"><site site="a"/><site site="b"/></spatial></tendon></mujoco>)");
    auto tendon_camera =
        romujoco::viewer::CameraCapture::create(nongeom->model(), 0, 64, 64, error);
    check(bool(tendon_camera), error.c_str());
    std::vector<int> nongeom_ids(64 * 64);
    check(tendon_camera->capture(nongeom->data(), {}, pose_depth, nongeom_ids, info),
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
    for (int i = 0; i < 1500; ++i)
      large += i % 2 ? "<site site=\"b\"/>" : "<site site=\"a\"/>";
    large += "</spatial></tendon></mujoco>";
    auto crowded = scene(large);
    auto limited = romujoco::viewer::CameraCapture::create(crowded->model(), 0, 64, 64, error);
    check(bool(limited), error.c_str());
    std::fill(pose_depth.begin(), pose_depth.end(), 123);
    info.time = 123;
    check(!limited->capture(crowded->data(), {}, pose_depth, {}, info),
          "truncated scene published");
    check(info.time == 123 && std::all_of(pose_depth.begin(), pose_depth.end(),
                                          [](auto value) { return value == 123; }),
          "truncation wrote output");
    std::cout << "Pose/projection recreate/actual native scene-capacity rejection PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
