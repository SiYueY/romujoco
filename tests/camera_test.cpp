#include <romujoco/simulation.hpp>
#include <romujoco/viewer/camera_capture.hpp>

#include <algorithm>
#include <array>
#include <climits>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {
void check(bool value, const char* message) {
  if (!value)
    throw std::runtime_error(message);
}
using Config = romujoco::viewer::CameraConfig;
using Frame = romujoco::viewer::CameraFrame;
using Info = romujoco::viewer::CameraFrameInfo;
}  // namespace
int main(int argc, char** argv) {
  if (argc != 2)
    return 1;
  try {
    std::string error;
    auto sim = romujoco::Simulation::load(argv[1], error);
    check(bool(sim), error.c_str());
    const int id = mj_name2id(&sim->model(), mjOBJ_CAMERA, "perspective");
    const int ortho = mj_name2id(&sim->model(), mjOBJ_CAMERA, "orthographic");
    const std::array<Config, 1> config{{{id, 64, 64}}};
    auto first = romujoco::viewer::CameraCapture::create(sim->model(), config, error);
    check(first && error.empty(), error.c_str());
    auto second = romujoco::viewer::CameraCapture::create(sim->model(), config, error);
    check(second && error.empty(), error.c_str());
    for (const auto values : {std::array<int, 3>{-1, 64, 64},
                              {static_cast<int>(sim->model().ncam), 64, 64},
                              {id, 0, 64},
                              {id, 64, -1},
                              {id, INT_MAX, INT_MAX},
                              {ortho, 64, 64}}) {
      const std::array<Config, 1> invalid{{{values[0], values[1], values[2]}}};
      error = "stale";
      check(!romujoco::viewer::CameraCapture::create(sim->model(), invalid, error) &&
                !error.empty() && error != "stale",
            "invalid create");
    }
    check(!romujoco::viewer::CameraCapture::create(sim->model(),
                                                   romujoco::ArrayView<const Config>{}, error) &&
              !error.empty(),
          "empty configuration rejected");
    std::vector<unsigned char> rgb(3 * 64 * 64, 99);
    std::vector<float> depth(64 * 64, 99);
    std::vector<int> ids(64 * 64, 99);
    std::array<Frame, 1> frames{{{id, rgb, depth, ids, Info{99, {1, 2, 3}, {}, 1, 2, 3, 4}}}};
    const auto saved_info = frames[0].info;
    const auto unchanged = [&] {
      check(std::all_of(rgb.begin(), rgb.end(), [](auto x) { return x == 99; }) &&
                std::all_of(depth.begin(), depth.end(), [](auto x) { return x == 99; }) &&
                std::all_of(ids.begin(), ids.end(), [](auto x) { return x == 99; }) &&
                frames[0].info.time == saved_info.time && frames[0].info.fx == saved_info.fx &&
                frames[0].info.fy == saved_info.fy && frames[0].info.cx == saved_info.cx &&
                frames[0].info.cy == saved_info.cy &&
                frames[0].info.world_position == saved_info.world_position &&
                frames[0].info.world_from_optical == saved_info.world_from_optical,
            "invalid capture wrote outputs");
    };
    std::array<Frame, 1> empty_frames{{{id, {}, {}, {}, {}}}};
    check(!first->capture(sim->data(), empty_frames), "empty modalities");
    unchanged();
    std::array<Frame, 1> bad_rgb{{{id, {rgb.data(), 1}, depth, ids, {}}}};
    check(!first->capture(sim->data(), bad_rgb), "bad RGB size");
    unchanged();
    std::array<Frame, 1> bad_depth{{{id, rgb, {depth.data(), 1}, ids, {}}}};
    check(!first->capture(sim->data(), bad_depth), "bad depth size");
    unchanged();
    std::array<Frame, 1> bad_ids{{{id, rgb, depth, {ids.data(), 1}, {}}}};
    check(!first->capture(sim->data(), bad_ids), "bad segmentation size");
    unchanged();
    std::array<Frame, 1> unknown{{{id + 1, rgb, depth, ids, {}}}};
    check(!first->capture(sim->data(), unknown), "unknown camera id");
    unchanged();
    sim->data().cam_xpos[3 * id] = std::numeric_limits<mjtNum>::quiet_NaN();
    check(!first->capture(sim->data(), frames), "nonfinite pose");
    unchanged();
    sim->forward();
    sim->data().time = std::numeric_limits<mjtNum>::infinity();
    check(!first->capture(sim->data(), frames), "nonfinite time");
    unchanged();
    sim->data().time = 0;
    bool wrong_thread = true;
    std::thread worker([&] { wrong_thread = first->capture(sim->data(), frames); });
    worker.join();
    check(!wrong_thread, "thread precondition rejected");
    unchanged();
    mjvOption option{};
    mjv_defaultOption(&option);
    check(first->set_scene_option(option), "set default scene option");
    std::fill(std::begin(option.geomgroup), std::end(option.geomgroup), 0);
    check(first->set_scene_option(option), "set group-filtered scene option");
    check(first->capture(sim->data(), frames), "group-filtered capture");
    check(std::all_of(ids.begin(), ids.end(), [](auto value) { return value == -1; }) &&
              std::all_of(depth.begin(), depth.end(), [](auto value) { return std::isinf(value); }),
          "geom group filter removes scene content");
    bool wrong_thread_option = true;
    std::thread option_worker([&] { wrong_thread_option = first->set_scene_option(option); });
    option_worker.join();
    check(!wrong_thread_option, "scene option thread precondition");
    mjv_defaultOption(&option);
    check(first->set_scene_option(option), "restore default scene option");
    check(first->capture(sim->data(), frames), "capture first");
    auto& info = frames[0].info;
    check(info.time == sim->time() && std::isfinite(info.fx) && info.fx > 0 &&
              info.world_position[2] == 3,
          "frame metadata");
    check(std::count(ids.begin(), ids.end(), 0) > 0 && std::count(ids.begin(), ids.end(), -1) > 0,
          "sphere/background segmentation");
    const auto middle = 32 * 64 + 32;
    check(depth[middle] > 2.49 && depth[middle] < 2.52 && std::isinf(depth[0]), "metric depth");
    check(rgb[3 * middle] > rgb[3 * middle + 1], "RGB red sphere");
    first.reset();
    std::array<Frame, 1> depth_only{{{id, {}, depth, {}, {}}}};
    std::array<Frame, 1> ids_only{{{id, {}, {}, ids, {}}}};
    std::array<Frame, 1> rgb_only{{{id, rgb, {}, {}, {}}}};
    check(second->capture(sim->data(), depth_only), "remaining display lease");
    check(second->capture(sim->data(), ids_only), "segmentation only");
    check(second->capture(sim->data(), rgb_only), "RGB only");
    second.reset();
    auto reopened = romujoco::viewer::CameraCapture::create(sim->model(), config, error);
    check(reopened && reopened->capture(sim->data(), frames), "display reacquire");
    std::cout << "Headless Camera batch/preflight/thread/multiple lease/reopen/actual "
                 "RGB-depth-segmentation PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
