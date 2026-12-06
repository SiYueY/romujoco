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
    auto first = romujoco::viewer::CameraCapture::create(sim->model(), id, 64, 64, error);
    check(first && error.empty(), error.c_str());
    auto second = romujoco::viewer::CameraCapture::create(sim->model(), id, 64, 64, error);
    check(second && error.empty(), error.c_str());
    for (const auto values : {std::array<int, 3>{-1, 64, 64},
                              {static_cast<int>(sim->model().ncam), 64, 64},
                              {id, 0, 64},
                              {id, 64, -1},
                              {id, INT_MAX, INT_MAX},
                              {ortho, 64, 64}}) {
      error = "stale";
      check(!romujoco::viewer::CameraCapture::create(sim->model(), values[0], values[1], values[2],
                                                     error) &&
                !error.empty() && error != "stale",
            "invalid create");
    }
    std::vector<unsigned char> rgb(3 * 64 * 64, 99);
    std::vector<float> depth(64 * 64, 99);
    std::vector<int> ids(64 * 64, 99);
    romujoco::viewer::CameraFrameInfo info{99, {1, 2, 3}, {}, 1, 2, 3, 4};
    const auto saved_info = info;
    const auto unchanged = [&] {
      check(std::all_of(rgb.begin(), rgb.end(), [](auto x) { return x == 99; }) &&
                std::all_of(depth.begin(), depth.end(), [](auto x) { return x == 99; }) &&
                std::all_of(ids.begin(), ids.end(), [](auto x) { return x == 99; }) &&
                info.time == saved_info.time && info.fx == saved_info.fx &&
                info.fy == saved_info.fy && info.cx == saved_info.cx && info.cy == saved_info.cy &&
                info.world_position == saved_info.world_position &&
                info.world_from_optical == saved_info.world_from_optical,
            "invalid capture wrote outputs");
    };
    check(!first->capture(sim->data(), {}, {}, {}, info), "empty modalities");
    unchanged();
    check(!first->capture(sim->data(), {rgb.data(), 1}, depth, ids, info), "bad RGB size");
    unchanged();
    check(!first->capture(sim->data(), rgb, {depth.data(), 1}, ids, info), "bad depth size");
    unchanged();
    check(!first->capture(sim->data(), rgb, depth, {ids.data(), 1}, info), "bad segmentation size");
    unchanged();
    sim->data().cam_xpos[3 * id] = std::numeric_limits<mjtNum>::quiet_NaN();
    check(!first->capture(sim->data(), rgb, depth, ids, info), "nonfinite pose");
    unchanged();
    sim->forward();
    sim->data().time = std::numeric_limits<mjtNum>::infinity();
    check(!first->capture(sim->data(), rgb, depth, ids, info), "nonfinite time");
    unchanged();
    sim->data().time = 0;
    bool wrong_thread = true;
    std::thread worker([&] { wrong_thread = first->capture(sim->data(), rgb, depth, ids, info); });
    worker.join();
    check(!wrong_thread, "thread precondition rejected");
    unchanged();
    check(first->capture(sim->data(), rgb, depth, ids, info), "capture first");
    check(info.time == sim->time() && std::isfinite(info.fx) && info.fx > 0 &&
              info.world_position[2] == 3,
          "frame metadata");
    check(std::count(ids.begin(), ids.end(), 0) > 0 && std::count(ids.begin(), ids.end(), -1) > 0,
          "sphere/background segmentation");
    const auto middle = 32 * 64 + 32;
    check(depth[middle] > 2.49 && depth[middle] < 2.52 && std::isinf(depth[0]), "metric depth");
    check(rgb[3 * middle] > rgb[3 * middle + 1], "RGB red sphere");
    first.reset();
    check(second->capture(sim->data(), {}, depth, {}, info), "remaining display lease");
    check(second->capture(sim->data(), {}, {}, ids, info), "segmentation only");
    check(second->capture(sim->data(), rgb, {}, {}, info), "RGB only");
    second.reset();
    auto reopened = romujoco::viewer::CameraCapture::create(sim->model(), id, 64, 64, error);
    check(reopened && reopened->capture(sim->data(), rgb, depth, ids, info), "display reacquire");
    std::cout << "Headless Camera factory/buffers/thread/multiple lease/reopen/actual "
                 "RGB-depth-segmentation PASS\n";
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
