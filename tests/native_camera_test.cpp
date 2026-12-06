#include <romujoco/viewer/camera_capture.hpp>
#include <romujoco/viewer/simulate.hpp>

#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {
void check(bool value, const char* message) {
  if (!value)
    throw std::runtime_error(message);
}
mjtNum sentinel_timer() {
  return 123;
}
}  // namespace
int main(int argc, char** argv) {
  if (argc != 2)
    return 1;
  try {
    std::string error;
    auto sim = romujoco::Simulation::load(argv[1], error);
    check(bool(sim), error.c_str());
    const auto original_timer = mjcb_time;
    mjcb_time = sentinel_timer;
    auto native = romujoco::viewer::Simulate::attach(*sim, "Native + Camera", error);
    check(bool(native), error.c_str());
    std::atomic_bool ui_done{false};
    std::atomic_bool failed{false};
    int frames = 0;
    std::thread writer([&] {
      try {
        using Clock = std::chrono::steady_clock;
        const auto deadline = Clock::now() + std::chrono::seconds(15);
        while (!native->is_ready() && !ui_done.load() && Clock::now() < deadline)
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        check(native->is_ready(), "Native readiness timeout/close");
        // Native owns a GLX context on UI/main; both Camera EGL contexts are
        // created, used and destroyed on this one explicit physics writer.
        auto first = romujoco::viewer::CameraCapture::create(sim->model(), 0, 64, 64, error);
        check(bool(first), error.c_str());
        auto second = romujoco::viewer::CameraCapture::create(sim->model(), 0, 64, 64, error);
        check(bool(second), error.c_str());
        std::vector<unsigned char> rgb(3 * 64 * 64);
        std::vector<float> depth(64 * 64);
        std::vector<int> ids(64 * 64);
        romujoco::viewer::CameraFrameInfo info{};
        for (int i = 0; i < 20; ++i) {
          sim->forward();
          const auto change = native->sync();
          if (change.requires_forward)
            sim->forward();
          check(first->capture(sim->data(), rgb, depth, ids, info),
                "first EGL capture during Native render");
          check(second->capture(sim->data(), rgb, depth, ids, info),
                "second EGL capture during Native render");
          check(info.time == sim->time(), "capture time");
          sim->step();
          frames += 2;
        }
        first.reset();
        sim->forward();
        check(second->capture(sim->data(), rgb, depth, ids, info),
              "surviving EGL lease with Native");
        ++frames;
      } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        failed.store(true);
      }
      native->request_close();
    });
    try {
      native->render_loop();
    } catch (...) {
      ui_done.store(true);
      native->request_close();
      writer.join();
      throw;
    }
    ui_done.store(true);
    writer.join();
    native.reset();
    check(mjcb_time == sentinel_timer,
          "global timer restored after all Camera/Native work quiesced");
    mjcb_time = original_timer;
    check(!failed.load() && frames == 41, "combined capture count");
    std::cout << "Native GLX main + two EGL Camera writer contexts PASS; frames=" << frames
              << " time=" << sim->time() << '\n';
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
