#include <romujoco/simulation.hpp>
#include <romujoco/viewer/camera_capture.hpp>

#include <cmath>
#include <fstream>
#include <iostream>
#include <vector>

int main(int argc, char** argv) {
  if (argc != 4) {
    std::cerr << "Usage: camera_capture MODEL CAMERA OUTPUT.ppm\n";
    return 1;
  }
  std::string error;
  auto sim = romujoco::Simulation::load(argv[1], error);
  if (!sim) {
    std::cerr << error << '\n';
    return 1;
  }
  const auto id = mj_name2id(&sim->model(), mjOBJ_CAMERA, argv[2]);
  constexpr int kWidth = 128, kHeight = 80;
  auto capture = romujoco::viewer::CameraCapture::create(sim->model(), id, kWidth, kHeight, error);
  if (!capture) {
    std::cerr << error << '\n';
    return 1;
  }
  std::vector<unsigned char> rgb(3 * kWidth * kHeight);
  std::vector<float> depth(kWidth * kHeight);
  std::vector<int> segmentation(kWidth * kHeight);
  romujoco::viewer::CameraFrameInfo info{};
  // Synchronous capture occupies the application's physics writer boundary.
  sim->forward();
  if (!capture->capture(sim->data(), rgb, depth, segmentation, info)) {
    return 1;
  }
  // Consumer data belongs to this application. Handoff is explicit and complete
  // at the same boundary; do not read live writer data concurrently.
  std::unique_ptr<mjData, decltype(&mj_deleteData)> consumer(mj_makeData(&sim->model()),
                                                             mj_deleteData);
  if (!consumer) {
    return 1;
  }
  std::vector<mjtNum> state(mj_stateSize(&sim->model(), mjSTATE_INTEGRATION));
  mj_getState(&sim->model(), &sim->data(), state.data(), mjSTATE_INTEGRATION);
  mj_setState(&sim->model(), consumer.get(), state.data(), mjSTATE_INTEGRATION);
  mj_forward(&sim->model(), consumer.get());
  romujoco::viewer::CameraFrameInfo mirrored{};
  std::vector<float> private_depth(depth.size());
  if (!capture->capture(*consumer, {}, private_depth, {}, mirrored) || mirrored.time != info.time ||
      mirrored.world_position != info.world_position ||
      mirrored.world_from_optical != info.world_from_optical) {
    return 1;
  }
  for (std::size_t i = 0; i < depth.size(); ++i) {
    if (std::isinf(depth[i]) && std::isinf(private_depth[i])) {
      continue;
    }
    if (!std::isfinite(depth[i]) || !std::isfinite(private_depth[i]) ||
        std::abs(depth[i] - private_depth[i]) > 1e-5) {
      return 1;
    }
  }
  std::ofstream output(argv[3], std::ios::binary);
  output << "P6\n" << kWidth << ' ' << kHeight << "\n255\n";
  output.write(reinterpret_cast<const char*>(rgb.data()), static_cast<std::streamsize>(rgb.size()));
  output.close();
  if (!output) {
    std::cerr << "Cannot write RGB image\n";
    return 1;
  }
  std::cout << "Camera sync/private-data capture PASS; time=" << info.time << " fx=" << info.fx
            << " fy=" << info.fy << " cx=" << info.cx << " cy=" << info.cy << " RGB=" << argv[3]
            << '\n';
}
