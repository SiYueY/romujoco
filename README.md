# RoMuJoCo

A lightweight C++20 robotics simulation SDK built on the pinned MuJoCo 3.17.0
engine. Use the native model/data API directly, or use the SDK for simulation
ownership, robot state and control, timing, 2D LiDAR, and visualization.

| Target | Capabilities |
| --- | --- |
| `romujoco::romujoco` | Simulation, named robot access, timing, 2D LiDAR |
| `romujoco::viewer` | Native Simulate, Web Viewer and RGB/depth/segmentation capture |

The Viewer library links the RoMuJoCo library. Applications that do not link
Viewer do not load its graphics or network dependencies.

## V1 status and SDK revisions

V1 development is complete and initial acceptance has passed on Ubuntu 22.04
x86_64 with GCC 11, including independent robot applications. The current
C++20 SDK retains MuJoCo 3.17.0, with 15 public headers and no legacy ArrayView
or standalone gather/scatter API. See [GitHub Releases](https://github.com/SiYueY/romujoco/releases)
for published archives and their exact qualification status.

**ABI break:** the historical `v3.17.0` release uses the earlier C++17 SDK.
The C++20 distribution uses a distinct Git release revision
(`v3.17.0-cxx20`), while CMake and the native engine remain 3.17.0.
Never mix the packages or reuse old downstream binaries. Select the archive
by release tag, manifest source commit, and SHA256, and rebuild consumers.

The MFR3Duo Vision Kit runtime has exercised robot control, asynchronous
camera capture, LiDAR/IMU, Native/Web presentation, and a prepared dual-arm
grasp/carry/place task without modifying this SDK. Those are application
integration results, not hardware, full-rate perception, or all-platform
qualification. RoMuJoCo is now maintained by demonstrated downstream needs.

## Quick Start

The installed archive includes a complete small C++20 project and model.
See [the usage guide](docs/USAGE.md) in the source repository, or
`share/romujoco/docs/USAGE.md` in the SDK. No external robot assets are
required for this first run.

```sh
export SDK=/absolute/path/to/romujoco-3.17.0-linux-x86_64
export EXAMPLE="$SDK/share/romujoco/examples/quick_start"
cmake -S "$EXAMPLE" -B quick-start-build -DCMAKE_PREFIX_PATH="$SDK"
cmake --build quick-start-build --parallel 2
./quick-start-build/quick_start "$EXAMPLE/scene.xml"
"$SDK/bin/romujoco-run" "$EXAMPLE/scene.xml" --keyframe home --mode web
```

The generic runner accepts `--mode headless|native|web`, `--keyframe NAME`,
`--steps N` and `--seconds N`. Web starts paused. This is a model debugger,
not a generated robot controller.

## Use the SDK

Extract the complete `romujoco-3.17.0-linux-x86_64.tar.gz` after checking its
SHA256 file. The SDK contains its pinned native engine, public headers, the
official Simulate application and native plugins under `third_party/mujoco/`.
No global installation or LD_LIBRARY_PATH is needed. Linux x86_64 with
Ubuntu 22.04 is the qualification target; Viewer uses system GLFW and EGL/OpenGL
drivers. Ubuntu runtime packages include libglfw3, libegl1, libopengl0 and the
appropriate OpenGL driver (Mesa for software rendering).

Create a CMake 3.22 or newer project:

```cmake
cmake_minimum_required(VERSION 3.22)
project(robot LANGUAGES CXX)
find_package(romujoco 3.17.0 EXACT CONFIG REQUIRED)
add_executable(robot main.cpp)
target_link_libraries(robot PRIVATE romujoco::romujoco)
# Use romujoco::viewer instead for visualization and camera capture.
```

```cpp
#include <romujoco/simulation.hpp>
#include <iostream>

int main(int argc, char** argv) {
  if (argc != 2) {
    return 2;
  }
  std::string error;
  auto sim = romujoco::Simulation::load(argv[1], error);
  if (!sim) {
    std::cerr << error << '\n';
    return 1;
  }
  for (int i = 0; i < 1000; ++i) {
    sim->step();
  }
  std::cout << sim->time() << '\n';
}
```

```sh
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/romujoco-3.17.0-linux-x86_64
cmake --build build
./build/robot /path/to/robot.xml
```

Use C++20 std::span for contiguous borrowed input/output; bind JointGroup,
ActuatorGroup and SensorGroup once for ordered bulk access. Individual objects
provide zero-copy native views. Rebuild consumers against this SDK; do not mix
with earlier C++17 builds of the same version.

Native model and data are borrowed via `sim->model()` and `sim->data()`.
Use one writer and destroy dependent viewers/sensors first. `step()` is one
native physics step; call `forward()` when fresh derived poses or observations
are needed. Load trusted native plugins with MuJoCo's `mj_loadPluginLibrary`
before compiling a dependent model. The bundled official Web WASM renderer does
not support native simulation plugins.

## Model inspection and debugging

```sh
/path/to/sdk/bin/romujoco-model inspect robot.xml
/path/to/sdk/bin/romujoco-model validate robot.urdf
/path/to/sdk/bin/romujoco-model validate robot.xml --keyframe home
/path/to/sdk/bin/romujoco-model convert robot.xml robot.mjb
/path/to/sdk/third_party/mujoco/bin/simulate robot.xml
```

The model tool reports native joint/actuator/sensor layouts and validates
native loading, not robot dynamics or control correctness. See
[Model Tools](https://github.com/SiYueY/romujoco/blob/develop/tools/README.md).

## Examples

The bundled Quick Start is self-contained. Further examples are maintained in the [source repository](https://github.com/SiYueY/romujoco/tree/develop/example),
not otherwise duplicated in the SDK archive. Build all examples against an installed SDK:

```sh
cmake -S example -B example-build -DCMAKE_PREFIX_PATH=/path/to/sdk
cmake --build example-build
```

- `minimal`: native model and basic step loop.
- `native_access`: advanced native data access, contact, state and diagnostics.
- `realtime`: Stepper and simulation-time scheduling.
- `mj_spec`: native MjSpec prefix attach, compile and `from_model` handoff.
- `cartpole`: pinned Reaf Sim Cartpole model, 100 control ticks / 500 RK4 steps / 100 RGB frames with full native state parity.
- `model_mutation`: exclusive native parameter updates, scratch Data, fresh snapshot, Camera recreation and optional Web refresh.
- `camera_capture` and `lidar`: perception.
- `unitree_g1`: shared controller with simulation, Native and Web entry points.
- `multi_viewer`: simultaneous Native and Web viewers.

See the example code and the [G1 README](https://github.com/SiYueY/romujoco/blob/develop/example/unitree_g1/README.md)
for model and command-line arguments. Web defaults to a local loopback listener
and locates its bundled assets automatically. Non-loopback use requires an
explicit trusted origin; it is not a public Internet service. The application
owns all physics and applies polled control requests at writer boundaries.

## Build from source

Ubuntu build dependencies: Git, CMake 3.22+, C11/C++20 toolchain, GNU Make,
libglfw3-dev, libegl1-mesa-dev and libgl-dev. Initial configure may require
network access for pinned upstream source dependencies and the fixed official
Web wheel; `ROMUJOCO_WEB_WHEEL` permits using a verified local wheel.

```sh
git submodule update --init third_party/mujoco third_party/uWebSockets
git -C third_party/uWebSockets submodule update --init uSockets
cmake --preset debug
cmake --build --preset debug
cmake --build --preset debug --target minimal
./build/debug/example/minimal /path/to/robot.xml
```

Use `release` for optimized builds. The single complete archive and SHA256
are generated with:

```sh
cmake --preset release
cmake --build --preset release
cpack --config build/release/CPackConfig.cmake
```

The archive is in build/release/release/. Packaging alone is not release
qualification.

## Development and testing

Set BUILD_TESTING=ON to build test programs and examples. Full tests require
Python 3 with websockets and Pillow, Chrome, Xvfb and X11 development tools.
For the real-robot tests supply verified fixture directories using
ROMUJOCO_MENAGERIE_DIRECTORY, ROMUJOCO_BCR_DIRECTORY, ROMUJOCO_EBIM_DIRECTORY
and ROMUJOCO_MFR3DUO_MODEL. The CI uses the pinned legacy MFR3Duo MJCF
fixture for regression; latest Vision Kit integration is qualified separately.
Absent fixture directories mean that the associated qualification is not run.

```sh
cmake --preset debug -DBUILD_TESTING=ON
cmake --build --preset debug
ctest --preset debug -L unit
ctest --preset debug
cmake --build --preset debug --target format-check
```

Use clang-format 14 and the repository's clang-tidy configuration for owned
source files. Run the installed SDK qualification with
`cmake -DSDK_ARCHIVE=/absolute/path/to/archive.tar.gz -DOUTPUT_ROOT=/new/absolute/path -P tests/sdk_qualification.cmake`.
GitHub Actions runs Debug and Release with verified fixed fixtures, and
qualifies the Release archive after independent relocation. A green workflow
is necessary for publishing; local tests do not substitute for hosted CI.
Known independently reproduced upstream MuJoCo diagnostics are recorded
separately from the SDK's own correctness checks. Third-party source is unchanged.

## License

See LICENSE. The native dependency's license and notices live under
third_party/mujoco, the browser assets have their own notices, and other bundled
dependencies are documented under share/romujoco/licenses.

Developer implementation rules: [C++20 coding and maintenance contract](docs/CODING.md).

For full qualification, install the exact test-only dependencies in a private
Python environment (tests/requirements.txt), and pass its interpreter via
-DPython3_EXECUTABLE. The runtime SDK does not depend on Python.
