# RoMuJoCo

Lightweight C++17 robotics simulation SDK for MuJoCo 3.17.0.
Implementation follows the current V1 design; components are added only with
their working implementation and verification.

Build prerequisites verified on Ubuntu 22.04 amd64: CMake 3.22.1, GCC/G++ 11.4,
Git and GNU Make. The project requires CMake 3.22, C11 and C++17. MuJoCo's
fixed transitive source dependencies are fetched by its upstream CMake;
initial configuration requires network access or a populated CMake cache.

```sh
git submodule update --init third_party/mujoco
cmake -S . -B build/core-debug -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON \
  -DROMUJOCO_BUILD_NATIVE_VIEWER=OFF -DROMUJOCO_BUILD_WEB_VIEWER=OFF \
  -DROMUJOCO_BUILD_CAMERA_CAPTURE=OFF
cmake --build build/core-debug --parallel 4
ctest --test-dir build/core-debug --output-on-failure
```

Viewer and model tools are not available yet; enabling their options fails
explicitly. No empty SDK libraries are generated. Native engine smoke testing
checks header/runtime version 3017000 and actually compiles and steps a model.

Third-party source remains in pinned, unmodified submodules. MuJoCo,
uWebSockets and paired uSockets carry Apache-2.0 licenses in their source
roots. Core builds do not configure the Web transport or browser assets.
RoMuJoCo
