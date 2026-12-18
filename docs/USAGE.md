# RoMuJoCo user and developer guide

## 1. Start with the installed SDK

Use Ubuntu 22.04 x86_64, GCC 11 or compatible C++20, and CMake 3.22+.
Verify the downloaded archive SHA256 and extract it; set SDK to its absolute
directory. Core consumers link no graphics dependencies. Viewer programs
(including romujoco-run even in headless mode) require the system GLFW, EGL
and OpenGL runtime. Download the C++20 revision from [GitHub Releases](https://github.com/SiYueY/romujoco/releases);
verify the archive and manifest checksums with `sha256sum -c` before extraction.
Select the exact release tag and manifest source_head; the historical
C++17 v3.17.0 SDK is not ABI compatible.
Rebuild consumers, and never mix headers/libraries from the two packages.

```sh
export SDK=/absolute/path/to/romujoco-3.17.0-linux-x86_64
export EXAMPLE="$SDK/share/romujoco/examples/quick_start"
cmake -S "$EXAMPLE" -B quick-start-build -DCMAKE_PREFIX_PATH="$SDK"
cmake --build quick-start-build --parallel 2
./quick-start-build/quick_start "$EXAMPLE/scene.xml"
"$SDK/bin/romujoco-model" validate "$EXAMPLE/scene.xml" --keyframe home
"$SDK/bin/romujoco-run" "$EXAMPLE/scene.xml" --keyframe home --steps 100
"$SDK/bin/romujoco-run" "$EXAMPLE/scene.xml" --keyframe home --mode native
"$SDK/bin/romujoco-run" "$EXAMPLE/scene.xml" --keyframe home --mode web
```

Web prints a loopback URL, starts paused and offers Run/Pause/Single step/Reset.
Reset restores the requested keyframe. Ctrl+C exits the application; closing
the browser does not stop physics. Native is paced and its upstream pause
label is an edit gate, not the application step policy. Native Reset uses
the upstream semantics; an invalid reset state stops the runner explicitly.
Use --steps or --seconds to bound a run. The runner is a native-model
diagnostic, not a robot controller: it does not generate commands, compensate
gravity, or interpret control units. Core users can use the small example
instead. A model with native plugins may not be supported by Web WASM.

## 2. Model integration

Inspect model names, transmission, dimensions and keyframes with
romujoco-model inspect. Validate the actual starting pose with validate MODEL
--keyframe NAME. Validation only checks parse/compile, resources and selected
limited scalar joint coordinates, not dynamics, collisions, hardware fidelity
or control correctness. If default qpos0 is invalid, select an appropriate
named keyframe or fix the model; the tool does not silently pick one.

MJCF, URDF, MJB and native archives use MuJoCo's own parser. Resolve ROS
package:// resources outside the SDK. URDF alone does not define complete
MuJoCo actuation, sensors, contact settings or scenes. Prefer the robot
description's native MJCF. For the MFR3Duo Description f8f2baa Vision Kit qualified by the downstream
robot runtime, use
mjcf/scene_vision_kit.xml and the reference keyframe; its base/spine motor
commands and arm/gripper servo targets have different meanings. The
description's CPU reference example and sensor configuration are authoritative
for those nominal assumptions, not the generic runner. Other model variants
may have different resource names, counts and command semantics.

## 3. API guide

| Need | Use |
| --- | --- |
| Own a compiled Model/Data pair | Simulation::load or from_model |
| Native data and algorithms | Simulation::model/data and MuJoCo C API |
| Find named resources and relations | ModelInfo |
| Zero-copy individual fields | Joint/Actuator/Sensor, borrowed std::span |
| Ordered repeated batch access | bind_joints/bind_actuators/bind_sensors |
| Wall-paced step / simulation clock | Stepper / PeriodicTrigger |
| Camera RGB, optical Z and geom ID | CameraCapture |
| Local XY ray scan | Lidar |
| Official native UI / browser | SimulateViewer / WebViewer |

Bind groups once, allocate output arrays by qpos_count/dof_count/ctrl_count/
sensordata_count, and check every operation. IDs from external input must be
validated before the single-resource ID overload. Invalid numeric IDs and
wrong Data in single-resource access are fail-fast contract violations in
every build mode. Name lookup returns -1, name binding throws invalid_argument,
factory failure returns null with diagnostic, bulk reads/writes return false
on wrong Data or length. Log expected and actual lengths at the application
boundary; do not continue after a failed write. A group is bound to one exact
Data, including when a consumer has another Data for the same Model. Rebind
on model/data replacement. Spans borrow storage and do not extend lifetime.

Simulation::step is exactly one native step. If you need derived poses or
sensor data at the integrated state, forward explicitly; sensor interval,
delay and history still follow native rules. Reset controller/timing state
after any reset or time rollback. No implicit ROS or background scheduler.

For multi-camera use one CameraCapture per thread with configs for all
selected cameras and preallocated caller buffers. Set native mjvOption
geom groups for the desired scene; preserve optical-Z and pixel origin
contracts. Capture is synchronous; for CPU multi-camera use a bounded
latest-state handoff to a separate worker with its own mjData. All threads
sharing Model must quiesce before model mutation, and visual resources must
be rebuilt after relevant changes. Lidar invalid ranges are -1, background
depth is +infinity; convert to NaN or device-specific validity in the
application if its stream contract requires it. Do not confuse raw native
IMU or camera outputs with calibrated hardware streams.

Native viewer attach/render/destruction belongs on the UI thread; the
application writer syncs explicitly. All native MuJoCo calls in the process
must be quiescent during viewer startup until is_ready() and before viewer
destruction, including separate Model/Data camera workers. The official UI
changes mjcb_time at RenderLoop startup, and the SDK restores it on destruction.
Stop/join or drain every participating worker at these boundaries.
Web publish/poll_control is serialized with the application writer. The
application must handle reset, forward, model refresh, stop/join and numerical
faults. See the standalone repository examples for richer combinations.
