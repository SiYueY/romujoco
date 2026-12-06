# RoMuJoCo

Lightweight C++17 robotics simulation SDK for MuJoCo 3.17.0.

RoMuJoCo release versions follow the bundled official MuJoCo version. The
public Linux x86_64 release consists of one complete SDK archive:

```text
romujoco-3.17.0-linux-x86_64.tar.gz
romujoco-3.17.0-linux-x86_64.tar.gz.sha256
```

The complete SDK includes Core, Native Simulate, Web, Camera Capture, LiDAR,
Model Tools, the pinned MuJoCo runtime and official Web assets. Core-only and
other feature configurations are still supported for source builds and local
installation, not separate public release archives. Core consumers of the
complete SDK link only `romujoco::romujoco`. The package version matches the
engine release; cross-version ABI compatibility is not promised.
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

For all SDK modules and the model CLI, use a separate build tree:

```sh
git submodule update --init third_party/mujoco third_party/uWebSockets
git -C third_party/uWebSockets submodule update --init uSockets
cmake -S . -B build/full-release -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON -DROMUJOCO_BUILD_NATIVE_VIEWER=ON \
  -DROMUJOCO_BUILD_WEB_VIEWER=ON -DROMUJOCO_BUILD_CAMERA_CAPTURE=ON \
  -DROMUJOCO_BUILD_LIDAR=ON -DROMUJOCO_BUILD_MODEL_TOOLS=ON \
  -DROMUJOCO_BUILD_EXAMPLES=ON
cmake --build build/full-release --parallel 4
ctest --test-dir build/full-release --output-on-failure
```

To generate the complete SDK archive and its SHA256 checksum after building
and testing, run CPack from the full Release build:

```sh
cpack --config build/full-release/CPackConfig.cmake -C Release
```

Artifacts are written to `build/full-release/release/`. Packaging does not
itself establish release qualification; the complete SDK must pass the
installed-consumer and runtime checks before publication.

Native needs system GLFW development files; Camera needs EGL/OpenGL development
files. Web/CLI tests use Python 3 with websockets/Pillow as applicable; actual
browser tests need Google Chrome, and Native tests use Xvfb. Disable
`BUILD_TESTING` to build/install the SDK without test tooling. Real model tests
add the verified fixture directories described below. Use separate clean build
and install directories for each feature configuration.

The current Core provides stable Simulation ownership, native XML/MJCF/URDF,
MJZ/ZIP and MJB loading, reset/keyframe reset, one-step physics and explicit
forward, typed model access and explicit timing utilities.
Native Viewer is available with `ROMUJOCO_BUILD_NATIVE_VIEWER=ON`, and EGL
Camera with `ROMUJOCO_BUILD_CAMERA_CAPTURE=ON`. The Web SDK is available with
`ROMUJOCO_BUILD_WEB_VIEWER=ON` on Linux, using the same optional Viewer library.
`romujoco/viewer/web.hpp` provides a non-owning `Web` factory, immutable state
publishing, control polling, explicit model restart and synchronous stop/join.
The application owns physics and publication cadence. Set `Config.assets_directory`
to the build tree’s `web` directory when running before installation; installed
SDKs find `../share/romujoco/web` relative to the loaded Viewer library, including
after relocation. A listener can run without a browser. Startup rejects invalid
configuration, missing/version-mismatched assets and occupied ports with a diagnostic.
The fixed official WASM client contains native resource decoders, but does not
link native simulation plugin libraries. `Web::start`/`restart_model` reject
models with simulation plugins with a diagnostic; local physics remains usable.
Formal model distribution is tested with G1/BCR MJB, official payload CRC,
by-reference texture embedding, chunks/fallback/aborts and failed rebuild/retry.
Web uses one private network thread, a shared immutable model/latest frame and
one ACK-bound in-flight frame per viewer. Private limits are four viewers,
32 total TCP connections, 24 pending HTTP transfers/page tickets, 32 queued
control events, 1 MiB state payloads and 256 MiB MJB. Missing ACKs close only
the affected viewer after 5 seconds; HTTP responses have a 30-second absolute
deadline as well as the upstream idle timeout. These are implementation bounds,
not public tuning options. Real G1/BCR Chrome tests cover two renderers, identical
fanout, ACK and isolated reload; protocol/resource tests exercise rejected input,
capacity, progressing slow downloads and stop with idle connections.
The four official-page buttons submit fixed same-origin intents. The application
calls `poll_control()` once per writer boundary, applies the latest Run/Pause,
and consumes at most one queued SingleStep/Reset. A single step pauses and steps
once; reset preserves run state. Disconnection cancels only unclaimed requests
from that connection; restart/stop cancel all old requests. HTTP 202 means queued.
Formal S05 and actual Chrome mouse-click tests validate the real Stepper/physics
ordering, readiness, stale/security rejection and unused-page expiry (120s).
Web tests use Python with websockets/Pillow and Chrome; installed SDK runtime
uses neither Python nor Node. The optional G1 Web example uses the same 29-actuator position-hold controller
as the Core/Native examples and starts paused:

```sh
build/web-release/g1_web build/fixtures/menagerie/unitree_g1/scene.xml --assets build/web-release/web
# Verify the alternate publication cadence:
build/web-release/g1_web build/fixtures/menagerie/unitree_g1/scene.xml --assets build/web-release/web --rate 60
```

Open the printed loopback URL, then use the page's four buttons. Closing the
browser leaves physics running; Ctrl+C stops the application and joins Web.
`--seconds N` bounds a demonstration and `--trace` records application capture
times for qualification. A consumer built against the moved installed SDK omits
`--assets` and uses the library-relative bundle. The example and SDK need no
Python/Node runtime. Actual 30/60 Hz Chrome tests measure capture-to-ACK with
clock calibration, CPU and peak RSS. The official ACK follows payload handling;
GPU drawing runs later. A separate unchanged-WASM raster test records observed
visual-transition upper bounds including screenshot sampling/readback.
Native+Web uses one Simulation and one application physics writer. The complete
`example/multi_viewer.cpp` demonstrates Native sync, Web controls, model-session
restart and quiescent writer handoff when the Native window closes. Real G1
tests cover both frontend close orders, renderer reload, and continued physics.

Web build assets come from the SHA256-pinned official MuJoCo 3.17.0 wheel.
The pinned uWebSockets and its paired uSockets are integrated privately into
the single Viewer shared library, using Linux epoll without SSL/compression.
No separate network headers, archive or shared library is installed.
`ROMUJOCO_WEB_WHEEL=/path/to/fixed.whl` supplies a local cache; otherwise CMake
downloads that fixed wheel. Only official assets/notices are extracted to the
build directory and installed. `web/index.html` directly retains the official
page with minimal inline readiness/four controls/session identity/model-drop
changes. Official JS/WASM/material/font assets remain unchanged. The original
page was verified first with actual G1/BCR browsers. Its canvas Request control
stays spectator UI; the four HTML buttons are the SDK control entry.

The W0 feasibility implementation is retained in Git history (commits
1044584 and 23624bb) and its recorded evidence. Current qualification uses
the formal Web Viewer implementation, not a second test Host.
`tests/engineering_qualification.cmake` checks a clean Core-only build/prefix;
`tests/sdk_qualification.cmake` checks the actual enabled installed SDK.
Independent model inspection/validation/conversion is available with
`ROMUJOCO_BUILD_MODEL_TOOLS=ON`; see [model CLI usage](tools/README.md).
Native engine smoke testing checks header/runtime version 3017000
and actually compiles and steps a model. MuJoCo itself uses its upstream C++20
build settings; RoMuJoCo and downstream applications remain C++17.

```sh
cmake -S . -B build/core-debug -DROMUJOCO_BUILD_EXAMPLES=ON
cmake --build build/core-debug --parallel 4
ctest --test-dir build/core-debug --output-on-failure
build/core-debug/minimal tests/fixtures/slide.xml
```

Simulation does not create threads or synchronize native references. Use one
physics writer and destroy borrowed consumers before the owner. Do not delete,
recompile or directly step/reset its native resources. `step()` leaves derived
fields with native MuJoCo freshness; call `forward()` when current poses or
other derived state are needed. This may invoke native callbacks and sensors.
`from_model()` transfers ownership only on success; external by-reference
resources of a caller-supplied model remain the caller's responsibility.
`load()` retains native VFS resources through parsing, compilation and required
texture embedding, returning a model with embedded by-reference textures.
Missing assets fail with diagnostics; compiler warnings use MuJoCo logging.
No resource registry, automatic plugin discovery or network download is added.

CPU LiDAR is included in Core by default (`ROMUJOCO_BUILD_LIDAR=OFF` removes
its implementation and installed header). `romujoco/lidar.hpp` provides a
non-owning Site-bound ideal 2D scan with precomputed half-open local XY
directions. Call `forward()` for fresh poses, then `scan()` into caller-owned
buffers; no hidden step/forward, thread or GL dependency is introduced.
The model must outlive LiDAR, and each scan exclusively uses correctly paired
`mjData` and the object's reusable workspace. Independent data from the same
model is supported after explicit state restore/forward. Dimension or finite
pose/time failures leave all caller output and frame metadata unchanged.
Points are `frame.world_position + frame.world_from_sensor *
(range * local_direction)`; the row-major rotation can tilt the scan plane.
Missing/out-of-range returns range and geom ID -1. Filters preserve native
visibility/group/static/direct-body semantics; near clipping does not see
through a closer obstruction. This module does not guarantee real-time rates.

```sh
python3 tests/fetch_menagerie.py --manifest tests/fixtures/bcr.json --output build/fixtures/bcr
cmake -S . -B build/core-release -DROMUJOCO_BUILD_EXAMPLES=ON \
  -DROMUJOCO_BCR_DIRECTORY="$PWD/build/fixtures/bcr"
cmake --build build/core-release --parallel 4
ctest --test-dir build/core-release -R '^lidar' --output-on-failure
build/core-release/lidar build/fixtures/bcr/mjcf/small_warehouse.xml two_d_lidar_site
```

The 2D example shows environment group filtering, caller buffers, hit-point
conversion, actual last azimuth and a complete native integration-state mirror
to independent consumer data. A predefined native Site/Camera rangefinder is
read as a sensor with its own native projection/exclusion semantics.
For a partial FOV set `angle_min/angle_max`; one sample uses `angle_min`.
The fixed BCR cache includes its license and nine verified Git blob/SHA256
records. Test-only Python fetches these resources; the SDK has no Python runtime.

Linux amd64 Release observations (software CPU scans, no Viewer) for 360 rays:
BCR averaged 2.63 ms/scan and G1 0.84 ms/scan. Three poses matched individual
native rays exactly; BCR's 1080-beam native rangefinder comparison differed by
at most 5.21e-7 m due to source direction precision. All-group scans can hit
the robot; BCR group 0 selected environment only. G1's shared controller plus
100 physics steps took 4.48 ms; adding ten scans/forwards took 13.48 ms from
the same initial state. BCR's corresponding figures were 264/316 ms.
These short observations depend on scene/filter/hardware and are not rate
guarantees. A 100-scan synthetic test observed zero SDK heap allocations;
native scratch remains per-data (16992 bytes peak in that complete test).

Camera Capture is an optional module of `romujoco::viewer`. Camera-only builds
require EGL/OpenGL development libraries and no GLFW. Create a
`romujoco::viewer::CameraCapture` with a fixed perspective camera ID and image
size; create, capture and destruction must occur on the same thread. The model
outlives it. The caller supplies fresh, correctly paired, exclusive `mjData`;
there is no implicit forward or physics step. Recreate after changing model
rendering resources, projection or visual parameters.

RGB is tightly packed top-left RGB8; float depth is optical-axis Z in meters
with +infinity background; int segmentation is geom ID with -1 background or
non-geom objects. Empty buffers omit a modality; request at least one.
Frame metadata uses the same state and actual averaged mono GL camera/frustum,
with row-major world-from-optical (right, down, forward) rotation and pixel
centers at `(u+0.5,v+0.5)`. Dimension/finite-state failures leave outputs and
metadata untouched; context/render failures log and invalidate outputs.
Scene capacity exhaustion is explicitly rejected.
Native RGB/depth uses multisampling while native ID-color disables it;
silhouette coverage can therefore differ at a boundary pixel across passes.
The same scene/state/time is used for every requested modality.

Each instance owns its private EGL context/surface and leases the SDK's
surfaceless display. Instances restore the caller's EGL display, context,
draw/read surfaces and client API. One instance's destruction does not
terminate the display while another lease exists. Uncoordinated external
ownership of the same EGLDisplay is unsupported; use a distinct external
display. Same-thread GLX interoperability is unsupported: Native UI and Camera
must use separate threads. SDK display ownership cannot be reliably inferred
from unrelated application EGL usage.

`camera_capture MODEL CAMERA OUTPUT.ppm` (examples enabled) demonstrates both
synchronous capture and caller-owned private data with a complete native
integration-state handoff and explicit forward. Build it against the installed
SDK with `romujoco::viewer`; it needs only the public headers. The example
writes the actual top-left RGB image and compares private-data metric depth.
Native/Camera coexistence is tested with UI/main GLX and two writer-thread EGL
contexts, joined before Native destruction/global timer restoration.

Camera sanitizer evidence remains partial. `tests/run_camera_sanitizers.sh`
keeps all checks enabled and uses the native MJB serialization of
`tests/fixtures/camera.xml` to isolate capture paths. Headless lifecycle,
distinct external EGL restoration and the private-data example pass full-source
ASan/UBSan/leak checks; targeted software-GL Native+Camera TSan passes.
The XML compile still reproduces the upstream zero-DOF copy issue, and the
combined zero-DOF physics step also triggers native `mju_copy(null,...,0)`.
`native_empty CAMERA.mjb` reproduces the latter without RoMuJoCo. These independently reproduced upstream diagnostics remain failures of the
full-engine sanitizer run, but are not RoMuJoCo qualification blockers under
the dependency qualification policy below. No suppression, fixture change
or upstream edit is used.

Bind names once with `simulation->model_info()`. Dynamic names use `joint_id()`
and related lookups (`-1` on failure); known-name convenience such as
`info.joint("knee")` throws `std::invalid_argument` if unavailable. Borrowed
Joint/Actuator/Sensor/Body/Site/Camera values bind to the exact `mjData` used by
ModelInfo. For independent data create a new `ModelInfo(model, data)`; native
model signature alone does not establish layout or data identity.

Joint views use native qpos/DOF dimensions (including ball and free joints).
Actuators have independent control, activation and force-output blocks; a
control is not necessarily a joint torque. Native range/transmission metadata
remains available through `model()`. Caller-ordered `gather_qpos`/`gather_qvel`
and `scatter_ctrl` accept lvalue arrays/vectors through `ArrayView`. Buffer
lengths must match block totals; scatter rejects repeated nonempty targets.
Validation failures leave outputs unchanged. These operations allocate no SDK
heap storage; input/output buffers must not alias their native blocks.

Third-party source remains in pinned, unmodified submodules. MuJoCo,
uWebSockets and paired uSockets carry Apache-2.0 licenses in their source
roots. Core builds do not configure the Web transport or browser assets.

Install into a new staging prefix, then move that prefix freely:

```sh
cmake --install build/core-release --prefix "$PWD/build/stage/core-release"
cmake -S tests/downstream -B build/downstream \
  -DCMAKE_PREFIX_PATH="$PWD/build/stage/core-release"
cmake --build build/downstream --parallel 2
build/downstream/downstream tests/fixtures/slide.xml
```

Consumers use `find_package(romujoco CONFIG REQUIRED)` and link
`romujoco::romujoco`. The SDK includes the same MuJoCo shared runtime and public
headers; an existing `mujoco::mujoco` must identify that exact SDK engine and its
headers. A missing required `viewer` component fails configuration. Core has no
OpenGL development or Web dependency, including during package discovery.
Linux library RUNPATH is `$ORIGIN`; licenses for the engine and its compiled
dependencies are installed under `share/romujoco/licenses`.

The reproducible SDK check installs, moves the prefix, builds and runs a copied
external consumer, inspects loaded engine identity and ELF dependencies, and
checks missing Viewer, conflicting engine and runtime version rejection:

```sh
cmake -DROMUJOCO_BUILD="$PWD/build/core-release" \
  -DOUTPUT_ROOT="$PWD/build/sdk-check-new" -P tests/sdk_qualification.cmake
```

`OUTPUT_ROOT` must not already exist. For a Viewer-enabled build also supply
`-DEXPECT_VIEWER=ON`. The check compiles every installed public header alone
and together as strict C++17, runs moved-prefix external consumers, and checks
engine identity, component diagnostics and ELF isolation. Full V1 release qualification requires the remaining SDK and integration
checks; the independently reproduced upstream diagnostics below are non-gating.

Native builds additionally require system GLFW 3.3 or newer development files;
the verified system is GLFW 3.3.6. Tests use Xvfb. The optional
`romujoco::viewer` shared library privately integrates official passive simulate
and PUBLIC-links Core; it does not install a Viewer program or upstream static
library. Core-only consumers of the same prefix do not load graphics libraries.

Attach, `render_loop()` and destruction use the same UI/main thread. The
application owns its physics writer and waits for `is_ready()` with an explicit
timeout/exit check before physics. `attach()` queues initial loading without
blocking on official `Load()`. `sync()` belongs only to that writer at a safe
boundary. Close does not destroy Simulation. After render returns, stop/join all
writers/consumers, destroy Viewer on the UI thread, then continue physics. The
official global `mjcb_time` change is restored at destruction, requiring global
MuJoCo quiescence at attach/teardown, including other Simulations. One Native
Viewer may be active per process. Save XML/reload/history scrub/threadpool UI
requests are unsupported and explicitly rejected by sync.
The passive Native editing gate keeps Joint sliders available. Its official
`PAUSE` overlay is viewer-local and does not pause the application's Stepper;
the Native Run/Pause/SingleStep controls remain disabled. Actual UI qpos/mocap
or other input edits require an explicit post-sync `forward()` when derived
state is needed. `sync(true)` still applies UI edits and is not read-only.
Passive sync clears the entire native applied-wrench array; reapply persistent
application wrench after sync and before each actual step. A changed model
requires other consumers (such as Web/Camera) to rebuild their model resources.
The installed package exposes `romujoco_NATIVE_VIEWER_ENABLED` for optional
example builds. See `example/unitree_g1` for the complete Native application.

Sanitizer builds use Clang 14: GCC 11's sanitizer headers do not supply the
`__sanitizer_return_address` interface used by upstream MuJoCo. Configure with
C/C++ `-fsanitize=address,undefined -fno-omit-frame-pointer` and
`MUJOCO_ENABLE_LTO=OFF`. `bash tests/run_native_sanitizers.sh BUILD G1_SCENE`
runs actual Native lifecycle/UI/G1 with all ASan/UBSan/leak checks enabled.
The test environment uses a stable per-process address layout and Mesa software
GL; keeping the driver loaded avoids its unloaded display-list process caches
being orphaned during leak checking. `tests/glfw_baseline.cpp` reproduces the
112-byte Mesa diagnostic without either SDK. No sanitizer suppression is used.
Targeted TSan uses `setarch x86_64 -R`, `LIBGL_ALWAYS_SOFTWARE=1` and
`GALLIUM_DRIVER=softpipe`, or llvmpipe with `LP_NUM_THREADS=0`, on this host.
These checks qualify the exercised configurations; they do not establish
thread-safety of every driver/worker configuration.

Dependency qualification policy: RoMuJoCo does not patch or maintain the
pinned official MuJoCo source. The three independently reproduced MuJoCo 3.17.0
UBSan diagnostics are known upstream limitations, not SDK release gates:
zero-DOF compilation in `mju_copyInt`, zero-DOF Euler integration in
`mju_copy`, and zero-state elasticity plugin reset in `_resetData`.
The standalone `native_empty`, `native_empty CAMERA.mjb` and
`native_empty PLUGIN.so cable.xml` reproduce these failures without RoMuJoCo.
Keep their original failing results; do not suppress sanitizers, change
fixtures or mark failed upstream checks as passed. RoMuJoCo-owned code and
integration checks, including applicable sanitizer and concurrency checks,
remain mandatory. New failures require attribution; actual SDK defects or
unsupported required functionality must not be hidden by the upstream policy.
Final release qualification is assessed separately from the build matrix.

Fixed G1/FR3 integration fixtures (including per-file Git blob/SHA256 and
upstream licenses) are described by `tests/fixtures/menagerie.json`. Test-only
Python tooling can reuse verified local assets or download the pinned files;
Python is test/fetch tooling; installed SDK consumers need no Python runtime:

```sh
python3 tests/fetch_menagerie.py --output build/fixtures/menagerie
cmake -S . -B build/core-release \
  -DROMUJOCO_MENAGERIE_DIRECTORY="$PWD/build/fixtures/menagerie" \
  -DROMUJOCO_BUILD_EXAMPLES=ON
cmake --build build/core-release --parallel 4
ctest --test-dir build/core-release --output-on-failure
build/core-release/g1_simulation build/fixtures/menagerie/unitree_g1/scene.xml
```

The fixture tool preserves differing existing files. `--cache /path/to/menagerie`
reuses only files matching both manifest hashes. The two robot tests compare
native and SDK step states and record short raw/access timing observations;
they set no arbitrary timing threshold. Synthetic tests cover contact found
versus active force, native contact-frame force, COM wrench and generalized
applied force. Counts, solver/warning/timer and memory diagnostics remain native
fields; arena high-water is not RSS, and native timers need an available timing
callback. Core does not install that callback. See `example/unitree_g1` for the
shared position controller and independent installed-SDK build.

`Stepper` is a caller-thread policy: update controls only after `step_due()`
returns true, then call `advance()` once. It defaults to paced 100% real time;
`set_paced(false)` enables manual throughput. Paused single-step has one local
pending bit. Speed is finite/clamped to 0.1–100%; measured speed is a separate
observation. Reset/state/time changes require `resync()` and application
controller bookkeeping; it preserves pause/speed and clears a pending step.
No thread, sleep or global timing callback is installed by Stepper. Use
`sleep_until(min(next_step_deadline(sim), now + polling_interval))` in the
application so pause and UI events remain responsive. Pacing uses absolute
steady-clock deadlines; overload reanchors wall time while performing one
physics step per call.
`kAutoReset` reports only evidenced native autoreset. Numerical faults and
ambiguous observations return `kDiverged`; both pause the policy. Native warning
counters are neither cleared nor rewritten. A historical warning at time zero
can be observationally ambiguous, so conservative pause may occur even when a
particular native step was healthy. Recover valid state, reset controller and
timing, then explicitly `resync()` and `resume()`; resync alone keeps the pause.

`PeriodicTrigger(period)` observes simulation time at a caller-selected pre-step
control or fresh post-step sampling boundary. It fires once initially and after
`reset(now)`, coalesces missed periods, and never repeats at the same time.
Time reversal requires explicit reset; invalid periods throw. A next phase
that cannot be represented blocks further triggers until reset. Presentation
cadence stays on application wall clock, separate from this simulation trigger.
`build/core-release/realtime tests/fixtures/slide.xml` demonstrates paused
single-step followed by 200 actual steps, pre-step decimation and bounded sleep.
The G1 `simulation` entry point uses the same policy with its concrete shared
controller; `--paced` enables pacing, while the default runs unpaced.
With Native and Web enabled, `example/multi_viewer.cpp` reuses the G1 controller
for one Simulation and one physics writer. Native sync/model restart precedes
Web control claim, followed by pre-step wrench/controller and publication.
Closing Native first joins the writer and restores the process timer at a
quiescent boundary; the main thread then continues Web on the same owner.
Closing the browser leaves Native/physics running. Build-tree invocation:

```sh
build/native-release/multi_viewer build/fixtures/menagerie/unitree_g1/scene.xml --assets build/native-release/web
```

The independent `example/CMakeLists.txt` builds this entry against an installed
SDK. The fixed official 3.17 Render/Sync UI flag race is serialized by private
GLFW adapter hooks using the official recursive mutex; GPU buffer-swap waiting
is outside that lock. Detected CPU rasterizers use the official software
rendering defaults (shadows/reflections initially off; UI toggles remain available).
Native Sync can wait for rendering work. UI cadence does not replay missed ticks.
Qualification
covers real UI reset/timestep edits, Web generation invalidation/cancellation,
wrench reapplication, both frontend close orders and same-owner continuation.
Full-engine sanitizer runs preserve all checks; the software-renderer/driver
configuration and observed costs are recorded with the evidence.

Fixed integration fixtures use the commits and resource hashes in
`tests/fixtures/{menagerie,bcr,ebim}.json`. Fetch and verify each collection with:

```sh
python3 tests/fetch_menagerie.py --manifest tests/fixtures/ebim.json --output build/fixtures/ebim
```

Set `ROMUJOCO_MENAGERIE_DIRECTORY`, `ROMUJOCO_BCR_DIRECTORY` and
`ROMUJOCO_EBIM_DIRECTORY` to these verified roots when configuring qualification.
`robot_*` compares 200 native/SDK steps including the full integration state,
borrowed layouts and reset/Stepper behavior. With all four features enabled,
`combined_*` runs the actual Native UI alongside Web and applicable Camera/LiDAR
on one writer, including applied forces, reset/session restart and teardown.
The unchanged G1 fixture has no fixed camera; FR3 has neither a fixed camera
nor a named LiDAR site. Their missing modalities are reported explicitly.
EBiM requires application registration of the pinned native elasticity plugin;
its native physics, Native, Camera and LiDAR are exercised. The fixed official
Web client cannot load that simulation plugin, so Web diagnoses rejection
without stopping local physics. The SDK does not ship robot assets or add a
plugin loader. FR3, G1 and BCR also run two actual official browser renderers.


### Source quality

RoMuJoCo-owned C++ uses C++17, the naming rules of the public API, and the
repository's `.clang-format` (Google-derived, 100 columns). With clang-format
14 installed, run `cmake --build <build-dir> --target format-check` after
configuring. The target checks only project C++ files, not third-party code or
generated assets. Review resource ownership, exception paths, thread boundaries,
and native API contracts separately from formatting.


Symbol visibility is centralized in `include/romujoco/visibility.hpp`, adapted
from ROS 2 Humble rclcpp's Apache-2.0 visibility header. Public out-of-line
Core and Viewer methods use their respective export macros; private symbols
are hidden by the library target defaults. ROS 2 is not a build dependency.
