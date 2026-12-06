# Unitree G1 examples

Use Menagerie commit `79a68d43c43bf2a2b281495be4c0fe7759506db2`,
`unitree_g1/scene.xml`, and its original assets/BSD-3-Clause license. Model
resources are external; do not add meshes to the SDK source repository.

```sh
cmake -S example/unitree_g1 -B build/g1-installed -DCMAKE_PREFIX_PATH=/path/to/sdk
cmake --build build/g1-installed --parallel 2
build/g1-installed/g1_simulation /path/to/menagerie/unitree_g1/scene.xml
build/g1-installed/g1_simulation /path/to/menagerie/unitree_g1/scene.xml --paced
# Native Viewer:
build/g1-installed/g1_simulate /path/to/menagerie/unitree_g1/scene.xml
build/g1-installed/g1_simulate /path/to/menagerie/unitree_g1/scene.xml --steps 200
```

The shared controller validates all 29 scalar position actuator transmissions,
binds once in caller order, and holds the initial `stand` joint positions.
Controls are position targets, not torques. The short headless program uses
array/vector gather/scatter and direct native diagnostics, with one physics
writer. The default is unpaced; `--paced` uses Stepper at 100% real time with
bounded application sleep and stops on numerical fault. It is an access/control
example, not a balance or walking algorithm.
Controller reset updates its targets from current qpos; application reset/state
restore must also reset timing when timing utilities are in use.

Native uses the UI/main thread for attach/render/destruction and an explicit
application writer for controller/Stepper work. It waits for readiness with a
15-second bound, synchronizes at 50 Hz, forwards after UI edits, and reapplies
a 1 N +X world COM force on pelvis before every actual step, adding to the UI
force without accumulating its own input. UI ctrl may be overwritten by the
controller at the next pre-step boundary. The writer is stopped/joined before
Viewer destruction restores the global timer. Other MuJoCo calls must be
quiescent at these global callback boundaries. `--steps` is a finite example
run; without it the application runs until the window closes. The official
Native PAUSE label is its editing gate, not the application's stepping policy.
Web also shares this controller and starts paused:

```sh
build/g1-installed/g1_web /path/to/menagerie/unitree_g1/scene.xml
build/g1-installed/g1_web /path/to/menagerie/unitree_g1/scene.xml --rate 60
```

Open the printed loopback URL and use Run, Pause, Single step and Reset. The
application claims controls at each physics boundary and publishes at 30 Hz by
default. Single step pauses and advances exactly once; reset preserves desired
run state and refreshes controller targets/timing. Closing the browser leaves
physics running; Ctrl+C/SIGTERM stops the application and joins Web. `--seconds N`
bounds the example, and `--trace` records application capture diagnostics. The
installed SDK and the source build both locate browser assets relative to the
loaded Viewer library. The optional `--assets DIR` overrides this location for
asset diagnostics; it is not needed for ordinary use. No Python/Node
runtime or separate Web server is used by the application. The renderer's native
Request control is unavailable; the page's four fixed buttons are the SDK path.

For the combined Native/Web application, configure the parent `example`
directory against the installed SDK and build `multi_viewer`:

```sh
cmake -S example -B build/examples-installed -DCMAKE_PREFIX_PATH=/path/to/sdk
cmake --build build/examples-installed --target multi_viewer --parallel 2
build/examples-installed/multi_viewer /path/to/menagerie/unitree_g1/scene.xml
```

This entry starts paused and reuses the same controller. Its sole writer applies
Native Sync/forward/resync and any model-generation restart before polling Web
controls, then reapplies the application wrench and steps/publishes. Native
window closure stops/joins that writer; the main thread destroys Native at a
MuJoCo-quiescent boundary, restores the global timer and continues the same
Simulation/Web with no second physics writer. Browser closure leaves Native
and physics running. Ctrl+C/SIGTERM ends the application; `--seconds N` bounds
its lifetime. Browser assets are located automatically in either build or
installed SDK.

On detected CPU rasterizers, the official software-rendering defaults initially
disable shadows/reflections; their native UI options remain available. Native
rendering and Sync share the official recursive mutex, with buffer swap outside
the lock. A slow UI tick does not accumulate extra sync work before every
following physics step. These presentation cadences are not hard realtime
guarantees.
