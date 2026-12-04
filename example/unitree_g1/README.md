# Unitree G1 examples

Use Menagerie commit `79a68d43c43bf2a2b281495be4c0fe7759506db2`,
`unitree_g1/scene.xml`, and its original assets/BSD-3-Clause license. Model
resources are external; do not add meshes to the SDK source repository.

```sh
cmake -S example/unitree_g1 -B build/g1-installed -DCMAKE_PREFIX_PATH=/path/to/sdk
cmake --build build/g1-installed --parallel 2
build/g1-installed/g1_simulation /path/to/menagerie/unitree_g1/scene.xml
build/g1-installed/g1_simulation /path/to/menagerie/unitree_g1/scene.xml --paced
```

The shared controller validates all 29 scalar position actuator transmissions,
binds once in caller order, and holds the initial `stand` joint positions.
Controls are position targets, not torques. The short headless program uses
array/vector gather/scatter and direct native diagnostics, with one physics
writer. The default is unpaced; `--paced` uses Stepper at 100% real time with
bounded application sleep and stops on numerical fault. It is an access/control
example, not a balance or walking algorithm.
Controller reset updates its targets from current qpos; application reset/state
restore must also reset timing when timing utilities are in use. Native/Web
entry points will be added with their components and share this controller.
