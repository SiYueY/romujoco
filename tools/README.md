# Model tools

Configure with `-DROMUJOCO_BUILD_MODEL_TOOLS=ON`, build and install the SDK.
The independent `bin/romujoco-model` uses the SDK's single MuJoCo engine and
requires no Viewer or graphics dependency.

```sh
romujoco-model inspect robot.xml
romujoco-model validate robot.urdf
```

`inspect` reports compiled native counts, body parent IDs, joint qpos/DOF
blocks, actuator control/activation/output blocks and transmission target IDs,
sensor data blocks, mesh/texture/hfield paths, cameras and keyframes.
Names are quoted; empty names denote unnamed native objects. Ranges use native
compiled units (radians for hinge joints). Transmission and sensor types are
native enum values from the installed MuJoCo headers.

For `tests/fixtures/joint_actuator.xml`, actual inspection includes:

```text
joint id=0 name="free" body=1 type=free qpos_adr=0 qpos_num=7 dof_adr=0 dof_num=6 limited=0 range=[0,0]
actuator id=2 name="orientation" ctrl_adr=1 ctrl_num=3 act_adr=-1 act_num=0 force_adr=2 force_num=3 transmission=6 target=[1,-1] ctrl_limited=0 ctrl_range=[0,0]
```

For `tests/fixtures/observation.xml`, the frame-position sensor has name
`"position"`, ID 1, `adr=1 dim=3`; camera `"camera"` has ID 0 on body 1.

`validate` uses native parse/compile (or binary load), checks by-reference
texture availability and checks default qpos0 against finite ranges for
limited hinge/slide joints. It does not predict dynamics or controller behavior.
XML/MJCF, URDF, MJZ/ZIP and MJB follow native loading rules. Compiler warnings
are explicitly forwarded to stderr and still permit success. Errors return
nonzero with stderr; usage errors return 2. Success returns 0.

An unavailable `package://robot/mesh.stl` produces the native file diagnostic
and `error: unresolved package:// resource; prepare native-resolvable assets
before invoking this tool`. Prepare assets and native-resolvable references
before invoking the CLI; it does not resolve ROS packages or download models.

Conversion is implemented in the following work package.
