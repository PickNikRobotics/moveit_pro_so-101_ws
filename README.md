# SO-101 workspace for MoveIt Pro

This vendor workspace supports **MoveIt Pro 10.x on ROS 2 Jazzy**. It models
one stock SO-101 follower arm with its supplied jaw.

| Config | Parent | Backend |
| --- | --- | --- |
| `so101_mock` | none | ros2_control `GenericSystem`, no devices |
| `so101_sim` | `so101_mock` | MuJoCo, six position actuators |
| `so101_hw` | `so101_sim` | Feetech STS3215 serial bus |

These are the workspace's own backend variations. For another robot or an
independent example world, copy and rename the configuration you need. Build
this workspace separately from example_ws: both currently contain a package
named `so101_sim`, and they must not share an overlay.

The `picknik_boston_so101` branch tracks `main` until the Boston arm is reassembled and has no Boston-specific configuration.

Main targets the 10.x schema and uses the current `moveit_pro_empty_ws`
scaffolding. Existing `v8.3`, `v8.10` and `v9.4` branches are inherited
historical scaffolding; they are **not supported SO-101 configurations**. Do
not use those branches for this robot.

## Clone and build

```bash
git clone --recurse-submodules https://github.com/PickNikRobotics/moveit_pro_so-101_ws.git
cd moveit_pro_so-101_ws
git lfs pull
git submodule foreach --recursive 'git lfs pull'
mkdir -p calibration
```

In an installed MoveIt Pro 10.x environment, select this workspace and
`so101_mock` with `moveit_pro configure`, then run `moveit_pro build` and
`moveit_pro run`. Select `so101_sim` to exercise the physics backend. The Home,
Ready, Open Gripper and Close Gripper Objectives provide basic motion checks.
The arm has five arm DOFs; full six-axis Cartesian jog is not generally
reachable. Joint jog is the primary manual motion interface.

The MuJoCo model shares the exact stock link frames, inertials, joint axes and
visual meshes with the URDF. Contacts use coarse convex box proxies. It is a
minimal free-space backend example; grasp/contact fidelity is not qualified.
The simulator starts at the generic Home pose and has no cameras or separate
simulator launch process. Its MuJoCo loop uses wall time because it does not
publish `/clock`. Selecting the hardware backend does not leave a simulator
process, simulated sensors or controllers running underneath it.

## Pinned source dependencies

Both repositories are retained whole as HTTPS submodules under
`src/external_dependencies`; gitlinks pin the exact commits. Do not replace
them with selective source copies or update them implicitly during a build.

- `PickNikRobotics/feetech_ros2_driver`, branch `picknik/so101`, commit
  `aa9745cec6ff18628e83d60151c71f923737504c` (based on upstream 0.2.2,
  `e424839f0fb23cc0b0ade8d6e5ea166e30811356`). This carries the existing
  PickNik torque lifecycle, status checks, bounded writes and EEPROM fixes.
- `legalaspro/so101-ros-physical-ai`, commit
  `58318c905a2c61289fa907de85cb8473322fbe68`; only its unchanged
  `so101_description` package is built.

The description repository also contains applications and its own nested
Feetech driver. Those are retained as upstream source but are not dependencies
of this configuration. `colcon-defaults.yaml` explicitly selects source paths
for build/test/list, and `scripts/validate_workspace.sh dependencies` scopes
rosdep to the same paths for the Dockerfile and CI. A bare
`rosdep install --from-paths src` or a custom recursive colcon command would
discover unrelated applications and a duplicate driver. Use the script for
rosdep and the checked-in colcon defaults for builds. The selected PickNik
driver shadows an installed apt binary, with an explicit colcon
`allow-overriding` entry.

## Hardware setup

Use the hardware instructions in [src/so101_hw/README.md](src/so101_hw/README.md)
for adapter access, calibration, startup and torque semantics. Starting
`so101_hw` can enable torque and move the arm; first bring-up requires a
supported arm and clear travel. Main deliberately ships no per-unit
calibration default.

## Validation and licensing

After sourcing the MoveIt Pro overlay in a container:

```bash
bash scripts/validate_workspace.sh dependencies
bash scripts/validate_workspace.sh
```

Tests cover backend expansion and 10.x merged configuration, missing
calibration refusal, calibration retry CLI behavior, model regeneration,
URDF/MJCF frame agreement and bounded simulation motion. They access no serial
ports. Check physical calibration and motion on your own installation.

Repository scaffolding and new code use BSD-3-Clause. The stock configuration
and generated robot description also carry Apache-2.0; package manifests,
LICENSE files and NOTICE files identify the applicable sources and revisions.
Unchanged whole submodules retain their own licenses.
