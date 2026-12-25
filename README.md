# SO-101 workspace for MoveIt Pro

This vendor workspace supports **MoveIt Pro 10.x on ROS 2 Jazzy**. It models
one stock SO-101 follower arm with its supplied jaw.

| Config | Parent | Backend |
| --- | --- | --- |
| `so101_follower_mock` | none | ros2_control `GenericSystem`, no devices |
| `so101_follower_sim` | `so101_follower_mock` | MuJoCo, six position actuators |
| `so101_follower_hw` | `so101_follower_sim` | Feetech STS3215 serial bus |

These are the workspace's own backend variations. For another robot or an
independent example world, copy and rename the configuration you need. Their
`so101_follower_*` names avoid collisions with the separate SO-101 simulation
package in moveit_pro_example_ws.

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

`calibration/` holds optional per-unit calibration overrides. The MoveIt Pro Runtime and driver container mount it read-only, so create it before the first run to keep Docker from creating it as root.

In an installed MoveIt Pro 10.x environment, select this workspace and
`so101_follower_mock` with `moveit_pro configure`, then run `moveit_pro build` and
`moveit_pro run`. Select `so101_follower_sim` to exercise the physics backend. The Home,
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

- `PickNikRobotics/feetech_ros2_driver`, commit
  `307a39ee9ecb268446db58bb98709ded1e6d2c70`, the head of fork PR #2
  (`fm/feetech-fork-rebase-upstream`, targeting `picknik/so101`). It merges
  upstream `ros-physical-ai/feetech_ros2_driver` main
  `34ceab684c9e35bda67e985b3beebc61255267ac` into the fork and
  carries the PickNik torque lifecycle, status checks, bounded writes and
  read-before-write EEPROM settings.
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

Use the hardware instructions in [src/so101_follower_hw/README.md](src/so101_follower_hw/README.md)
for adapter access, calibration, startup and torque semantics. Starting
`so101_follower_hw` can enable torque and move the arm; first bring-up requires a
supported arm and clear travel. Main ships the stock follower calibration and selects it by default. That default assumes LeRobot EEPROM homing was completed on the arm before use; override it only when an arm needs different values.

## Validation and licensing

After sourcing the MoveIt Pro overlay in a container:

```bash
bash scripts/validate_workspace.sh dependencies
bash scripts/validate_workspace.sh
```

Tests cover backend expansion and 10.x merged configuration, packaged stock calibration expansion, explicit empty-calibration refusal, calibration retry CLI behavior, model regeneration,
URDF/MJCF frame agreement and bounded simulation motion. They access no serial
ports. Check physical calibration and motion on your own installation.

Repository scaffolding and new code use BSD-3-Clause. The stock configuration
and generated robot description also carry Apache-2.0; package manifests,
LICENSE files and NOTICE files identify the applicable sources and revisions.
Unchanged whole submodules retain their own licenses.
