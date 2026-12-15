# SO-101 physical backend (MoveIt Pro 10.x)

`so101_hw` inherits common stock geometry and controllers through `so101_sim`.
The physical plugin is the pinned PickNik Feetech fork, not the differently
configured driver nested inside the description repository. It streams
position commands and reports position/velocity. No force sensing or effort
state interface is provided. A configured control-loop rate is not a measured
bus-bandwidth claim.

## Adapter and calibration

Use the STS3215 bus adapter, matching servo voltage and a supported arm. Add
the operator to `dialout`, reconnect the login session, and create a local
udev rule from `config/udev/99-so101.rules.example`, substituting the adapter's
actual serial. Use `/dev/so101_follower` rather than an unstable `ttyACM` index.
The driver uses 1 Mbaud. The runtime container hosts ros2_control, so this
workspace's compose overlay exposes `/dev` there as well as in `drivers`.

Support the arm before calibration; it releases torque. The helper invokes
an already-installed LeRobot CLI and installs nothing itself. One known
source revision is shown in the helper's docstring. Use that Python
environment:

```bash
python3 src/so101_hw/script/calibrate_so101.py follower \
  --port /dev/so101_follower --id my_follower
```

The helper wraps LeRobot's private bus-write functions to floor their retry
count at **5**, working around adapters that drop the first reply. Use
`--bus-write-retries N` to change this bounded count; **0** invokes the stock
CLI without the wrapper. This shim is separate from the driver's three-attempt
write retries. It is tied to the documented LeRobot interface and must be
rechecked when changing LeRobot versions. Offline tests exercise the wrapper.

Hold all arm joints at their mechanical/URDF zero when homing. The stock
jaw's URDF zero is near closed, rather than halfway open. Calibration writes
homing offsets into the servos' EEPROM and produces LeRobot JSON under
`~/.cache/huggingface/lerobot/calibration/`. Do not substitute a different
arm's measurements or apply the EEPROM homing offset twice.

Create an external `calibration/follower.yaml` in this workspace. It is
ignored by git and mounted read-only at `/so101_calibration/follower.yaml`.
For each of `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`,
`wrist_roll` and `gripper`, supply a `joints` entry with `id` and `offset`:

```yaml
joints:
  shoulder_pan:
    id: 1
    offset: 2048
    # Optional EEPROM gains; spelling matches upstream's parameter names.
    # p_cofficient: 32
```

This is one entry illustrating the schema, not a complete arm calibration.
Assign each actual servo ID. With correctly calibrated EEPROM homing, the raw
tick at URDF zero is normally 2048. The driver's zero is
`reported_rad = (raw_tick - offset) * 2*pi/4096`. Only when EEPROM homing was
not applied does the external offset incorporate that correction. Verify
every joint against its physical zero. Optional `p_cofficient`,
`i_cofficient`, `d_cofficient` entries set EEPROM gains; omitted entries leave
stored gains unchanged. LeRobot calibration may write P=16; the STS3215
factory P=32 may track a loaded arm differently. Select gains deliberately.

In `src/so101_hw/config/config.yaml`, set the `calibration_file` URDF parameter
to `/so101_calibration/follower.yaml`. The default empty value causes URDF
expansion to fail before any hardware plugin is instantiated. The serial
port and calibration path can be changed for another unit. Files used by the
runtime must use paths visible inside that container.

## First state, first motion and stop

1. With power off, secure the base, clear travel and support the arm in a
   known pose. Check servo IDs, cable order and power ratings.
2. Select this workspace and `so101_hw` in `moveit_pro configure`, build,
   then start. Configuration releases torque; activation reads the current
   joints, seeds hold commands from that measurement, and enables torque on
   commanded joints. Starting the stack therefore arms the follower.
3. Inspect `/joint_states` for all six finite positions in plausible ranges.
   Before any planned motion, confirm each joint's reported direction and
   zero match the model. With the arm supported at URDF zero, Verify
   Calibration reports fresh per-joint tick errors; correct the external
   offset by `offset += error_ticks`, then restart and recheck.
4. Begin with a small joint-space move, then a small jaw move. Check tracking
   and stop behavior before using generic Home/Ready waypoints. Those are
   demonstration poses, not measured safe poses for your installation.

A lifecycle deactivate attempts torque-off on every servo. The arm can fall
when torque is released. A process/container stop does **not** guarantee a
lifecycle transition and can leave servo torque enabled; controller switching
alone does not deactivate the hardware component. Support the arm before
hardware deactivation or cutting bus power. Ensure an independent way to
remove bus power is available during bring-up.

The driver checks write acknowledgements and servo status, fails activation
on an initial-read error, and attempts torque-off cleanup after a partial
activation failure. Communication failure still prevents proof that every
servo accepted torque-off. This is community integration code; hardware
acceptance, load limits, servo signs and physical retry behavior must be
qualified on the actual installation.
