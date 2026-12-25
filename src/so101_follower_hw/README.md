# SO-101 physical backend (MoveIt Pro 10.x)

`so101_follower_hw` inherits common stock geometry and controllers through `so101_follower_sim`.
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
python3 src/so101_follower_hw/script/calibrate_so101.py follower \
  --port /dev/so101_follower --id my_follower
```

The helper wraps LeRobot's private bus-write functions to floor their retry
count at **5**, working around adapters that drop the first reply. Use
`--bus-write-retries N` to change this bounded count; **0** invokes the stock
CLI without the wrapper. This shim is separate from the driver's three-attempt
write retries. It is tied to the documented LeRobot interface and must be
rechecked when changing LeRobot versions. Offline tests exercise the wrapper.

Hold the homing pose at LeRobot's homing prompt, not during the range-of-motion sweep that follows it: every arm joint at the middle of its range of motion, `wrist_roll` centered/neutral, and the gripper fully closed (jaws touching, not squeezed). LeRobot's prompt says to move the arm to the middle of its range; the gripper is the exception, because the URDF's gripper zero is the closed end of travel. The helper prints the same pose before it starts LeRobot. Calibration writes homing offsets into the servos' EEPROM and produces LeRobot JSON under `~/.cache/huggingface/lerobot/calibration/`. Do not substitute a different arm's measurements or apply the EEPROM homing offset twice.

After LeRobot EEPROM homing, the stock follower uses IDs 1 through 6 in joint order. `config/calibration/follower.yaml` contains those IDs, plus `p_coefficient: 32` for every joint, and is selected by default, so a stock arm needs no workspace-local calibration file. The default assumes LeRobot EEPROM homing was completed on this arm before use; without it, reported joint states and planned motion are wrong and no error is raised. With correctly calibrated EEPROM homing, the raw tick at URDF zero is normally 2048. The driver's zero is fixed at that tick: `reported_rad = (raw_tick - 2048) * 2*pi/4096`. It ignores an `offset` key, and logs a warning when a calibration file sets one; this workspace forwards an `offset` from an override file so that warning appears.

If an arm needs different values, you can override the default with an external file. Create `calibration/follower.yaml` in this workspace's `calibration/` directory (created by `mkdir -p calibration` during setup); it is ignored by git and mounted read-only at `/so101_calibration/follower.yaml` in both Runtime and driver containers. Set `calibration_file` in `src/so101_follower_hw/config/config.yaml` to `/so101_calibration/follower.yaml`. The file needs a `joints` entry for every joint with its `id`; optional `p_coefficient`, `i_coefficient`, and `d_coefficient` entries set EEPROM gains. Omitted gains leave stored values unchanged. The legacy spellings `p_cofficient`, `i_cofficient`, and `d_cofficient` still set the same gains but are deprecated, and the driver logs a warning for them; rename them to the upstream keys. Remove any `offset` entry: it no longer corrects a joint's zero, and the driver ignores it with a warning. Do not add `homing_offset`: the driver writes it to servo EEPROM, which overwrites the homing offset LeRobot calibration stored there. Re-home with LeRobot to change the zero. LeRobot calibration writes P=16, at which a loaded arm ends Move to Home and Move to Ready short under gravity and the controller aborts with `Goal tolerance violated` on `shoulder_lift` or `elbow_flex`. The stock file therefore sets the STS3215 factory P=32 on every joint; copy those entries into an override unless you select other gains deliberately. Files used by the Runtime must use paths visible inside that container.

## First state, first motion and stop

1. With power off, secure the base, clear travel and support the arm in a
   known pose. Check servo IDs, cable order and power ratings.
2. Select this workspace and `so101_follower_hw` in `moveit_pro configure`, build,
   then start. Configuration releases torque; activation reads the current
   joints, seeds hold commands from that measurement, and enables torque on
   commanded joints. Starting the stack therefore arms the follower.
3. Inspect `/joint_states` for all six finite positions in plausible ranges. Before any planned motion, confirm each joint's reported direction and zero match the model.
4. Optionally, after LeRobot calibration, run Verify Calibration as a recommended check; it is not required before motion. Hold the arm at its URDF-zero pose. The check reports per-joint tick errors. If errors remain, re-home the arm with LeRobot, then restart and recheck.
5. Begin with a small joint-space move, then a small jaw move. Check tracking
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
