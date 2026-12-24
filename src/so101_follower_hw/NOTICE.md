# SO-101 hardware provenance

The calibration and verification helpers, their calibration tests, and the
Verify Calibration Objective were authored by PickNik and copied from
PickNikRobotics/moveit_pro_example_ws at
`ecf364862d16279a85a57804230501c9e40ee9e9` under BSD-3-Clause (LICENSE).
The bounded bus-write retry helper and its tests use source revision
`d1f0b3e9a3227859ef495a1b65965cd4b7656188` from the same repository.
Modified by PickNik Inc., 2026: verification depends only on ROS 2 messages
and services; unit calibration is supplied externally.

The whole Feetech driver submodule is PickNikRobotics/feetech_ros2_driver at
`4b372ba7dc14a3d9120dea1f14fb1851c0a1203b` on `picknik/so101`, based on upstream
`e424839f0fb23cc0b0ade8d6e5ea166e30811356` (0.2.2). Its own BSD license and
all upstream files are retained. PickNik's five-file patch set exactly
matches the vendored driver in the example_ws main revision above: torque
lifecycle, fault-aware acknowledgements, bounded writes, and EEPROM/PID
read-before-write handling. This is distinct from the LeRobot CLI retry shim.
