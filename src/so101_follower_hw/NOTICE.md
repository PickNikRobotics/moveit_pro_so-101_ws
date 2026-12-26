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
the commit pinned in the root README. Its own BSD license, its NOTICE (which
records the upstream base and PickNik's modifications) and all upstream files
are retained. This is distinct from the LeRobot CLI retry shim.
