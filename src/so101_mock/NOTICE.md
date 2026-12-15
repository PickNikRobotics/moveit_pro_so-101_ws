# SO-101 stock configuration provenance

The wrapper, SRDF, MoveIt configuration, controller configuration, waypoints and
basic Objectives originate in PickNikRobotics/moveit_pro_so-101_ws at
`412610dc0398f87b64d4566cb38ec219e4a2bd6b`, authored by Jonathan Fries.
That package declares Apache-2.0; the unchanged license text is in LICENSE.
PickNik modified these files in 2026 for the 10.x schema, package rename,
backend selection and external calibration. Existing copyright notices remain.

Robot links, inertials, joint axes and stock jaw come from the unchanged whole
`legalaspro/so101-ros-physical-ai` submodule at
`58318c905a2c61289fa907de85cb8473322fbe68`, package `so101_description`.
Its Apache-2.0 LICENSE remains at the root of that submodule. No upstream
NOTICE file is present at that revision. Meshes are referenced by package URI;
this package does not redistribute mesh copies. Both planning and simulation
use that same pinned model and joint names.
