# SO-101 simulation provenance

`description/scene.xml` is generated from the expanded `so101_follower_mock` URDF using
`script/generate_scene.py`. It derives robot geometry references, kinematics
and inertials from `legalaspro/so101-ros-physical-ai` at
`58318c905a2c61289fa907de85cb8473322fbe68` (Apache-2.0, unchanged text in
LICENSE-APACHE). That upstream revision has no NOTICE file.

Modified by PickNik Inc., 2026: ROS interfaces removed from the MJCF; native
position actuators, joint damping, coarse primitive contacts, a ground plane,
lighting and an initial keyframe added. Frame-only fixed leaves become sites.
Visual meshes are loaded directly from `so101_description` package URIs. No
mesh conversions or binary copies are shipped here. Primitive contact proxies
are approximate; this is a free-space backend check, not a grasp simulation.

The generator and new configuration code are BSD-3-Clause (LICENSE).
