#!/usr/bin/env python3
# Copyright 2026 PickNik Inc. Licensed under BSD-3-Clause.
"""Generate the minimal stock SO-101 MJCF from its expanded mock URDF.

Visuals reuse upstream package URIs. Contacts deliberately use coarse primitive
proxies, not convex hulls of concave jaw meshes. This model supports backend
bring-up and free-space motion, not contact/grasp qualification.

Usage after building and sourcing this workspace:
  xacro $(ros2 pkg prefix so101_follower_mock)/share/so101_follower_mock/description/so101.urdf.xacro > /tmp/so101.urdf
  python3 generate_scene.py /tmp/so101.urdf scene.xml
"""

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path

# Position, half-size in the URDF link frame, metres. Each proxy is convex.
COLLISION_BOXES = {
    "base_link": ("0 0 0.025", "0.035 0.04 0.025"),
    "shoulder_link": ("-0.03 0 -0.02", "0.035 0.025 0.04"),
    "upper_arm_link": ("-0.065 0 0.018", "0.06 0.018 0.025"),
    "lower_arm_link": ("-0.065 -0.01 0.018", "0.06 0.018 0.025"),
    "wrist_link": ("0 -0.025 0.025", "0.025 0.025 0.02"),
    "gripper_link": ("0 0 -0.03", "0.02 0.02 0.03"),
    "moving_jaw_so101_v1_link": ("0 -0.025 0.018", "0.008 0.025 0.012"),
}


def quaternion(rpy):
    """URDF fixed-axis roll/pitch/yaw to MuJoCo w/x/y/z."""
    r, p, y = [v / 2 for v in map(float, rpy.split())]
    cr, sr, cp, sp, cy, sy = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(y),
        math.sin(y),
    )
    return " ".join(
        map(
            str,
            (
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ),
        )
    )


def origin(element):
    value = element.find("origin")
    if value is None:
        return {"pos": "0 0 0", "quat": "1 0 0 0"}
    return {
        "pos": value.get("xyz", "0 0 0"),
        "quat": quaternion(value.get("rpy", "0 0 0")),
    }


def generate(urdf):
    robot = ET.parse(urdf).getroot()
    links = {link.get("name"): link for link in robot.findall("link")}
    joints = robot.findall("joint")
    model = ET.Element("mujoco", model="so101")
    model.append(
        ET.Comment(
            "Generated from the pinned so101_description URDF; modified by PickNik Inc., 2026. See NOTICE.md. Regenerate with script/generate_scene.py."
        )
    )
    ET.SubElement(model, "compiler", angle="radian", autolimits="true")
    ET.SubElement(model, "option", timestep="0.002", integrator="implicitfast")
    visual = ET.SubElement(model, "visual")
    ET.SubElement(visual, "quality", shadowsize="2048", offsamples="4")
    asset = ET.SubElement(model, "asset")
    world = ET.SubElement(model, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 2", dir="0 0 -1", directional="true")
    # No furniture or bench; a ground plane only.
    ET.SubElement(
        world,
        "geom",
        name="ground",
        type="plane",
        pos="0 0 -0.01",
        size="1 1 0.05",
        rgba="0.3 0.3 0.3 1",
    )
    actuator = ET.SubElement(model, "actuator")
    joint_order = []
    mesh_names = {}

    def add_link(name, parent, joint=None):
        link = links[name]
        children = [
            child for child in joints if child.find("parent").get("link") == name
        ]
        # URDF frame-only fixed leaves carry no physical inertia. Some upstream
        # frames use a tiny placeholder mass with a zero tensor; keep their pose
        # as a site rather than making MuJoCo diagonalize that dummy tensor.
        if (
            joint is not None
            and joint.get("type") == "fixed"
            and not children
            and not link.findall("visual")
            and not link.findall("collision")
        ):
            ET.SubElement(
                parent, "site", name=name, **origin(joint), size="0.002", group="4"
            )
            return
        body = ET.SubElement(
            parent, "body", name=name, **(origin(joint) if joint is not None else {})
        )
        inertial = link.find("inertial")
        if inertial is not None and float(inertial.find("mass").get("value")) > 0:
            inertia = inertial.find("inertia")
            # The selected upstream exports all inertia tensors in link-aligned frames.
            assert inertial.find("origin").get("rpy", "0 0 0") == "0 0 0"
            ET.SubElement(
                body,
                "inertial",
                pos=origin(inertial)["pos"],
                mass=inertial.find("mass").get("value"),
                fullinertia=" ".join(
                    inertia.get(k) for k in ["ixx", "iyy", "izz", "ixy", "ixz", "iyz"]
                ),
            )
        if joint is not None and joint.get("type") != "fixed":
            assert joint.get("type") == "revolute"
            limits = joint.find("limit")
            joint_name = joint.get("name")
            ET.SubElement(
                body,
                "joint",
                name=joint_name,
                type="hinge",
                axis=joint.find("axis").get("xyz"),
                range=f'{limits.get("lower")} {limits.get("upper")}',
                damping="0.15",
                armature="0.01",
            )
            ET.SubElement(
                actuator,
                "position",
                name=joint_name,
                joint=joint_name,
                kp="40",
                kv="2",
                ctrlrange=f'{limits.get("lower")} {limits.get("upper")}',
                forcerange="-2 2",
            )
            joint_order.append(joint_name)
        for item in link.findall("visual"):
            mesh = item.find("geometry/mesh")
            if mesh is None:
                continue
            key = (mesh.get("filename"), mesh.get("scale", "1 1 1"))
            if key not in mesh_names:
                mesh_names[key] = f"mesh_{len(mesh_names)}"
                ET.SubElement(
                    asset, "mesh", name=mesh_names[key], file=key[0], scale=key[1]
                )
            ET.SubElement(
                body,
                "geom",
                type="mesh",
                mesh=mesh_names[key],
                **origin(item),
                contype="0",
                conaffinity="0",
                group="2",
                rgba="0.8 0.78 0.72 1",
                density="0",
            )
        if name in COLLISION_BOXES:
            pos, size = COLLISION_BOXES[name]
            ET.SubElement(
                body,
                "geom",
                name=f"{name}_contact",
                type="box",
                pos=pos,
                size=size,
                rgba="0 0.6 0 0.2",
                group="3",
                density="0",
            )
        for child in joints:
            if child.find("parent").get("link") == name:
                add_link(child.find("child").get("link"), body, child)

    for root_joint in joints:
        if root_joint.find("parent").get("link") == "world":
            add_link(root_joint.find("child").get("link"), world, root_joint)
    # Exclude the same near-neighbour pairs as the planning SRDF.
    contact = ET.SubElement(model, "contact")
    names = list(COLLISION_BOXES)
    for i, name in enumerate(names):
        for other in names[i + 1 : i + 3]:
            ET.SubElement(contact, "exclude", body1=name, body2=other)
    positions = {
        "shoulder_pan": 0,
        "shoulder_lift": 0.6,
        "elbow_flex": -1,
        "wrist_flex": -0.6,
        "wrist_roll": 0,
        "gripper": 0,
    }
    values = " ".join(str(positions[name]) for name in joint_order)
    ET.SubElement(
        ET.SubElement(model, "keyframe"), "key", name="home", qpos=values, ctrl=values
    )
    ET.indent(model)
    return ET.ElementTree(model)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    generate(args.urdf).write(args.output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
