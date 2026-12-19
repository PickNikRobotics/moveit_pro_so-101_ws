# Copyright 2026 PickNik Inc. Licensed under BSD-3-Clause.
"""Check generation, FK and free-space dynamics of the pinned stock model."""

from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import xacro
from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "script"))
from generate_scene import generate  # noqa: E402


def rpy_matrix(rpy):
    roll, pitch, yaw = np.fromstring(rpy, sep=" ")
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def model_and_urdf(tmp_path):
    mock_share = Path(get_package_share_directory("so101_follower_mock"))
    xml = xacro.process_file(str(mock_share / "description/so101.urdf.xacro")).toxml()
    urdf = tmp_path / "stock.urdf"
    urdf.write_text(xml)
    scene = (
        Path(get_package_share_directory("so101_follower_sim"))
        / "description/scene.xml"
    )
    # Regeneration must remain deterministic and preserve upstream mesh URIs.
    generated = tmp_path / "scene.xml"
    generate(urdf).write(generated, encoding="utf-8", xml_declaration=True)
    assert ET.canonicalize(generated.read_text(), strip_text=True) == ET.canonicalize(
        scene.read_text(), strip_text=True
    )
    description = get_package_share_directory("so101_description")
    resolved = scene.read_text().replace(
        "package://so101_description/", description + "/"
    )
    return mujoco.MjModel.from_xml_string(resolved), ET.fromstring(xml)


def test_model_has_six_actuators_and_stable_free_space_motion(tmp_path):
    model, _ = model_and_urdf(tmp_path)
    assert model.nq == model.nv == model.nu == 6
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    assert data.ncon == 0
    for _ in range(2500):
        mujoco.mj_step(model, data)
    assert np.isfinite(data.qpos).all()
    assert np.max(np.abs(data.qpos - model.key_qpos[0])) < 0.03
    target = model.key_qpos[0].copy()
    target[model.joint("shoulder_pan").qposadr[0]] += 0.15
    data.ctrl[:] = target
    for _ in range(1500):
        mujoco.mj_step(model, data)
    assert np.max(np.abs(data.qpos - target)) < 0.03


def test_all_link_and_frame_poses_match_urdf_at_nonzero_angles(tmp_path):
    model, robot = model_and_urdf(tmp_path)
    data = mujoco.MjData(model)
    angles = {
        "shoulder_pan": 0.2,
        "shoulder_lift": 0.4,
        "elbow_flex": -0.7,
        "wrist_flex": -0.2,
        "wrist_roll": 0.3,
        "gripper": 0.5,
    }
    for name, value in angles.items():
        data.qpos[model.joint(name).qposadr[0]] = value
    mujoco.mj_forward(model, data)
    poses = {"world": np.eye(4)}
    pending = robot.findall("joint")
    while pending:
        remaining = len(pending)
        for joint in pending[:]:
            parent = joint.find("parent").get("link")
            if parent not in poses:
                continue
            origin = joint.find("origin")
            transform = np.eye(4)
            transform[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
            transform[:3, :3] = rpy_matrix(origin.get("rpy", "0 0 0"))
            if joint.get("type") != "fixed":
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                rotation = np.eye(4)
                quat = np.zeros(4)
                matrix = np.zeros(9)
                mujoco.mju_axisAngle2Quat(quat, axis, angles[joint.get("name")])
                mujoco.mju_quat2Mat(matrix, quat)
                rotation[:3, :3] = matrix.reshape(3, 3)
                transform = transform @ rotation
            poses[joint.find("child").get("link")] = poses[parent] @ transform
            pending.remove(joint)
        assert len(pending) < remaining, "URDF contains a disconnected joint"
    sites = {model.site(i).name for i in range(model.nsite)}
    assert "gripper_frame_link" in sites
    assert "grasp_link" in sites
    for name, transform in poses.items():
        if name == "world":
            continue
        if name in sites:
            index = model.site(name).id
            position, rotation = data.site_xpos[index], data.site_xmat[index]
        else:
            index = model.body(name).id
            position, rotation = data.xpos[index], data.xmat[index]
        np.testing.assert_allclose(position, transform[:3, 3], atol=1e-9)
        np.testing.assert_allclose(rotation.reshape(3, 3), transform[:3, :3], atol=1e-9)
