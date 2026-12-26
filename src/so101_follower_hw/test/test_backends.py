# Copyright 2026 PickNik Inc. Licensed under BSD-3-Clause.
"""Exercise the installed 10.x loader and xacro without instantiating hardware."""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from moveit_studio_utils_py.create_urdf import (
    create_xml_from_xacro,
    process_mappings_dict,
)
from moveit_studio_utils_py.system_config import load_system_config


WORKSPACE = Path(__file__).resolve().parents[3]


def load(name):
    return load_system_config(name, WORKSPACE)[0]


def expand(backend, **mappings):
    path = (
        Path(get_package_share_directory("so101_follower_mock"))
        / "description/so101.urdf.xacro"
    )
    result = xacro.process_file(
        str(path), mappings={"hardware_interface": backend, **mappings}
    )
    return ET.fromstring(result.toxml())


def test_10x_merged_configs_select_backend_and_clock() -> None:
    """Each backend resolves its plugin and wall-clock contract."""
    for name, backend, use_sim_time in [
        ("so101_follower_mock", "mock", False),
        ("so101_follower_sim", "mujoco", False),
        ("so101_follower_hw", "real", False),
    ]:
        config = load(name)
        params = {
            key: value
            for item in config.hardware.robot_description.urdf_params
            for key, value in item.items()
        }
        assert params["hardware_interface"] == backend
        assert config.ros_global_params["use_sim_time"] == use_sim_time
        assert config.hardware.launch_control_node
        # No simulator process, camera or sensor launch can survive into hardware.
        assert (
            config.hardware.additional_driver_launch_file.package
            == "moveit_studio_agent"
        )
        assert config.ros2_control["controllers_active_at_startup"] == [
            "joint_state_broadcaster",
            "joint_trajectory_admittance_controller",
            "gripper_controller",
        ]


def test_mock_needs_no_calibration_and_sim_exports_its_own_interfaces() -> None:
    """Mock exposes joint interfaces while simulation delegates them to MuJoCo."""
    mock = expand("mock")
    assert (
        mock.findtext("ros2_control/hardware/plugin") == "mock_components/GenericSystem"
    )
    assert len(mock.findall("ros2_control/joint")) == 6
    sim = expand("mujoco", mujoco_model="description/scene.xml")
    assert (
        sim.findtext("ros2_control/hardware/plugin")
        == "picknik_mujoco_ros/MujocoSystem"
    )
    assert sim.findall("ros2_control/joint") == []
    assert (
        sim.findtext("ros2_control/hardware/param[@name='mujoco_model']")
        == "description/scene.xml"
    )
    assert sim.findtext("ros2_control/hardware/param[@name='tf_publish_rate']") == "60"
    assert (
        sim.findtext("ros2_control/hardware/param[@name='render_publish_rate']") == "0"
    )


def test_hardware_refuses_explicit_empty_calibration_before_plugin_creation() -> None:
    """The real backend rejects an explicitly empty calibration before port access."""
    with pytest.raises(xacro.XacroException):
        expand("real", calibration_file="")


def test_hardware_default_calibration_expands_robot_description() -> None:
    """The hardware config resolves its packaged stock calibration before port access."""
    config = load("so101_follower_hw")
    packaged = (
        Path(get_package_share_directory("so101_follower_hw"))
        / "config/calibration/follower.yaml"
    )
    mappings = process_mappings_dict(config.hardware.robot_description.urdf_params)
    assert Path(mappings["calibration_file"]).resolve() == packaged.resolve()
    robot = ET.fromstring(
        create_xml_from_xacro(
            config.hardware.robot_description.urdf,
            config.hardware.robot_description.urdf_params,
        )
    )
    expected_ids = {
        "shoulder_pan": 1,
        "shoulder_lift": 2,
        "elbow_flex": 3,
        "wrist_flex": 4,
        "wrist_roll": 5,
        "gripper": 6,
    }
    joints = {joint.get("name"): joint for joint in robot.findall("ros2_control/joint")}
    assert set(joints) == set(expected_ids)
    for name, servo_id in expected_ids.items():
        assert joints[name].findtext("param[@name='id']") == str(servo_id)
        # The driver ignores `offset`; homing lives in servo EEPROM.
        assert joints[name].find("param[@name='offset']") is None
        assert joints[name].find("param[@name='homing_offset']") is None
        assert joints[name].findtext("param[@name='p_coefficient']") == "32"


def test_external_calibration_reaches_every_joint_without_effort(tmp_path) -> None:
    """External calibration reaches every real joint without an effort interface."""
    names = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
        "gripper",
    ]
    # Deliberately synthetic, nonuniform values: this file never opens a port.
    fixture = {"joints": {name: {"id": 11 + 3 * i} for i, name in enumerate(names)}}
    fixture["joints"]["wrist_roll"]["p_coefficient"] = 32
    path = tmp_path / "test-only-calibration.yaml"
    path.write_text(yaml.safe_dump(fixture))
    robot = expand(
        "real", calibration_file=str(path), usb_port="/dev/test-only-unopened"
    )
    assert (
        robot.findtext("ros2_control/hardware/plugin")
        == "feetech_ros2_driver/FeetechHardwareInterface"
    )
    for joint in robot.findall("ros2_control/joint"):
        values = fixture["joints"][joint.get("name")]
        assert int(joint.findtext("param[@name='id']")) == values["id"]
        expected_p = values.get("p_coefficient")
        assert joint.findtext("param[@name='p_coefficient']") == (
            None if expected_p is None else str(expected_p)
        )
        assert joint.find("param[@name='offset']") is None
        assert [item.get("name") for item in joint.findall("state_interface")] == [
            "position",
            "velocity",
        ]


def test_legacy_override_keys_reach_driver_but_homing_offset_never_does(
    tmp_path,
) -> None:
    """Legacy gain and offset keys reach the driver; homing_offset never does."""
    names = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
        "gripper",
    ]
    # A pre-rebase override file, as the earlier README told operators to write.
    fixture = {
        "joints": {
            name: {"id": i + 1, "offset": 2048, "homing_offset": 0}
            for i, name in enumerate(names)
        }
    }
    fixture["joints"]["shoulder_lift"]["p_cofficient"] = 32
    fixture["joints"]["elbow_flex"]["i_cofficient"] = 1
    fixture["joints"]["wrist_flex"]["d_cofficient"] = 2
    path = tmp_path / "legacy-calibration.yaml"
    path.write_text(yaml.safe_dump(fixture))
    robot = expand(
        "real", calibration_file=str(path), usb_port="/dev/test-only-unopened"
    )
    joints = {joint.get("name"): joint for joint in robot.findall("ros2_control/joint")}
    assert set(joints) == set(names)
    for name, joint in joints.items():
        assert joint.findtext("param[@name='offset']") == "2048"
        assert joint.find("param[@name='homing_offset']") is None
        for key in ("p_cofficient", "i_cofficient", "d_cofficient"):
            expected = fixture["joints"][name].get(key)
            assert joint.findtext(f"param[@name='{key}']") == (
                None if expected is None else str(expected)
            )
        for key in ("p_coefficient", "i_coefficient", "d_coefficient"):
            assert joint.find(f"param[@name='{key}']") is None
