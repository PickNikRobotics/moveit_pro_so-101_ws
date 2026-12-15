# Copyright 2026 PickNik Inc. Licensed under BSD-3-Clause.
"""Exercise the installed 10.x loader and xacro without instantiating hardware."""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from moveit_studio_utils_py.system_config import load_system_config


WORKSPACE = Path(__file__).resolve().parents[3]


def load(name):
    return load_system_config(name, WORKSPACE)[0]


def expand(backend, **mappings):
    path = (
        Path(get_package_share_directory("so101_mock")) / "description/so101.urdf.xacro"
    )
    result = xacro.process_file(
        str(path), mappings={"hardware_interface": backend, **mappings}
    )
    return ET.fromstring(result.toxml())


def test_10x_merged_configs_select_backend_and_clock() -> None:
    """Each backend resolves its plugin and wall-clock contract."""
    for name, backend, use_sim_time in [
        ("so101_mock", "mock", False),
        ("so101_sim", "mujoco", False),
        ("so101_hw", "real", False),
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
    assert {
        key: value
        for item in load("so101_hw").hardware.robot_description.urdf_params
        for key, value in item.items()
    }["calibration_file"] == ""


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


def test_hardware_refuses_missing_calibration_before_plugin_creation() -> None:
    """The real backend rejects absent per-unit calibration before port access."""
    with pytest.raises(xacro.XacroException):
        expand("real")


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
    fixture = {
        "joints": {
            name: {"id": i + 1, "offset": 2000 + 7 * i} for i, name in enumerate(names)
        }
    }
    fixture["joints"]["wrist_roll"]["p_cofficient"] = 32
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
        assert int(joint.findtext("param[@name='offset']")) == values["offset"]
        assert [item.get("name") for item in joint.findall("state_interface")] == [
            "position",
            "velocity",
        ]
