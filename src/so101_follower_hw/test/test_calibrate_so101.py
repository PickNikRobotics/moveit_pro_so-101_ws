#!/usr/bin/env python3

# Copyright 2026 PickNik Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the PickNik Inc. nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
"""Check argument defaults/overrides and the offline (no-pip) failure path.

Never invokes lerobot or a real port: subprocess.run and input are patched out.
"""

import json
import os
from pathlib import Path
import subprocess
import sys
import textwrap

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "script"))
import calibrate_so101  # noqa: E402


def test_parse_args_defaults_to_the_udev_symlink_and_arm_id():
    args = calibrate_so101.parse_args(["follower"])
    assert args.arm == "follower"
    assert args.port is None
    assert args.calibration_id is None


def test_parse_args_accepts_an_override_port_and_id():
    args = calibrate_so101.parse_args(
        ["follower", "--port", "/dev/ttyACM3", "--id", "so101_follower_2"]
    )
    assert args.port == "/dev/ttyACM3"
    assert args.calibration_id == "so101_follower_2"


def test_parse_args_rejects_an_unknown_arm():
    with pytest.raises(SystemExit):
        calibrate_so101.parse_args(["gripper"])


def test_parse_args_defaults_bus_write_retries_to_five():
    args = calibrate_so101.parse_args(["follower"])
    assert args.bus_write_retries == 5


def test_parse_args_accepts_a_bus_write_retries_override():
    args = calibrate_so101.parse_args(["follower", "--bus-write-retries", "0"])
    assert args.bus_write_retries == 0


def test_parse_args_rejects_a_negative_bus_write_retries():
    with pytest.raises(SystemExit):
        calibrate_so101.parse_args(["follower", "--bus-write-retries", "-1"])


def write_stub_lerobot(root):
    motors = root / "lerobot" / "motors"
    scripts = root / "lerobot" / "scripts"
    motors.mkdir(parents=True)
    scripts.mkdir(parents=True)
    for package in (root / "lerobot", motors, scripts):
        (package / "__init__.py").write_text("")
    (motors / "motors_bus.py").write_text(
        textwrap.dedent(
            """
            class MotorsBus:
                def _write(self, addr, length, motor_id, value, num_retry=0):
                    return ("write", num_retry)

                def _sync_write(self, addr, length, ids_values, num_retry=0):
                    return ("sync_write", num_retry)
            """
        )
    )
    (scripts / "lerobot_calibrate.py").write_text(
        textwrap.dedent(
            """
            import json
            import sys

            from lerobot.motors.motors_bus import MotorsBus


            def main():
                bus = MotorsBus()
                print(json.dumps({
                    "argv": sys.argv,
                    "calls": [
                        bus._write(1, 2, 3, 4),
                        bus._write(1, 2, 3, 4, num_retry=7),
                        bus._sync_write(1, 2, {3: 4}),
                        bus._sync_write(1, 2, {3: 4}, num_retry=7),
                    ],
                }))
            """
        )
    )


def test_run_calibration_defaults_run_the_stock_cli_with_bus_write_retries_floored(
    monkeypatch, tmp_path
):
    subdir = tmp_path / "robots" / "so_follower"
    monkeypatch.setitem(calibrate_so101.ARMS["follower"], "calibration_subdir", subdir)

    commands = []

    def fake_run(cmd, check):
        assert check
        subdir.mkdir(parents=True)
        (subdir / "so101_follower.json").write_text("{}")
        commands.append(cmd)

    real_run = subprocess.run
    monkeypatch.setattr(calibrate_so101.subprocess, "run", fake_run)
    monkeypatch.setattr("builtins.input", lambda *_: "")

    calibrate_so101.run_calibration("follower", "/dev/so101_follower", "so101_follower")

    assert commands[0][:2] == [calibrate_so101.sys.executable, "-c"]
    assert commands[0][3:] == [
        "--robot.type=so101_follower",
        "--robot.port=/dev/so101_follower",
        "--robot.id=so101_follower",
    ]
    stubs = tmp_path / "stubs"
    write_stub_lerobot(stubs)
    result = real_run(
        commands[0],
        check=True,
        capture_output=True,
        text=True,
        env={**os.environ, "PYTHONPATH": str(stubs)},
    )
    report = json.loads(result.stdout)
    assert report["calls"] == [
        ["write", 5],
        ["write", 7],
        ["sync_write", 5],
        ["sync_write", 7],
    ]
    assert report["argv"] == [
        "lerobot_calibrate",
        "--robot.type=so101_follower",
        "--robot.port=/dev/so101_follower",
        "--robot.id=so101_follower",
    ]


def test_run_calibration_with_zero_bus_write_retries_uses_the_stock_invocation(
    monkeypatch, tmp_path
):
    subdir = tmp_path / "robots" / "so_follower"
    monkeypatch.setitem(calibrate_so101.ARMS["follower"], "calibration_subdir", subdir)

    commands = []

    def fake_run(cmd, check):
        assert check
        subdir.mkdir(parents=True)
        (subdir / "so101_follower.json").write_text("{}")
        commands.append(cmd)

    monkeypatch.setattr(calibrate_so101.subprocess, "run", fake_run)
    monkeypatch.setattr("builtins.input", lambda *_: "")

    calibrate_so101.run_calibration(
        "follower", "/dev/so101_follower", "so101_follower", bus_write_retries=0
    )

    assert commands[0] == [
        calibrate_so101.sys.executable,
        "-m",
        "lerobot.scripts.lerobot_calibrate",
        "--robot.type=so101_follower",
        "--robot.port=/dev/so101_follower",
        "--robot.id=so101_follower",
    ]


def test_run_calibration_fails_loudly_if_no_json_appears(monkeypatch, tmp_path):
    monkeypatch.setitem(
        calibrate_so101.ARMS["follower"],
        "calibration_subdir",
        tmp_path / "robots" / "so_follower",
    )
    monkeypatch.setattr(calibrate_so101.subprocess, "run", lambda cmd, check: None)
    monkeypatch.setattr("builtins.input", lambda *_: "")

    with pytest.raises(SystemExit):
        calibrate_so101.run_calibration(
            "follower", "/dev/so101_follower", "so101_follower"
        )


def test_run_calibration_reports_a_nonzero_exit_without_a_traceback(
    monkeypatch, tmp_path
):
    monkeypatch.setitem(
        calibrate_so101.ARMS["follower"],
        "calibration_subdir",
        tmp_path / "robots" / "so_follower",
    )

    def fake_run(cmd, check):
        raise calibrate_so101.subprocess.CalledProcessError(1, cmd)

    monkeypatch.setattr(calibrate_so101.subprocess, "run", fake_run)
    monkeypatch.setattr("builtins.input", lambda *_: "")

    with pytest.raises(SystemExit) as exit_info:
        calibrate_so101.run_calibration(
            "follower", "/dev/so101_follower", "so101_follower"
        )
    assert "status 1" in str(exit_info.value)
    assert "power supply" in str(exit_info.value)


def test_run_calibration_says_so_when_existing_json_is_kept(
    monkeypatch, tmp_path, capsys
):
    subdir = tmp_path / "robots" / "so_follower"
    subdir.mkdir(parents=True)
    existing = subdir / "so101_follower.json"
    existing.write_text("{}")
    monkeypatch.setitem(calibrate_so101.ARMS["follower"], "calibration_subdir", subdir)
    monkeypatch.setattr(calibrate_so101.subprocess, "run", lambda cmd, check: None)
    monkeypatch.setattr("builtins.input", lambda *_: "")

    calibrate_so101.run_calibration("follower", "/dev/so101_follower", "so101_follower")

    out = capsys.readouterr().out
    assert "Kept existing" in out
    assert "Wrote" not in out


def test_main_refuses_to_run_when_lerobot_is_not_importable(monkeypatch):
    monkeypatch.setattr(calibrate_so101, "check_lerobot_available", lambda: False)
    with pytest.raises(SystemExit):
        calibrate_so101.main(["follower"])
