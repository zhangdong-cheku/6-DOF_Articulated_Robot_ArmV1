import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sdk"))
from arm_kinematics import (
    Pose3D,
    clamp_joints,
    export_ble_targets_csv,
    format_serial_command,
    forward_kinematics,
    inverse_kinematics,
    quintic_trajectory,
)


def test_fk_ik_roundtrip():
    joints = [25.0, 30.0, 45.0, 0.0, 15.0]
    pose = forward_kinematics(joints)
    solved = inverse_kinematics(pose, elbow_up=True)
    pose2 = forward_kinematics(solved)
    assert math.isclose(pose.x_mm, pose2.x_mm, abs_tol=0.5)
    assert math.isclose(pose.y_mm, pose2.y_mm, abs_tol=0.5)
    assert math.isclose(pose.z_mm, pose2.z_mm, abs_tol=0.5)


def test_joint_clamping():
    clamped = clamp_joints([200.0, -120.0, 180.0, -200.0, 150.0, 120.0])
    assert clamped == [165.0, -90.0, 135.0, -160.0, 110.0, 100.0]


def test_unreachable_pose_raises():
    with pytest.raises(ValueError):
        inverse_kinematics(Pose3D(900.0, 0.0, 500.0, 0.0))


def test_quintic_trajectory_endpoints():
    traj = quintic_trajectory([0, 0, 0, 0, 0], [30, 20, -15, 10, 5], steps=11)
    assert len(traj) == 11
    assert traj[0] == [0.0, 0.0, 0.0, 0.0, 0.0]
    assert traj[-1] == [30.0, 20.0, -15.0, 10.0, 5.0]
    assert format_serial_command(45.5) == "OUT_DEG=45.50\n"


def test_export_ble_targets_csv(tmp_path):
    csv_file = export_ble_targets_csv(tmp_path / "targets.csv", [10, 20, 30, 0, 0], gear_ratio=100.0)
    text = csv_file.read_text(encoding="utf-8")
    assert "data_type,angle" in text
    assert "group_size,5" in text
