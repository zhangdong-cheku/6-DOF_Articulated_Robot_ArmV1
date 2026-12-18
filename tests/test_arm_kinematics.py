import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "sdk"))
from arm_kinematics import (
    AXIS_GEAR_RATIOS,
    LINK_LENGTHS_MM,
    Pose3D,
    clamp_joints,
    export_ble_targets_csv,
    format_serial_command,
    forward_kinematics,
    get_axis_gear_ratio,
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


def test_urdf_link_lengths_match_sdk():
    urdf_path = REPO_ROOT / "urdf" / "arm_6dof_v1.urdf"
    assert urdf_path.exists()
    root = ET.fromstring(urdf_path.read_text(encoding="utf-8"))
    joints = {j.attrib["name"]: j for j in root.findall("joint")}
    j2_z = float(joints["joint2"].find("origin").attrib["xyz"].split()[2]) * 1000.0
    j3_z = float(joints["joint3"].find("origin").attrib["xyz"].split()[2]) * 1000.0
    j4_z = float(joints["joint4"].find("origin").attrib["xyz"].split()[2]) * 1000.0
    j5_z = float(joints["joint5"].find("origin").attrib["xyz"].split()[2]) * 1000.0
    j6_z = float(joints["joint6"].find("origin").attrib["xyz"].split()[2]) * 1000.0
    assert math.isclose(j2_z, LINK_LENGTHS_MM["d1_base_height"], abs_tol=0.5)
    assert math.isclose(j3_z + j4_z, LINK_LENGTHS_MM["a2_upper_arm"], abs_tol=0.5)
    assert math.isclose(j5_z, LINK_LENGTHS_MM["a3_forearm"], abs_tol=0.5)
    assert math.isclose(j6_z, LINK_LENGTHS_MM["d5_wrist_flange"], abs_tol=0.5)

    # Vertical home pose height = d1 + a2 + a3 + d5 = 510.0 mm
    home = forward_kinematics([0, 0, 0, 0, 0])
    assert math.isclose(home.z_mm, sum(LINK_LENGTHS_MM.values()), abs_tol=1e-3)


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


def test_export_ble_targets_csv_per_axis_and_scalar(tmp_path):
    csv_default = export_ble_targets_csv(tmp_path / "targets_axis.csv", [10, 10, 10, 10, 10])
    lines = csv_default.read_text(encoding="utf-8").strip().splitlines()
    assert "data_type,angle" in lines[0]
    assert "group_size,5" in lines[1]
    assert math.isclose(float(lines[2].split(",")[1]), math.radians(10.0) * AXIS_GEAR_RATIOS[1], rel_tol=1e-4)
    assert math.isclose(float(lines[4].split(",")[1]), math.radians(10.0) * AXIS_GEAR_RATIOS[3], rel_tol=1e-4)
    assert get_axis_gear_ratio(3, single_stage_distal=True) == 10.0
