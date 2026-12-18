"""6-DOF Articulated Robot Arm V1 — Kinematics, Trajectory & Control SDK (v1.3.0).

Link dimensions and joint origins are backfilled directly from the SolidWorks URDF
export (`assembled_arm.urdf`):
  - joint1 -> joint2: xyz = (0.0000, -0.0005, 0.0780) m  => d1_base_height = 78.0 mm
  - joint2 -> joint3: xyz = (0.0000,  0.1580, -0.0015) m => upper-arm stage 1 = 158.0 mm
  - joint3 -> joint4: xyz = (0.0000, -0.0310,  0.0610) m => upper-arm roll module = 61.0 mm (a2 = 219.0 mm)
  - joint4 -> joint5: xyz = (-0.1450, 0.0000, -0.0310) m => a3_forearm = 145.0 mm (lateral +-31.0 mm cancels)
  - wrist flange + adapter: d5_wrist_flange = 68.0 mm
"""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Mapping, Sequence, Tuple, Union

JOINT_LIMITS_DEG: Tuple[Tuple[float, float], ...] = (
    (-165.0, 165.0),  # J1 Base yaw
    (-90.0, 90.0),    # J2 Shoulder pitch
    (-135.0, 135.0),  # J3 Elbow / upper-arm pitch
    (-160.0, 160.0),  # J4 Forearm roll
    (-110.0, 110.0),  # J5 Wrist pitch
    (0.0, 100.0),     # J6 End-effector gripper aperture (%)
)

# Exact CAD-derived link lengths in millimeters (from SolidWorks URDF transforms)
LINK_LENGTHS_MM: Dict[str, float] = {
    "d1_base_height": 78.0,
    "a2_upper_arm": 219.0,   # 158.0 mm (link2) + 61.0 mm (link3 axial offset)
    "a3_forearm": 145.0,     # link4 elbow-to-wrist length
    "d5_wrist_flange": 68.0, # link5 flange + ISO-style EE adapter
}

# Raw SolidWorks URDF joint origin vectors in meters for URDF/ROS2 parity verification
URDF_JOINT_ORIGINS_M: Dict[str, Tuple[float, float, float]] = {
    "joint1": (0.0, 0.0, 0.0),
    "joint2": (0.0, -0.0005, 0.078),
    "joint3": (0.0, 0.158, -0.0015),
    "joint4": (0.0, -0.031, 0.061),
    "joint5": (-0.145, 0.0, -0.031),
}

# Per-axis cycloidal reducer ratio table matching FOC.h `getAxisGearRatio(MY_DEVICE_ID)`:
# J1/J2 use 15x15 = 225:1 double-stage cycloidal drives; J3/J4/J5 use 15x10 = 150:1 hybrid drives
# (or 10.0 if assembled in single-stage 1:10 configuration).
AXIS_GEAR_RATIOS: Dict[int, float] = {
    1: 225.0,
    2: 225.0,
    3: 150.0,
    4: 150.0,
    5: 150.0,
}


@dataclass(frozen=True)
class Pose3D:
    x_mm: float
    y_mm: float
    z_mm: float
    pitch_deg: float = 0.0


def clamp_joints(angles_deg: Sequence[float]) -> List[float]:
    """Clamp joint targets into safe mechanical envelopes."""
    if len(angles_deg) not in (5, 6):
        raise ValueError(f"Expected 5 or 6 joint values, got {len(angles_deg)}")
    out: List[float] = []
    for idx, val in enumerate(angles_deg):
        lo, hi = JOINT_LIMITS_DEG[idx]
        out.append(max(lo, min(hi, float(val))))
    return out


def forward_kinematics(joints_deg: Sequence[float]) -> Pose3D:
    """Compute wrist-flange Cartesian position (mm) from 5 arm joint angles (deg)."""
    clamped = clamp_joints(joints_deg)
    q1, q2, q3, _q4, q5 = [math.radians(a) for a in clamped[:5]]
    d1 = LINK_LENGTHS_MM["d1_base_height"]
    a2 = LINK_LENGTHS_MM["a2_upper_arm"]
    a3 = LINK_LENGTHS_MM["a3_forearm"]
    d5 = LINK_LENGTHS_MM["d5_wrist_flange"]

    r_wrist = a2 * math.sin(q2) + a3 * math.sin(q2 + q3) + d5 * math.sin(q2 + q3 + q5)
    z_wrist = d1 + a2 * math.cos(q2) + a3 * math.cos(q2 + q3) + d5 * math.cos(q2 + q3 + q5)

    x_mm = r_wrist * math.cos(q1)
    y_mm = r_wrist * math.sin(q1)
    pitch_deg = math.degrees(q2 + q3 + q5)
    return Pose3D(round(x_mm, 3), round(y_mm, 3), round(z_wrist, 3), round(pitch_deg, 3))


def inverse_kinematics(target: Pose3D, elbow_up: bool = True) -> List[float]:
    """Solve 5-DOF joint angles (deg) for a desired flange position & pitch."""
    d1 = LINK_LENGTHS_MM["d1_base_height"]
    a2 = LINK_LENGTHS_MM["a2_upper_arm"]
    a3 = LINK_LENGTHS_MM["a3_forearm"]
    d5 = LINK_LENGTHS_MM["d5_wrist_flange"]

    q1 = math.atan2(target.y_mm, target.x_mm)
    r_total = math.hypot(target.x_mm, target.y_mm)
    pitch_rad = math.radians(target.pitch_deg)

    r_wc = r_total - d5 * math.sin(pitch_rad)
    z_wc = (target.z_mm - d1) - d5 * math.cos(pitch_rad)
    dist_sq = r_wc * r_wc + z_wc * z_wc
    dist = math.sqrt(dist_sq)
    if dist > (a2 + a3) or dist < abs(a2 - a3):
        raise ValueError(f"Target pose out of reachable workspace (dist={dist:.1f} mm)")

    cos_q3 = max(-1.0, min(1.0, (dist_sq - a2 * a2 - a3 * a3) / (2.0 * a2 * a3)))
    q3 = math.acos(cos_q3) if elbow_up else -math.acos(cos_q3)
    alpha = math.atan2(r_wc, z_wc)
    beta = math.atan2(a3 * math.sin(q3), a2 + a3 * math.cos(q3))
    q2 = alpha - beta
    q5 = pitch_rad - q2 - q3

    return clamp_joints([math.degrees(q1), math.degrees(q2), math.degrees(q3), 0.0, math.degrees(q5)])


def quintic_trajectory(
    start_deg: Sequence[float],
    end_deg: Sequence[float],
    steps: int = 20,
) -> List[List[float]]:
    """Generate minimum-jerk quintic joint-space waypoints between two poses."""
    if steps < 2:
        raise ValueError("steps must be >= 2")
    s = clamp_joints(start_deg)
    e = clamp_joints(end_deg)
    if len(s) != len(e):
        raise ValueError("start and end joint vectors must have identical length")
    waypoints: List[List[float]] = []
    for k in range(steps):
        t = k / (steps - 1)
        poly = 10.0 * t**3 - 15.0 * t**4 + 6.0 * t**5
        waypoints.append([round(s[i] + (e[i] - s[i]) * poly, 3) for i in range(len(s))])
    return waypoints


def format_serial_command(output_deg: float) -> str:
    """Format a DengFOC Arduino_Project.ino serial output-shaft command."""
    return f"OUT_DEG={float(output_deg):.2f}\n"


def get_axis_gear_ratio(axis_id: int, single_stage_distal: bool = False) -> float:
    """Return calibrated gear ratio for axis 1..5 matching FOC.h."""
    if axis_id in (1, 2):
        return 225.0
    if axis_id in (3, 4, 5):
        return 10.0 if single_stage_distal else 150.0
    raise ValueError(f"axis_id must be 1..5, got {axis_id}")


def export_ble_targets_csv(
    path: str | Path,
    joint_angles_deg: Sequence[float],
    gear_ratio: Union[float, Mapping[int, float], None] = None,
) -> Path:
    """Export joint output-shaft angles to motor-shaft radians for BLE multi-joint host.

    If `gear_ratio` is None, uses per-axis `AXIS_GEAR_RATIOS` ({1:225, 2:225, 3:150, 4:150, 5:150}).
    A scalar float or custom `{axis_id: ratio}` dict is also accepted.
    """
    clamped = clamp_joints(joint_angles_deg)[:5]
    ratio_map: Mapping[int, float]
    if gear_ratio is None:
        ratio_map = AXIS_GEAR_RATIOS
    elif isinstance(gear_ratio, (int, float)):
        ratio_map = {idx: float(gear_ratio) for idx in range(1, 6)}
    else:
        ratio_map = gear_ratio

    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["data_type", "angle"])
        writer.writerow(["group_size", "5"])
        for idx, deg in enumerate(clamped, start=1):
            motor_rad = math.radians(deg) * float(ratio_map[idx])
            writer.writerow([idx, f"{motor_rad:.4f}"])
    return out_path
