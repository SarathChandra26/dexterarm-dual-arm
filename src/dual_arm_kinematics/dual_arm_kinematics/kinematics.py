"""Analytical 4-DOF Forward and Inverse Kinematics for Dual-Arm DexterArm."""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

ARM_PARAMS: Dict[str, float] = {
    'd1': 0.10,
    'd2': 0.06,
    'D12': 0.16,
    'L2': 0.28,
    'L3': 0.24,
    'L4': 0.14,
    'table_z_world': 0.75,
}

ARM_MOUNTS: Dict[str, Tuple[float, float, float]] = {
    'left': (0.0, -0.34, 0.75),
    'right': (0.0, 0.34, 0.75),
}

BOX_GRASP_OFFSET_Y: float = 0.135  # Opposite grasp handles at y_box +/- 0.135 m

REGIONS: Dict[str, Tuple[float, float]] = {
    'start': (-0.22, 0.0),
    'region_a': (0.06, 0.0),
    'region_b': (0.26, -0.10),
    'region_c': (0.26, 0.10),
}

JOINT_LIMITS: List[Tuple[float, float]] = [
    (-math.pi, math.pi),
    (-1.57, 1.57),
    (-2.40, 2.40),
    (-2.40, 2.40),
]


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def within_joint_limits(q: Sequence[float], tol: float = 1e-6) -> bool:
    if len(q) != 4:
        return False
    return all(low - tol <= v <= high + tol for v, (low, high) in zip(q, JOINT_LIMITS))


def world_to_arm_local(arm: str, wx: float, wy: float, wz: float) -> Tuple[float, float, float]:
    mx, my, mz = ARM_MOUNTS[arm]
    return (wx - mx, wy - my, wz - mz)


def forward_kinematics(q: Sequence[float], arm: Optional[str] = None) -> Tuple[float, float, float, float, float]:
    """Compute (x, y, z, pitch, yaw) of tool0 in arm base_link (or world if arm is 'left'/'right')."""
    q1, q2, q3, q4 = [float(v) for v in q]
    d12 = ARM_PARAMS['D12']
    l2 = ARM_PARAMS['L2']
    l3 = ARM_PARAMS['L3']
    l4 = ARM_PARAMS['L4']
    phi = q2 + q3 + q4
    r = l2 * math.sin(q2) + l3 * math.sin(q2 + q3) + l4 * math.sin(phi)
    z = d12 + l2 * math.cos(q2) + l3 * math.cos(q2 + q3) + l4 * math.cos(phi)
    x = r * math.cos(q1)
    y = r * math.sin(q1)
    if arm is not None:
        mx, my, mz = ARM_MOUNTS[arm]
        x += mx
        y += my
        z += mz
    return (x, y, z, wrap_angle(phi), wrap_angle(q1))


def inverse_kinematics(
    x: float,
    y: float,
    z: float,
    pitch: float = math.pi,
    elbow_up: bool = True,
) -> Optional[List[float]]:
    """Solve [q1, q2, q3, q4] in an arm's own base_link frame."""
    d12 = ARM_PARAMS['D12']
    l2 = ARM_PARAMS['L2']
    l3 = ARM_PARAMS['L3']
    l4 = ARM_PARAMS['L4']
    r = math.hypot(x, y)

    candidates = [(0.0, 0.0)] if r < 1e-7 else [(math.atan2(y, x), r), (wrap_angle(math.atan2(y, x) + math.pi), -r)]
    for q1, r_signed in candidates:
        r_w = r_signed - l4 * math.sin(pitch)
        z_w = z - l4 * math.cos(pitch)
        dz = z_w - d12
        d_sq = r_w * r_w + dz * dz
        dist = math.sqrt(d_sq)
        if dist > l2 + l3 + 1e-6 or dist < abs(l2 - l3) - 1e-6:
            continue
        cos_q3 = max(-1.0, min(1.0, (d_sq - l2 * l2 - l3 * l3) / (2.0 * l2 * l3)))
        q3 = math.acos(cos_q3) if elbow_up else -math.acos(cos_q3)
        q2 = math.atan2(r_w, dz) - math.atan2(l3 * math.sin(q3), l2 + l3 * math.cos(q3))
        q4 = wrap_angle(pitch - (q2 + q3))
        q = [q1, q2, q3, q4]
        if within_joint_limits(q):
            return q
    return None


def dual_world_ik(
    box_wx: float,
    box_wy: float,
    grasp_wz: float,
    pitch: float = math.pi,
) -> Tuple[List[float], List[float]]:
    """Compute (q_left, q_right) for gripping opposite sides of shared_box at world pose."""
    lx, ly, lz = world_to_arm_local('left', box_wx, box_wy - BOX_GRASP_OFFSET_Y, grasp_wz)
    rx, ry, rz = world_to_arm_local('right', box_wx, box_wy + BOX_GRASP_OFFSET_Y, grasp_wz)
    q_left = inverse_kinematics(lx, ly, lz, pitch=pitch)
    q_right = inverse_kinematics(rx, ry, rz, pitch=pitch)
    if q_left is None or q_right is None:
        raise ValueError(
            f'Box target ({box_wx}, {box_wy}, {grasp_wz}) unreachable: '
            f'left_ok={q_left is not None}, right_ok={q_right is not None}'
        )
    return q_left, q_right
