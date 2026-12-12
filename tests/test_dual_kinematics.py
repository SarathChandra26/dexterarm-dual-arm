"""Kinematics unit tests for both left and right 4-DOF arms across all target regions."""

import math
import pytest
from dual_arm_kinematics.kinematics import (
    BOX_GRASP_OFFSET_Y,
    REGIONS,
    dual_world_ik,
    forward_kinematics,
    inverse_kinematics,
    within_joint_limits,
)


def test_home_fk_mounts():
    wl = forward_kinematics([0.0, 0.0, 0.0, 0.0], arm='left')
    wr = forward_kinematics([0.0, 0.0, 0.0, 0.0], arm='right')
    assert abs(wl[0]) < 1e-9 and abs(wl[1] + 0.34) < 1e-9 and abs(wl[2] - 1.57) < 1e-9
    assert abs(wr[0]) < 1e-9 and abs(wr[1] - 0.34) < 1e-9 and abs(wr[2] - 1.57) < 1e-9


@pytest.mark.parametrize('region_name', ['start', 'region_a', 'region_b', 'region_c'])
def test_dual_world_ik_all_regions(region_name):
    bx, by = REGIONS[region_name]
    ql, qr = dual_world_ik(bx, by, grasp_wz=0.800)
    assert within_joint_limits(ql) and within_joint_limits(qr)
    wl = forward_kinematics(ql, arm='left')
    wr = forward_kinematics(qr, arm='right')
    assert math.sqrt((wl[0] - bx)**2 + (wl[1] - (by - BOX_GRASP_OFFSET_Y))**2 + (wl[2] - 0.800)**2) < 1e-6
    assert math.sqrt((wr[0] - bx)**2 + (wr[1] - (by + BOX_GRASP_OFFSET_Y))**2 + (wr[2] - 0.800)**2) < 1e-6


def test_unreachable_rejected():
    assert inverse_kinematics(1.2, 0.0, 0.1, pitch=math.pi) is None
