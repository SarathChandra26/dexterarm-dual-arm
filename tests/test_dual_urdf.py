"""Test 1: Dual-arm URDF/Xacro model loading, joint limits, inertia, and collisions."""

import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

URDF_XACRO = Path.home() / 'dexterarm_project/src/dexterarm_description/urdf/dexterarm_dual.urdf.xacro'


def _expand() -> ET.Element:
    res = subprocess.run(['xacro', str(URDF_XACRO)], capture_output=True, text=True, check=True)
    return ET.fromstring(res.stdout)


def test_dual_arm_loads_both_arms():
    root = _expand()
    assert root.tag == 'robot'
    assert root.attrib['name'] == 'dexterarm_dual'
    joints = {j.attrib['name']: j for j in root.findall('joint')}
    links = {l.attrib['name']: l for l in root.findall('link')}

    for prefix in ('left_', 'right_'):
        for j in ('joint_1', 'joint_2', 'joint_3', 'joint_4'):
            jname = prefix + j
            assert jname in joints
            assert joints[jname].attrib['type'] == 'revolute'
            lim = joints[jname].find('limit')
            assert lim is not None and float(lim.attrib['lower']) < float(lim.attrib['upper'])
        for g in ('gripper_left_joint', 'gripper_right_joint'):
            assert (prefix + g) in joints
            assert joints[prefix + g].attrib['type'] == 'prismatic'
        for lname in ('base_link', 'shoulder_link', 'upper_arm_link', 'forearm_link', 'wrist_link', 'gripper_base_link', 'gripper_left_finger', 'gripper_right_finger'):
            lk = links[prefix + lname]
            assert lk.find('collision') is not None
            assert float(lk.find('inertial/mass').attrib['value']) > 0.0
        assert (prefix + 'tool0') in links
