"""Tests 2-10: Controllers, Coordinator comms, grippers, lift, transport, collision checks, and safe-stop."""

import math
import os
import signal
import subprocess
import time
import pytest


@pytest.fixture(scope='module')
def dual_arm_system():
    cmd = (
        'source /opt/ros/jazzy/setup.bash && '
        'source ~/dexterarm_project/install/setup.bash && '
        'ros2 launch ~/dexterarm_project/launch/dual_arm_full.launch.py headless:=true use_rviz:=false '
        '> ~/dexterarm_project/results/logs/pytest_dual_full.log 2>&1'
    )
    proc = subprocess.Popen(['bash', '-lc', cmd], preexec_fn=os.setsid)
    try:
        time.sleep(16)
        yield
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except Exception:
            pass
        for pat in ('move_group', 'gz sim', 'parameter_bridge', 'robot_state_publisher', 'controller_watchdog', 'arm_agent', 'coordinator'):
            subprocess.run(['pkill', '-9', '-f', pat], capture_output=True)
        time.sleep(1)


def _run_py(code: str, timeout: int = 90) -> subprocess.CompletedProcess:
    return subprocess.run(
        [
            'bash', '-lc',
            'source /opt/ros/jazzy/setup.bash && source ~/dexterarm_project/install/setup.bash && python3 -',
        ],
        input=code,
        capture_output=True,
        text=True,
        timeout=timeout,
    )


def test_2_3_4_5_controllers_comms_grasp_and_grippers(dual_arm_system):
    code = """
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from dual_arm_interfaces.msg import ArmStatus
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

rclpy.init()
node = Node('test_ctrl_comms')
statuses = {}
node.create_subscription(ArmStatus, '/left_arm/status', lambda m: statuses.__setitem__('left', m), 10)
node.create_subscription(ArmStatus, '/right_arm/status', lambda m: statuses.__setitem__('right', m), 10)

# Test 2 & 3: both controllers active and arm_agents report READY
cli = node.create_client(ListControllers, '/controller_manager/list_controllers')
assert cli.wait_for_service(timeout_sec=10.0)
fut = cli.call_async(ListControllers.Request())
rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
states = {c.name: c.state for c in fut.result().controller}
for c in ('left_arm_controller', 'left_gripper_controller', 'right_arm_controller', 'right_gripper_controller'):
    assert states.get(c) == 'active', f'{c} not active: {states}'

for _ in range(40):
    rclpy.spin_once(node, timeout_sec=0.1)
    if 'left' in statuses and 'right' in statuses and statuses['left'].controller_ready and statuses['right'].controller_ready:
        break
assert statuses['left'].state == 'READY' and statuses['right'].state == 'READY'

# Test 2, 4, 5: independent arm & gripper controller motion
def move(action, joints, pos):
    ac = ActionClient(node, FollowJointTrajectory, action)
    assert ac.wait_for_server(timeout_sec=5.0)
    g = FollowJointTrajectory.Goal()
    g.trajectory.joint_names = joints
    g.trajectory.points = [JointTrajectoryPoint(positions=pos, time_from_start=Duration(sec=1))]
    f = ac.send_goal_async(g)
    rclpy.spin_until_future_complete(node, f, timeout_sec=5.0)
    assert f.result().accepted
    rf = f.result().get_result_async()
    rclpy.spin_until_future_complete(node, rf, timeout_sec=10.0)
    assert rf.result().result.error_code == 0

move('/left_arm_controller/follow_joint_trajectory', ['left_joint_1','left_joint_2','left_joint_3','left_joint_4'], [0.4, 0.2, 0.5, 0.2])
move('/right_arm_controller/follow_joint_trajectory', ['right_joint_1','right_joint_2','right_joint_3','right_joint_4'], [-0.4, 0.2, 0.5, 0.2])
move('/left_gripper_controller/follow_joint_trajectory', ['left_gripper_left_joint','left_gripper_right_joint'], [0.015, 0.015])
move('/right_gripper_controller/follow_joint_trajectory', ['right_gripper_left_joint','right_gripper_right_joint'], [0.015, 0.015])
move('/left_arm_controller/follow_joint_trajectory', ['left_joint_1','left_joint_2','left_joint_3','left_joint_4'], [0.0, 0.0, 0.0, 0.0])
move('/right_arm_controller/follow_joint_trajectory', ['right_joint_1','right_joint_2','right_joint_3','right_joint_4'], [0.0, 0.0, 0.0, 0.0])
print('CTRL_COMMS_GRIP_OK')
node.destroy_node()
rclpy.shutdown()
"""
    res = _run_py(code)
    assert res.returncode == 0, f'{res.stdout}\n{res.stderr}'
    assert 'CTRL_COMMS_GRIP_OK' in res.stdout


def test_9_inter_arm_and_table_collision_checking(dual_arm_system):
    code = """
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import GetStateValidity
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

rclpy.init()
node = Node('test_collision')
sv = node.create_client(GetStateValidity, '/check_state_validity')
pub = node.create_publisher(PlanningScene, '/planning_scene', 10)
assert sv.wait_for_service(timeout_sec=10.0)

table = CollisionObject(id='work_table', operation=CollisionObject.ADD)
table.header.frame_id = 'world'
table.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.40, 1.20, 0.748]))
tp = Pose()
tp.position.x, tp.position.y, tp.position.z, tp.orientation.w = 0.04, 0.0, 0.374, 1.0
table.primitive_poses.append(tp)
ps = PlanningScene(is_diff=True)
ps.world.collision_objects.append(table)
pub.publish(ps)
for _ in range(8):
    rclpy.spin_once(node, timeout_sec=0.05)

joints = [
    'left_joint_1', 'left_joint_2', 'left_joint_3', 'left_joint_4',
    'right_joint_1', 'right_joint_2', 'right_joint_3', 'right_joint_4',
]

def check(pos):
    req = GetStateValidity.Request(group_name='dual_arm')
    req.robot_state.joint_state.name = joints
    req.robot_state.joint_state.position = pos
    f = sv.call_async(req)
    rclpy.spin_until_future_complete(node, f, timeout_sec=5.0)
    return f.result().valid

# Valid opposite-side grasp hover
assert check([2.391, 0.35, 1.80, 0.99, -2.391, 0.35, 1.80, 0.99]) is True
# Inter-arm collision: both arms reach straight into (0, 0, z_mid) colliding with each other
assert check([1.5708, 1.15, 0.4, 0.0, -1.5708, 1.15, 0.4, 0.0]) is False
# Table collision: left arm plunges straight into tabletop
assert check([1.5708, 1.55, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0]) is False
print('COLLISION_OK')
node.destroy_node()
rclpy.shutdown()
"""
    res = _run_py(code)
    assert res.returncode == 0, f'{res.stdout}\n{res.stderr}'
    assert 'COLLISION_OK' in res.stdout


def test_6_7_8_cooperative_lift_transport_and_place(dual_arm_system):
    code = """
import math, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from dual_arm_interfaces.srv import TransportBox

rclpy.init()
node = Node('test_coop_transport')
states = []
max_box_z = [0.0]

node.create_subscription(String, '/dual_arm/state', lambda m: states.append(m.data), 10)
node.create_subscription(PoseStamped, '/shared_box/pose', lambda m: max_box_z.__setitem__(0, max(max_box_z[0], m.pose.position.z)), qos_profile_sensor_data)

cli = node.create_client(TransportBox, '/dual_arm/transport_box')
assert cli.wait_for_service(timeout_sec=10.0)
fut = cli.call_async(TransportBox.Request(target_region='region_a'))
while not fut.done():
    rclpy.spin_once(node, timeout_sec=0.05)

res = fut.result()
print(f'RESULT success={res.success} max_z={max_box_z[0]:.4f} end=({res.final_x:.4f},{res.final_y:.4f},{res.final_z:.4f}) states={states}')
assert res.success is True, res.message
assert max_box_z[0] > 0.84, f'Shared box was not lifted: max_z={max_box_z[0]}'
assert math.hypot(res.final_x - 0.06, res.final_y - 0.0) < 0.04
assert abs(res.final_z - 0.75) < 0.02
for expected in ('TARGET_RECEIVED', 'APPROACHING', 'GRIPPING', 'LIFTING', 'TRANSPORTING', 'PLACING', 'RELEASING', 'COMPLETED'):
    assert expected in states, f'Missing state {expected} in {states}'
node.destroy_node()
rclpy.shutdown()
"""
    res = _run_py(code, timeout=120)
    assert res.returncode == 0, f'{res.stdout}\n{res.stderr}'


def test_10_single_arm_failure_triggers_safe_stop(dual_arm_system):
    # Reset Gazebo so box is back at start_zone, wait for controller recovery
    subprocess.run(
        [
            'bash', '-lc',
            'source /opt/ros/jazzy/setup.bash && '
            'gz service -s /world/dual_arm_world/control --reqtype gz.msgs.WorldControl '
            '--reptype gz.msgs.Boolean --timeout 3000 --req "reset: {all: true}"',
        ],
        check=True,
        capture_output=True,
    )
    time.sleep(9)

    code = """
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
from dual_arm_interfaces.srv import TransportBox

rclpy.init()
node = Node('test_safe_stop')
states = []
node.create_subscription(String, '/dual_arm/state', lambda m: states.append(m.data), 10)

t_cli = node.create_client(TransportBox, '/dual_arm/transport_box')
f_cli = node.create_client(SetBool, '/left_arm/inject_fault')
assert t_cli.wait_for_service(timeout_sec=10.0)
assert f_cli.wait_for_service(timeout_sec=10.0)

# Start transport to region_b, then inject a fault on left_arm after 2.5s
t_fut = t_cli.call_async(TransportBox.Request(target_region='region_b'))
t0 = time.time()
injected = False
while not t_fut.done():
    rclpy.spin_once(node, timeout_sec=0.05)
    if not injected and time.time() - t0 > 2.5:
        ff = f_cli.call_async(SetBool.Request(data=True))
        while not ff.done():
            rclpy.spin_once(node, timeout_sec=0.02)
        injected = True

res = t_fut.result()
print(f'FAULT_TEST success={res.success} msg={res.message} states={states}')
assert res.success is False
assert 'SAFE_STOP' in states

# Clear fault afterwards
ff2 = f_cli.call_async(SetBool.Request(data=False))
rclpy.spin_until_future_complete(node, ff2, timeout_sec=5.0)
node.destroy_node()
rclpy.shutdown()
"""
    res = _run_py(code, timeout=60)
    assert res.returncode == 0, f'{res.stdout}\n{res.stderr}'
