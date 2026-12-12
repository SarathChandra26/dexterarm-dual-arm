"""Central Dual-Arm Coordinator: state machine, MoveIt 2 synchronization, and safety monitor."""

from __future__ import annotations

import math
import re
import subprocess
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import GetMotionPlan, GetStateValidity
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    PlanningScene,
)
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from dual_arm_interfaces.msg import ArmStatus
from dual_arm_interfaces.srv import TransportBox
from dual_arm_kinematics.kinematics import REGIONS, dual_world_ik


LEFT_ARM_JOINTS = ['left_joint_1', 'left_joint_2', 'left_joint_3', 'left_joint_4']
RIGHT_ARM_JOINTS = ['right_joint_1', 'right_joint_2', 'right_joint_3', 'right_joint_4']
LEFT_GRIP_JOINTS = ['left_gripper_left_joint', 'left_gripper_right_joint']
RIGHT_GRIP_JOINTS = ['right_gripper_left_joint', 'right_gripper_right_joint']
DUAL_ARM_JOINTS = LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS

REGION_ALIASES = {
    'a': 'region_a',
    'region_a': 'region_a',
    'b': 'region_b',
    'region_b': 'region_b',
    'c': 'region_c',
    'region_c': 'region_c',
}


def query_gz_box_pose() -> Optional[Pose]:
    """Query shared_box world pose directly from Gazebo as fallback."""
    try:
        out = subprocess.check_output(
            ['gz', 'model', '-m', 'shared_box', '-p'],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=3.0,
        )
        m = re.search(
            r'XYZ.*?\[\s*([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s*\]',
            out,
            re.DOTALL,
        )
        if not m:
            return None
        p = Pose()
        p.position.x = float(m.group(1))
        p.position.y = float(m.group(2))
        p.position.z = float(m.group(3))
        p.orientation.w = 1.0
        return p
    except Exception:
        return None


class DualArmCoordinator(Node):
    def __init__(self):
        super().__init__('dual_arm_coordinator')
        self.cb_group = ReentrantCallbackGroup()

        self.state = 'IDLE'
        self._busy_lock = threading.Lock()
        self._abort_requested = False
        self._active_goal_handles = []
        self._goal_lock = threading.Lock()

        self.arm_status: Dict[str, Optional[ArmStatus]] = {'left': None, 'right': None}
        self.joint_positions: Dict[str, float] = {}
        self.box_pose: Optional[Pose] = None
        self._last_box_time = 0.0

        self.state_pub = self.create_publisher(String, '/dual_arm/state', 10)
        self.scene_pub = self.create_publisher(PlanningScene, '/planning_scene', 10)

        self.move_client = ActionClient(self, MoveGroup, '/move_action', callback_group=self.cb_group)
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path', callback_group=self.cb_group)
        self.sv_client = self.create_client(GetStateValidity, '/check_state_validity', callback_group=self.cb_group)
        self.left_arm_traj = ActionClient(
            self, FollowJointTrajectory, '/left_arm_controller/follow_joint_trajectory', callback_group=self.cb_group
        )
        self.right_arm_traj = ActionClient(
            self, FollowJointTrajectory, '/right_arm_controller/follow_joint_trajectory', callback_group=self.cb_group
        )
        self.left_grip_traj = ActionClient(
            self, FollowJointTrajectory, '/left_gripper_controller/follow_joint_trajectory', callback_group=self.cb_group
        )
        self.right_grip_traj = ActionClient(
            self, FollowJointTrajectory, '/right_gripper_controller/follow_joint_trajectory', callback_group=self.cb_group
        )

        self.create_subscription(
            ArmStatus, '/left_arm/status', lambda m: self._status_cb('left', m), 10, callback_group=self.cb_group
        )
        self.create_subscription(
            ArmStatus, '/right_arm/status', lambda m: self._status_cb('right', m), 10, callback_group=self.cb_group
        )
        self.create_subscription(
            JointState, '/joint_states', self._js_cb, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            PoseStamped, '/shared_box/pose', self._box_cb, qos_profile_sensor_data, callback_group=self.cb_group
        )

        self.srv = self.create_service(
            TransportBox, '/dual_arm/transport_box', self._transport_srv_cb, callback_group=self.cb_group
        )
        self.create_timer(0.1, self._safety_timer, callback_group=self.cb_group)
        self._set_state('IDLE')
        self.get_logger().info('DualArmCoordinator ready on /dual_arm/transport_box')

    def _set_state(self, new_state: str) -> None:
        self.state = new_state
        self.state_pub.publish(String(data=new_state))
        self.get_logger().info(f'[STATE] -> {new_state}')

    def _status_cb(self, arm: str, msg: ArmStatus) -> None:
        self.arm_status[arm] = msg

    def _js_cb(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            self.joint_positions[name] = float(pos)

    def _box_cb(self, msg: PoseStamped) -> None:
        self.box_pose = msg.pose
        self._last_box_time = time.time()

    def _both_arms_healthy(self) -> Tuple[bool, str]:
        for arm in ('left', 'right'):
            st = self.arm_status[arm]
            if st is None:
                return False, f'{arm}_arm status not received'
            if st.fault or not st.controller_ready:
                return False, f'{arm}_arm unhealthy ({st.state}: {st.detail})'
        return True, 'OK'

    def _safety_timer(self) -> None:
        active_states = {
            'TARGET_RECEIVED', 'APPROACHING', 'GRIPPING',
            'LIFTING', 'TRANSPORTING', 'PLACING', 'RELEASING',
        }
        if self.state not in active_states:
            return
        ok, reason = self._both_arms_healthy()
        if not ok and not self._abort_requested:
            self.get_logger().error(f'SAFETY STOP triggered during {self.state}: {reason}')
            self._abort_requested = True
            self._emergency_stop_both_arms()

    def _emergency_stop_both_arms(self) -> None:
        """Cancel active MoveIt goals and command both arms to hold current joint angles."""
        with self._goal_lock:
            handles = list(self._active_goal_handles)
        for gh in handles:
            try:
                gh.cancel_goal_async()
            except Exception:
                pass

        for cli, joints in ((self.left_arm_traj, LEFT_ARM_JOINTS), (self.right_arm_traj, RIGHT_ARM_JOINTS)):
            if not cli.server_is_ready():
                continue
            cur = [self.joint_positions.get(j, 0.0) for j in joints]
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = joints
            goal.trajectory.points = [
                JointTrajectoryPoint(positions=cur, time_from_start=Duration(sec=0, nanosec=150_000_000))
            ]
            try:
                cli.send_goal_async(goal)
            except Exception:
                pass

    def _get_box_pose(self) -> Pose:
        if self.box_pose is not None and (time.time() - self._last_box_time) < 1.0:
            return self.box_pose
        gz_p = query_gz_box_pose()
        if gz_p is not None:
            self.box_pose = gz_p
            return gz_p
        if self.box_pose is not None:
            return self.box_pose
        raise RuntimeError('Unable to read shared_box pose')

    def _publish_world_collisions(self, include_box: bool, box_pose: Optional[Pose] = None) -> None:
        scene = PlanningScene()
        scene.is_diff = True

        table = CollisionObject()
        table.header.frame_id = 'world'
        table.id = 'work_table'
        table.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.40, 1.20, 0.748]))
        tp = Pose()
        tp.position.x, tp.position.y, tp.position.z, tp.orientation.w = 0.04, 0.0, 0.374, 1.0
        table.primitive_poses.append(tp)
        table.operation = CollisionObject.ADD
        scene.world.collision_objects.append(table)

        box_obj = CollisionObject()
        box_obj.header.frame_id = 'world'
        box_obj.id = 'shared_box_obstacle'
        if include_box and box_pose is not None:
            box_obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.13, 0.16, 0.08]))
            bp = Pose()
            bp.position.x = box_pose.position.x
            bp.position.y = box_pose.position.y
            bp.position.z = box_pose.position.z + 0.040
            bp.orientation.w = 1.0
            box_obj.primitive_poses.append(bp)
            box_obj.operation = CollisionObject.ADD
        else:
            box_obj.operation = CollisionObject.REMOVE
        scene.world.collision_objects.append(box_obj)

        self.scene_pub.publish(scene)
        time.sleep(0.3)

    def _attach_box(self, attach: bool) -> None:
        aco = AttachedCollisionObject()
        aco.link_name = 'left_tool0'
        aco.touch_links = [
            'left_gripper_left_finger', 'left_gripper_right_finger', 'left_gripper_base_link',
            'right_gripper_left_finger', 'right_gripper_right_finger', 'right_gripper_base_link',
        ]
        aco.object.header.frame_id = 'left_tool0'
        aco.object.id = 'carried_box'
        if attach:
            aco.object.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.125, 0.155, 0.075]))
            p = Pose()
            p.position.y = -0.135
            p.position.z = 0.015
            p.orientation.w = 1.0
            aco.object.primitive_poses.append(p)
            aco.object.operation = CollisionObject.ADD
        else:
            aco.object.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(aco)
        self.scene_pub.publish(scene)
        time.sleep(0.25)

    def _build_move_goal(
        self,
        group_name: str,
        joint_names: Sequence[str],
        positions: Sequence[float],
        tolerance: float = 0.004,
        vel_scale: float = 0.55,
        acc_scale: float = 0.55,
    ) -> MoveGroup.Goal:
        goal = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = group_name
        req.num_planning_attempts = 5
        req.allowed_planning_time = 4.0
        req.max_velocity_scaling_factor = vel_scale
        req.max_acceleration_scaling_factor = acc_scale
        c = Constraints()
        for name, pos in zip(joint_names, positions):
            c.joint_constraints.append(
                JointConstraint(
                    joint_name=name,
                    position=float(pos),
                    tolerance_above=tolerance,
                    tolerance_below=tolerance,
                    weight=1.0,
                )
            )
        req.goal_constraints.append(c)
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2
        return goal

    def _execute_move_goals(self, goals: List[Tuple[str, Sequence[str], Sequence[float], float, float]]) -> bool:
        """Send one or more MoveGroup goals concurrently and wait until all finish (or fault aborts)."""
        if self._abort_requested:
            return False

        send_futs = []
        for group_name, jnames, pos, tol, vel in goals:
            mg = self._build_move_goal(group_name, jnames, pos, tolerance=tol, vel_scale=vel, acc_scale=vel)
            send_futs.append((group_name, self.move_client.send_goal_async(mg)))

        goal_handles = []
        res_futs = []
        for group_name, sf in send_futs:
            deadline = time.time() + 10.0
            while not sf.done() and time.time() < deadline:
                if self._abort_requested:
                    return False
                time.sleep(0.02)
            if not sf.done():
                return False
            gh = sf.result()
            if not gh.accepted:
                self.get_logger().error(f'MoveIt rejected goal for {group_name}')
                return False
            goal_handles.append(gh)
            res_futs.append((group_name, gh.get_result_async()))

        with self._goal_lock:
            self._active_goal_handles.extend(goal_handles)

        try:
            deadline = time.time() + 30.0
            while any(not rf.done() for _, rf in res_futs):
                if self._abort_requested or time.time() > deadline:
                    return False
                time.sleep(0.03)
            for group_name, rf in res_futs:
                code = rf.result().result.error_code.val
                if code != 1:
                    self.get_logger().error(f'MoveIt failed for {group_name} with error_code={code}')
                    return False
            return True
        finally:
            with self._goal_lock:
                for gh in goal_handles:
                    if gh in self._active_goal_handles:
                        self._active_goal_handles.remove(gh)

    def _plan_arm_path(self, group_name: str, joint_names: Sequence[str], positions: Sequence[float], vel: float) -> Optional[object]:
        if not self.plan_client.wait_for_service(timeout_sec=5.0):
            return None
        req = GetMotionPlan.Request()
        req.motion_plan_request = self._build_move_goal(
            group_name, joint_names, positions, tolerance=0.003, vel_scale=vel, acc_scale=vel
        ).request
        fut = self.plan_client.call_async(req)
        deadline = time.time() + 10.0
        while not fut.done() and time.time() < deadline:
            if self._abort_requested:
                return None
            time.sleep(0.02)
        if not fut.done():
            return None
        res = fut.result().motion_plan_response
        if res.error_code.val != 1:
            self.get_logger().error(f'MoveIt plan failed for {group_name}: {res.error_code.val}')
            return None
        return res.trajectory.joint_trajectory

    def _exec_joint_trajectories(self, pairs: List[Tuple[ActionClient, object]]) -> bool:
        if self._abort_requested:
            return False
        send_futs = []
        for cli, traj in pairs:
            if not cli.wait_for_server(timeout_sec=5.0):
                return False
            g = FollowJointTrajectory.Goal()
            g.trajectory = traj
            send_futs.append(cli.send_goal_async(g))

        handles = []
        res_futs = []
        for sf in send_futs:
            deadline = time.time() + 10.0
            while not sf.done() and time.time() < deadline:
                if self._abort_requested:
                    return False
                time.sleep(0.02)
            if not sf.done() or not sf.result().accepted:
                return False
            gh = sf.result()
            handles.append(gh)
            res_futs.append(gh.get_result_async())

        with self._goal_lock:
            self._active_goal_handles.extend(handles)
        try:
            deadline = time.time() + 30.0
            while any(not rf.done() for rf in res_futs):
                if self._abort_requested or time.time() > deadline:
                    return False
                time.sleep(0.03)
            return all(rf.result().result.error_code == 0 for rf in res_futs)
        finally:
            with self._goal_lock:
                for gh in handles:
                    if gh in self._active_goal_handles:
                        self._active_goal_handles.remove(gh)

    def _set_grippers(self, gap: float) -> bool:
        return self._execute_move_goals([
            ('dual_gripper', LEFT_GRIP_JOINTS + RIGHT_GRIP_JOINTS, [gap, gap, gap, gap], 0.003, 0.75),
        ])

    def _move_independent_arms(self, q_left: Sequence[float], q_right: Sequence[float], vel: float = 0.55) -> bool:
        traj_l = self._plan_arm_path('left_arm', LEFT_ARM_JOINTS, q_left, vel)
        traj_r = self._plan_arm_path('right_arm', RIGHT_ARM_JOINTS, q_right, vel)
        if traj_l is None or traj_r is None:
            return False
        return self._exec_joint_trajectories([(self.left_arm_traj, traj_l), (self.right_arm_traj, traj_r)])

    def _check_dual_state_valid(self, q_left: Sequence[float], q_right: Sequence[float]) -> bool:
        if not self.sv_client.wait_for_service(timeout_sec=3.0):
            return False
        req = GetStateValidity.Request(group_name='dual_arm')
        req.robot_state.joint_state.name = DUAL_ARM_JOINTS
        req.robot_state.joint_state.position = list(q_left) + list(q_right)
        fut = self.sv_client.call_async(req)
        deadline = time.time() + 3.0
        while not fut.done() and time.time() < deadline:
            time.sleep(0.01)
        return bool(fut.done() and fut.result().valid)

    def _move_dual_cartesian(
        self,
        start_xyz: Tuple[float, float, float],
        end_xyz: Tuple[float, float, float],
        duration_sec: float = 2.5,
        steps: int = 8,
    ) -> bool:
        """Execute a MoveIt-validated, time-synchronized Cartesian path for both arms."""
        traj_l = JointTrajectory(joint_names=LEFT_ARM_JOINTS)
        traj_r = JointTrajectory(joint_names=RIGHT_ARM_JOINTS)
        sx, sy, sz = start_xyz
        ex, ey, ez = end_xyz
        for i in range(1, steps + 1):
            alpha = i / float(steps)
            wx = sx + alpha * (ex - sx)
            wy = sy + alpha * (ey - sy)
            wz = sz + alpha * (ez - sz)
            ql, qr = dual_world_ik(wx, wy, grasp_wz=wz)
            if not self._check_dual_state_valid(ql, qr):
                self.get_logger().error(f'Collision/invalid dual_arm state at ({wx:.3f}, {wy:.3f}, {wz:.3f})')
                return False
            t = duration_sec * alpha
            sec = int(t)
            nsec = int((t - sec) * 1e9)
            traj_l.points.append(JointTrajectoryPoint(positions=ql, time_from_start=Duration(sec=sec, nanosec=nsec)))
            traj_r.points.append(JointTrajectoryPoint(positions=qr, time_from_start=Duration(sec=sec, nanosec=nsec)))
        return self._exec_joint_trajectories([(self.left_arm_traj, traj_l), (self.right_arm_traj, traj_r)])

    def _transport_srv_cb(self, req: TransportBox.Request, res: TransportBox.Response) -> TransportBox.Response:
        region_key = REGION_ALIASES.get(req.target_region.strip().lower())
        if region_key is None or region_key not in REGIONS:
            res.success = False
            res.message = f'Unknown region "{req.target_region}". Use region_a, region_b, or region_c.'
            return res

        if not self._busy_lock.acquire(blocking=False):
            res.success = False
            res.message = f'Coordinator busy in state {self.state}'
            return res

        self._abort_requested = False
        try:
            deadline = time.time() + 12.0
            ok, reason = self._both_arms_healthy()
            while not ok and time.time() < deadline:
                time.sleep(0.25)
                ok, reason = self._both_arms_healthy()
            if not ok:
                self._set_state('SAFE_STOP')
                res.success = False
                res.message = f'Pre-check failed: {reason}'
                return res

            if not self.move_client.wait_for_server(timeout_sec=10.0):
                res.success = False
                res.message = 'MoveIt /move_action server unavailable'
                return res

            self._set_state('TARGET_RECEIVED')
            tx, ty = REGIONS[region_key]
            box_start = self._get_box_pose()
            sx, sy = float(box_start.position.x), float(box_start.position.y)
            self.get_logger().info(f'Transporting box from ({sx:.3f}, {sy:.3f}) -> {region_key} ({tx:.3f}, {ty:.3f})')

            self._set_state('APPROACHING')
            self._publish_world_collisions(include_box=True, box_pose=box_start)
            assert self._set_grippers(0.030), 'Failed opening grippers'

            ql_pre, qr_pre = dual_world_ik(sx, sy, grasp_wz=0.900)
            assert self._move_independent_arms(ql_pre, qr_pre, vel=0.60), 'Failed pre-grasp approach'

            self._publish_world_collisions(include_box=False)
            ql_grasp, qr_grasp = dual_world_ik(sx, sy, grasp_wz=0.800)
            assert self._move_independent_arms(ql_grasp, qr_grasp, vel=0.45), 'Failed descend to grasp'

            self._set_state('GRIPPING')
            assert self._set_grippers(0.012), 'Failed closing grippers'
            time.sleep(0.35)
            self._attach_box(True)

            self._set_state('LIFTING')
            assert self._move_dual_cartesian((sx, sy, 0.800), (sx, sy, 0.920), duration_sec=2.0, steps=6), 'Failed synchronized lift'
            time.sleep(0.25)

            self._set_state('TRANSPORTING')
            assert self._move_dual_cartesian((sx, sy, 0.920), (tx, ty, 0.920), duration_sec=3.0, steps=10), 'Failed synchronized transport'

            self._set_state('PLACING')
            assert self._move_dual_cartesian((tx, ty, 0.920), (tx, ty, 0.804), duration_sec=2.0, steps=6), 'Failed synchronized placement'
            time.sleep(0.25)

            self._set_state('RELEASING')
            self._attach_box(False)
            assert self._set_grippers(0.030), 'Failed releasing grippers'
            time.sleep(0.30)

            ql_place_hi, qr_place_hi = dual_world_ik(tx, ty, grasp_wz=0.920)
            assert self._move_independent_arms(ql_place_hi, qr_place_hi, vel=0.50), 'Failed post-place retreat'
            assert self._move_independent_arms([0.0]*4, [0.0]*4, vel=0.60), 'Failed return home'
            time.sleep(0.30)

            final_pose = self._get_box_pose()
            self._set_state('COMPLETED')
            res.success = True
            res.message = f'Delivered box to {region_key}'
            res.final_x = float(final_pose.position.x)
            res.final_y = float(final_pose.position.y)
            res.final_z = float(final_pose.position.z)
            self._set_state('IDLE')
            return res

        except Exception as exc:
            self.get_logger().error(f'Coordination failed: {exc}')
            self._emergency_stop_both_arms()
            self._set_state('SAFE_STOP')
            res.success = False
            res.message = str(exc)
            return res
        finally:
            self._busy_lock.release()


def main():
    rclpy.init()
    node = DualArmCoordinator()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
