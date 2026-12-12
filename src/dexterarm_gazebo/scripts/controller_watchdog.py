#!/usr/bin/env python3
"""Ensure all 5 dual-arm ros2_control controllers stay loaded and active (including after Gazebo reset)."""

import subprocess
import time
import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers

REQUIRED_CONTROLLERS = [
    'joint_state_broadcaster',
    'left_arm_controller',
    'left_gripper_controller',
    'right_arm_controller',
    'right_gripper_controller',
]


class DualControllerWatchdog(Node):
    def __init__(self):
        super().__init__('dual_arm_controller_watchdog')
        self.cli = self.create_client(ListControllers, '/controller_manager/list_controllers')

    def check_and_restore(self) -> None:
        if not self.cli.service_is_ready():
            if not self.cli.wait_for_service(timeout_sec=1.0):
                return
        fut = self.cli.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
        if not fut.done() or fut.result() is None:
            return
        active = {c.name: c.state for c in fut.result().controller}
        missing = [name for name in REQUIRED_CONTROLLERS if active.get(name) != 'active']
        if missing:
            self.get_logger().info(f'Spawning/activating controllers: {missing}')
            subprocess.run(
                [
                    'ros2', 'run', 'controller_manager', 'spawner',
                    *missing,
                    '--controller-manager', '/controller_manager',
                    '--controller-manager-timeout', '15',
                ],
                check=False,
            )


def main():
    rclpy.init()
    node = DualControllerWatchdog()
    try:
        while rclpy.ok():
            node.check_and_restore()
            time.sleep(1.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
