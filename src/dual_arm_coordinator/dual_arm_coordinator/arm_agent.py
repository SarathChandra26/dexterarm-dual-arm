"""Per-arm status monitor and fault-reporting agent node."""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from dual_arm_interfaces.msg import ArmStatus


class ArmAgentNode(Node):
    def __init__(self):
        super().__init__('arm_agent')
        self.declare_parameter('arm_name', 'left')
        self.arm_name = str(self.get_parameter('arm_name').value)
        if self.arm_name not in ('left', 'right'):
            raise ValueError(f'arm_name must be left or right, got {self.arm_name}')

        self.arm_ctrl = f'{self.arm_name}_arm_controller'
        self.grip_ctrl = f'{self.arm_name}_gripper_controller'
        self.req_joint = f'{self.arm_name}_joint_1'

        self.controller_ready = False
        self.has_joint_state = False
        self.injected_fault = False

        self.status_pub = self.create_publisher(ArmStatus, f'/{self.arm_name}_arm/status', 10)
        self.list_cli = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.create_subscription(JointState, '/joint_states', self._js_cb, 10)
        self.create_service(SetBool, f'/{self.arm_name}_arm/inject_fault', self._fault_cb)

        self.create_timer(0.1, self._publish_status)
        self.create_timer(0.5, self._poll_controllers)
        self.get_logger().info(f'Started {self.arm_name}_arm_agent monitoring {self.arm_ctrl}')

    def _js_cb(self, msg: JointState) -> None:
        self.has_joint_state = self.req_joint in msg.name

    def _fault_cb(self, req: SetBool.Request, res: SetBool.Response) -> SetBool.Response:
        self.injected_fault = bool(req.data)
        res.success = True
        res.message = f'{self.arm_name}_arm injected_fault={self.injected_fault}'
        self.get_logger().warn(res.message)
        return res

    def _poll_controllers(self) -> None:
        if not self.list_cli.service_is_ready():
            self.controller_ready = False
            return
        fut = self.list_cli.call_async(ListControllers.Request())
        fut.add_done_callback(self._on_controllers)

    def _on_controllers(self, fut) -> None:
        try:
            res = fut.result()
            states = {c.name: c.state for c in res.controller}
            self.controller_ready = (
                states.get(self.arm_ctrl) == 'active'
                and states.get(self.grip_ctrl) == 'active'
            )
        except Exception:
            self.controller_ready = False

    def _publish_status(self) -> None:
        msg = ArmStatus()
        msg.arm_name = self.arm_name
        msg.controller_ready = self.controller_ready and self.has_joint_state
        msg.fault = self.injected_fault or (not msg.controller_ready)
        if self.injected_fault:
            msg.state = 'FAULT'
            msg.detail = 'Injected arm fault'
        elif not msg.controller_ready:
            msg.state = 'OFFLINE'
            msg.detail = 'Controller or joint_states unavailable'
        else:
            msg.state = 'READY'
            msg.detail = 'Nominal'
        self.status_pub.publish(msg)


def main():
    rclpy.init()
    node = ArmAgentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
