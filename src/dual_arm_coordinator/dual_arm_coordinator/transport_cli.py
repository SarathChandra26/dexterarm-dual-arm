"""CLI client to command /dual_arm/transport_box for region_a, region_b, or region_c."""

import sys
import rclpy
from rclpy.node import Node
from dual_arm_interfaces.srv import TransportBox


def main():
    region = sys.argv[1] if len(sys.argv) > 1 else 'region_a'
    rclpy.init()
    node = Node('dual_arm_transport_cli')
    cli = node.create_client(TransportBox, '/dual_arm/transport_box')
    if not cli.wait_for_service(timeout_sec=10.0):
        print('Service /dual_arm/transport_box unavailable')
        sys.exit(1)

    req = TransportBox.Request(target_region=region)
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=120.0)
    res = fut.result()
    print(
        f'success={res.success}, message="{res.message}", '
        f'final_pose=({res.final_x:.4f}, {res.final_y:.4f}, {res.final_z:.4f})'
    )
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if res.success else 1)


if __name__ == '__main__':
    main()
