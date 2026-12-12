"""Record /sim_camera/image cleanly to MP4."""

import os
import signal
import sys
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class VideoRecorder(Node):
    def __init__(self, out_path: str, stop_flag: str, fps: float = 15.0):
        super().__init__('dual_arm_video_recorder')
        self.out_path = out_path
        self.stop_flag = stop_flag
        self.fps = fps
        self.writer = None
        self.frame_count = 0
        self.stop_requested = False
        self.create_subscription(Image, '/sim_camera/image', self._cb, qos_profile_sensor_data)

    def _cb(self, msg: Image):
        if self.stop_requested or msg.encoding not in ('rgb8', 'bgr8'):
            return
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        if msg.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        if self.writer is None:
            self.writer = cv2.VideoWriter(
                self.out_path, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (msg.width, msg.height)
            )
        self.writer.write(frame)
        self.frame_count += 1

    def close(self):
        if self.writer is not None:
            self.writer.release()
            self.writer = None


def main():
    out_path = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser(
        '~/dexterarm_project/results/videos/dual_arm_demo.mp4'
    )
    stop_flag = sys.argv[2] if len(sys.argv) > 2 else '/tmp/dual_arm_stop_record'
    if os.path.exists(stop_flag):
        os.remove(stop_flag)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    rclpy.init()
    node = VideoRecorder(out_path, stop_flag)

    def _sig(_s, _f):
        node.stop_requested = True

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    try:
        while rclpy.ok() and not node.stop_requested:
            if os.path.exists(stop_flag):
                node.stop_requested = True
                break
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.close()
        print(f'Saved {node.frame_count} frames to {out_path}', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
