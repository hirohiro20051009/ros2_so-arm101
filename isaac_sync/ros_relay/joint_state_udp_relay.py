#!/usr/bin/env python3
"""/joint_states を購読し、受けるたびに UDP で 1 パケット送る（変換はしない）。

パケットは JSON: {"stamp": ヘッダの時刻 [s], "seq": 通し番号, "name": [...], "position": [...]}
ホスト側（Python 3.10、ROS 2 Humble、RMW_IMPLEMENTATION=rmw_cyclonedds_cpp）で動かす。
"""
import argparse
import json
import socket

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState


class JointStateUdpRelay(Node):
    def __init__(self, host: str, port: int, topic: str):
        super().__init__("joint_state_udp_relay")
        self._addr = (host, port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._seq = 0
        # best_effort の購読は、reliable・best_effort のどちらの発行側とも接続できる
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(JointState, topic, self._on_msg, qos)
        self.get_logger().info(f"{topic} -> udp://{host}:{port}")

    def _on_msg(self, msg: JointState) -> None:
        packet = {
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "seq": self._seq,
            "name": list(msg.name),
            "position": list(msg.position),
        }
        self._seq += 1
        try:
            self._sock.sendto(json.dumps(packet).encode("utf-8"), self._addr)
        except OSError as e:  # 受け手がいなくても止めない
            self.get_logger().warn(f"sendto failed: {e}", throttle_duration_sec=5.0)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="127.0.0.1", help="送り先のアドレス（既定 127.0.0.1）")
    ap.add_argument("--port", type=int, default=47101, help="送り先のポート（既定 47101）")
    ap.add_argument("--topic", default="/joint_states")
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = JointStateUdpRelay(args.host, args.port, args.topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
