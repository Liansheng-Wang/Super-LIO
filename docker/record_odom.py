#!/usr/bin/env python3
"""Record a nav_msgs/Odometry topic to a TUM trajectory file (stamp x y z qx qy qz qw)."""
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry


class Rec(Node):
    def __init__(self, topic, path):
        super().__init__('odom_recorder')
        self.f = open(path, 'w')
        self.n = 0
        qos = QoSProfile(depth=2000, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Odometry, topic, self.cb, qos)

    def cb(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.f.write(f'{t:.9f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.8f} {q.y:.8f} {q.z:.8f} {q.w:.8f}\n')
        self.n += 1
        if self.n % 500 == 0:
            self.f.flush()


def main():
    rclpy.init()
    node = Rec(sys.argv[1], sys.argv[2])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    node.f.close()
    print(f'[record] {node.n} poses -> {sys.argv[2]}', flush=True)


if __name__ == '__main__':
    main()
