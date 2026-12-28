#!/usr/bin/env python3
"""Compare the localised pose (map frame) with Gazebo's true pose (/odom).

Valid only in simulation, with a map whose origin is the robot's spawn point.
"""
import math

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time


class DriftMonitor(Node):
    def __init__(self):
        super().__init__('drift_monitor',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.true_path, self.est_path, self.wheel_path = Path(), Path(), Path()
        for path in (self.true_path, self.est_path, self.wheel_path):
            path.header.frame_id = 'map'
        self.true_pub = self.create_publisher(Path, '/path_true', 1)
        self.est_pub = self.create_publisher(Path, '/path_estimated', 1)
        self.wheel_pub = self.create_publisher(Path, '/path_wheel', 1)
        self.wheel = None
        self.create_subscription(Odometry, '/wheel_odom',
                                 lambda m: setattr(self, 'wheel', m), 10)
        self.errors = []
        self.odom = None
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_timer(0.5, self.update)

    def update(self):
        if self.odom is None or self.wheel is None:
            return
        try:
            # same timestamp as the odometry, so motion between messages is not counted as error
            tf = self.buffer.lookup_transform(
                'map', 'base_footprint', Time.from_msg(self.odom.header.stamp))
        except tf2_ros.TransformException:
            return
        true = self.odom.pose.pose.position
        est = tf.transform.translation
        wheel = self.wheel.pose.pose.position
        for path, pub, p in ((self.wheel_path, self.wheel_pub, wheel),
                             (self.true_path, self.true_pub, true),
                             (self.est_path, self.est_pub, est)):
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x, pose.pose.position.y = p.x, p.y
            path.poses.append(pose)
            del path.poses[:-2000]  # ~17 minutes of history
            pub.publish(path)
        self.errors.append(math.hypot(true.x - est.x, true.y - est.y))
        self.get_logger().info(
            f'wheels only {math.hypot(true.x - wheel.x, true.y - wheel.y):.3f} m | '
            f'with LiDAR: now {self.errors[-1]:.3f} m, mean {sum(self.errors) / len(self.errors):.3f} m, '
            f'max {max(self.errors):.3f} m', throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = DriftMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
