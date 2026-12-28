#!/usr/bin/env python3
"""Wheel odometry for the 3-wheel (120 degree) holonomic base, plus the LiDAR-corrected pose.

Subscribes  /wheel_states    JointState, wheel speeds in rad/s [left, right, back]
Publishes   /wheel_odom      Odometry from the wheels only (drifts), and TF odom -> base_footprint
            /localized_odom  pose in the map frame: AMCL/SLAM LiDAR correction + wheel odometry

With simulate_encoders=true (Gazebo, whose wheels do not turn) /wheel_states is generated
from the true motion on /odom. On real hardware set it false and publish encoder speeds.
"""
import math
import random
import sys

import rclpy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState

ANGLES = [math.radians(a) for a in (60, -60, 180)]  # left, right, back
WHEELS = ['rim_left_joint', 'rim_right_joint', 'rim_back_joint']


def body_to_wheels(vx, vy, w, base_radius, wheel_radius):
    return [(-math.sin(a) * vx + math.cos(a) * vy + base_radius * w) / wheel_radius for a in ANGLES]


def wheels_to_body(speeds, base_radius, wheel_radius):
    u = [s * wheel_radius for s in speeds]
    vx = 2 / 3 * sum(-math.sin(a) * ui for a, ui in zip(ANGLES, u))
    vy = 2 / 3 * sum(math.cos(a) * ui for a, ui in zip(ANGLES, u))
    return vx, vy, sum(u) / (3 * base_radius)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        param = lambda name, default: self.declare_parameter(name, default).value
        # calibration knobs
        self.base_radius = param('base_radius', 0.288)    # centre to wheel, m
        self.wheel_radius = param('wheel_radius', 0.064)  # m
        # simulated encoder imperfections
        self.scale = param('wheel_scale_error', [1.02, 0.98, 1.01])
        self.noise = param('wheel_noise', 0.02)           # std dev, fraction of speed

        self.x = self.y = self.yaw = 0.0
        self.last_stamp = self.last_truth = None
        self.tf = tf2_ros.TransformBroadcaster(self)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.odom_pub = self.create_publisher(Odometry, '/wheel_odom', 10)
        self.localized_pub = self.create_publisher(Odometry, '/localized_odom', 10)
        self.create_subscription(JointState, '/wheel_states', self.integrate, 50)
        if param('simulate_encoders', True):
            self.wheel_pub = self.create_publisher(JointState, '/wheel_states', 50)
            self.create_subscription(Odometry, '/odom', self.simulate, 50)
        self.create_timer(0.05, self.publish_localized)

    def simulate(self, msg):
        now = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        p = msg.pose.pose.position
        truth = (now, p.x, p.y, yaw_of(msg.pose.pose.orientation))
        last, self.last_truth = self.last_truth, truth
        if last is None or not 0 < now - last[0] < 1:
            return
        dt, dx, dy, dyaw = now - last[0], p.x - last[1], p.y - last[2], wrap(truth[3] - last[3])
        heading = last[3] + dyaw / 2
        vx = (math.cos(heading) * dx + math.sin(heading) * dy) / dt
        vy = (-math.sin(heading) * dx + math.cos(heading) * dy) / dt
        speeds = body_to_wheels(vx, vy, dyaw / dt, self.base_radius, self.wheel_radius)
        out = JointState(name=WHEELS)
        out.header.stamp = msg.header.stamp
        out.velocity = [s * k * (1 + random.gauss(0, self.noise))
                        for s, k in zip(speeds, self.scale)]
        self.wheel_pub.publish(out)

    def integrate(self, msg):
        now = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        last, self.last_stamp = self.last_stamp, now
        if last is None or not 0 < now - last < 1:
            return
        dt = now - last
        vx, vy, w = wheels_to_body(msg.velocity, self.base_radius, self.wheel_radius)
        heading = self.yaw + w * dt / 2
        self.x += (math.cos(heading) * vx - math.sin(heading) * vy) * dt
        self.y += (math.sin(heading) * vx + math.cos(heading) * vy) * dt
        self.yaw = wrap(self.yaw + w * dt)

        odom = self.odometry('odom', msg.header.stamp, self.x, self.y, self.yaw)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = vx, vy
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header = odom.header
        t.child_frame_id = odom.child_frame_id
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(t)

    def publish_localized(self):
        try:
            t = self.buffer.lookup_transform('map', 'base_footprint', Time())
        except tf2_ros.TransformException:
            return  # neither localisation nor mapping is running
        p = t.transform.translation
        self.localized_pub.publish(self.odometry(
            'map', t.header.stamp, p.x, p.y, yaw_of(t.transform.rotation)))

    @staticmethod
    def odometry(frame, stamp, x, y, yaw):
        msg = Odometry()
        msg.header.frame_id, msg.header.stamp = frame, stamp
        msg.child_frame_id = 'base_footprint'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return msg


def check():
    for v in [(1, 0, 0), (0, 1, 0), (0, 0, 1), (0.3, -0.2, 0.5)]:
        back = wheels_to_body(body_to_wheels(*v, 0.288, 0.064), 0.288, 0.064)
        assert all(abs(a - b) < 1e-9 for a, b in zip(v, back)), (v, back)
    print('kinematics ok')


def main():
    if '--check' in sys.argv:
        return check()
    rclpy.init()
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
