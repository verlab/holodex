#!/usr/bin/env python3
"""Emulate the ESP32-P4 firmware outputs that Gazebo does not produce by itself.

  /joint_states (from Gazebo)  ->  /wheel/ticks  std_msgs/Int32MultiArray [fl, fr, rl, rr, t_us]
                                    4096 ticks/rev (AS5600), same layout as micro_ros_bridge.cpp
                               ->  /odom/raw     nav_msgs/Odometry  firmware forward kinematics
  /odom/ground_truth           ->  TF odom -> base_footprint   (only with publish_ground_truth_tf:=true,
                                    i.e. when the EKF of holodex_bringup is not running)

Wheel geometry comes from parameters (defaults = holodex_description/config/holodex.yaml).
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32MultiArray
from tf2_ros import TransformBroadcaster

ORDER = ("fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint")


class FirmwareEmulator(Node):
    def __init__(self):
        super().__init__("holodex_firmware_emulator")
        self.r = self.declare_parameter("wheel_radius", 0.0625).value
        self.k = self.declare_parameter("lx", 0.192).value + self.declare_parameter("ly", 0.215).value
        self.tpr = self.declare_parameter("ticks_per_rev", 4096).value
        self.gt_tf = self.declare_parameter("publish_ground_truth_tf", True).value
        self.p_ticks = self.create_publisher(Int32MultiArray, "wheel/ticks", qos_profile_sensor_data)
        self.p_odom = self.create_publisher(Odometry, "odom/raw", 10)
        self.tfb = TransformBroadcaster(self) if self.gt_tf else None
        self.create_subscription(JointState, "joint_states", self.on_js, qos_profile_sensor_data)
        self.create_subscription(Odometry, "odom/ground_truth", self.on_gt, 10)
        self.last = None
        self.pose = [0.0, 0.0, 0.0]

    def on_js(self, m: JointState):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n in idx for n in ORDER):
            return
        q = [m.position[idx[n]] for n in ORDER]
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        ticks = [int(math.floor(a / (2 * math.pi) * self.tpr)) for a in q]
        t_us = ((int(t * 1e6) & 0xFFFFFFFF) ^ 0x80000000) - 0x80000000
        self.p_ticks.publish(Int32MultiArray(data=ticks + [t_us]))
        if self.last is not None and t > self.last[0]:
            dt = t - self.last[0]
            w = [(a - b) / dt for a, b in zip(q, self.last[1])]
            fl, fr, rl, rr = w
            vx = self.r / 4 * (fl + fr + rl + rr)
            vy = self.r / 4 * (-fl + fr + rl - rr)
            wz = self.r / (4 * self.k) * (-fl + fr - rl + rr)
            x, y, th = self.pose
            self.pose = [x + (vx * math.cos(th) - vy * math.sin(th)) * dt, y + (vx * math.sin(th) + vy * math.cos(th)) * dt, th + wz * dt]
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, "odom", "base_link"
            o.pose.pose.position.x, o.pose.pose.position.y = self.pose[0], self.pose[1]
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = vx, vy, wz
            self.p_odom.publish(o)
        self.last = (t, q)

    def on_gt(self, m: Odometry):
        if self.tfb is None:
            return
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = m.header.stamp, "odom", "base_footprint"
        p, q = m.pose.pose.position, m.pose.pose.orientation
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = p.x, p.y, p.z
        tf.transform.rotation = q
        self.tfb.sendTransform(tf)


def main():
    rclpy.init()
    rclpy.spin(FirmwareEmulator())


if __name__ == "__main__":
    main()
