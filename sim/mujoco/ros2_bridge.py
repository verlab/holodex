#!/usr/bin/env python3
"""Run HoloDex in MuJoCo behind the same ROS 2 interface as the real ESP32-P4 firmware.

Subscribes  /cmd_vel          geometry_msgs/Twist
Publishes   /wheel/ticks      std_msgs/Int32MultiArray  [fl, fr, rl, rr, t_us]  (4096 ticks/rev, like the AS5600)
            /joint_states     sensor_msgs/JointState     fl_wheel_joint ... rr_wheel_joint
            /imu/data_raw     sensor_msgs/Imu            frame imu_link
            /odom/raw         nav_msgs/Odometry          wheel odometry (firmware FK), odom -> base_link
            /odom/ground_truth nav_msgs/Odometry         simulator truth (for evaluation only)
            /clock            rosgraph_msgs/Clock        use_sim_time:=true on the rest of the stack

So holodex_bringup (robot_state_publisher, mecanum_wheel_odometry, EKF, Nav2) can run
unchanged against the simulator:

  python3 sim/mujoco/ros2_bridge.py [--viewer]
  ros2 launch holodex_description display.launch.py use_sim_time:=true
  ros2 run teleop_twist_keyboard teleop_twist_keyboard   # holonomic: Shift+J/L strafe
"""
import argparse, math, os, sys, time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Int32MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from holodex_mujoco import HolodexSim, WHEELS  # noqa: E402

CMD_TIMEOUT = 0.5   # s, same idea as the firmware watchdog


class Bridge(Node):
    def __init__(self, sim: HolodexSim):
        super().__init__("holodex_mujoco")
        self.sim = sim
        self.last_cmd = -1e9
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.p_ticks = self.create_publisher(Int32MultiArray, "wheel/ticks", qos_profile_sensor_data)
        self.p_js = self.create_publisher(JointState, "joint_states", 10)
        self.p_imu = self.create_publisher(Imu, "imu/data_raw", qos_profile_sensor_data)
        self.p_odom = self.create_publisher(Odometry, "odom/raw", 10)
        self.p_gt = self.create_publisher(Odometry, "odom/ground_truth", 10)
        self.p_clock = self.create_publisher(Clock, "clock", 10)

    def on_cmd(self, m: Twist):
        self.sim.set_cmd(m.linear.x, m.linear.y, m.angular.z)
        self.last_cmd = self.sim.time

    def stamp(self):
        t = self.sim.time
        from builtin_interfaces.msg import Time
        return Time(sec=int(t), nanosec=int((t % 1) * 1e9))

    def publish(self):
        st = self.stamp()
        self.p_clock.publish(Clock(clock=st))
        ticks = self.sim.wheel_ticks()
        self.p_ticks.publish(Int32MultiArray(data=[int(x) for x in ticks] + [((int(self.sim.time * 1e6) & 0xFFFFFFFF) ^ 0x80000000) - 0x80000000]))  # t_us wrapped like the firmware
        js = JointState()
        js.header.stamp, js.header.frame_id = st, "base_link"
        js.name = [f"{w}_wheel_joint" for w in WHEELS]
        js.position = [float(x) for x in self.sim.wheel_angles()]
        js.velocity = [float(x) for x in self.sim.wheel_velocities()]
        self.p_js.publish(js)
        q, g, a = self.sim.imu()
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = st, "imu_link"
        imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = map(float, q)
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(float, g)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, a)
        self.p_imu.publish(imu)
        for pub, (x, y, yaw), tw in ((self.p_odom, self.sim.odom, self.sim.forward_kinematics(self.sim.wheel_velocities())),
                                     (self.p_gt, self.sim.pose(), self.sim.body_twist())):
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = st, "odom", "base_link"
            o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(y)
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = float(tw.vx), float(tw.vy), float(tw.wz)
            pub.publish(o)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--rate", type=float, default=50.0, help="publish rate [Hz] (firmware: 50 Hz)")
    a = ap.parse_args()
    rclpy.init()
    sim = HolodexSim()
    node = Bridge(sim)
    viewer = None
    if a.viewer:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(sim.model, sim.data)
    dt, t0 = 1.0 / a.rate, time.time()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            if sim.time - node.last_cmd > CMD_TIMEOUT:
                sim.set_cmd(0, 0, 0)
            sim.step(dt)
            node.publish()
            if viewer is not None:
                viewer.sync()
            lag = sim.time - (time.time() - t0)
            if lag > 0:
                time.sleep(lag)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
