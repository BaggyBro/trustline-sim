#!/usr/bin/env python3
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def quaternion_to_euler(x, y, z, w):
    # Roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    # Yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


class RoverMotionTester(Node):
    def __init__(self):
        super().__init__('rover_motion_tester')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.latest_odom = None
        self.pose_history = []
        self.get_logger().info("Rover Motion Tester initialized. Waiting for /odom...")

    def odom_callback(self, msg: Odometry):
        self.latest_odom = msg
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        roll, pitch, yaw = quaternion_to_euler(ori.x, ori.y, ori.z, ori.w)
        self.pose_history.append((time.time(), pos.x, pos.y, pos.z, roll, pitch, yaw))

    def publish_cmd(self, linear_x, angular_z=0.0):
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self.cmd_pub.publish(twist)

    def run_stage(self, name, linear_x, duration_sec):
        self.get_logger().info(f"=== Stage: {name} (linear.x = {linear_x} m/s, duration = {duration_sec}s) ===")
        start_time = time.time()
        while (time.time() - start_time) < duration_sec:
            self.publish_cmd(linear_x)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

        if self.latest_odom:
            pos = self.latest_odom.pose.pose.position
            ori = self.latest_odom.pose.pose.orientation
            r, p, y = quaternion_to_euler(ori.x, ori.y, ori.z, ori.w)
            self.get_logger().info(
                f"[{name} END] Pose: x={pos.x:.3f}m, y={pos.y:.3f}m, z={pos.z:.3f}m | "
                f"RPY: ({math.degrees(r):.1f}°, {math.degrees(p):.1f}°, {math.degrees(y):.1f}°)"
            )


def main():
    rclpy.init()
    tester = RoverMotionTester()

    # Wait for first odometry message
    timeout = 10.0
    start = time.time()
    while tester.latest_odom is None and (time.time() - start) < timeout:
        rclpy.spin_once(tester, timeout_sec=0.1)

    if tester.latest_odom is None:
        tester.get_logger().error("Did not receive /odom messages within timeout!")
        tester.destroy_node()
        rclpy.shutdown()
        return

    init_pos = tester.latest_odom.pose.pose.position
    tester.get_logger().info(f"Initial Pose: x={init_pos.x:.3f}m, y={init_pos.y:.3f}m, z={init_pos.z:.3f}m")

    # 1. Stop / Rest check
    tester.run_stage("1. INITIAL STOP / REST", 0.0, 2.0)

    # 2. Move Forward
    tester.run_stage("2. MOVE FORWARD", 0.15, 3.0)

    # Pause
    tester.run_stage("PAUSE", 0.0, 1.0)

    # 3. Move Backward
    tester.run_stage("3. MOVE BACKWARD", -0.15, 3.0)

    # Pause
    tester.run_stage("PAUSE", 0.0, 1.0)

    # 4. Multi-Meter Traversal Forward
    tester.run_stage("4. MULTI-METER RUN FORWARD", 0.20, 12.0)

    # Final Stop
    tester.run_stage("FINAL STOP", 0.0, 2.0)

    # Summary Analysis
    if tester.pose_history:
        xs = [p[1] for p in tester.pose_history]
        ys = [p[2] for p in tester.pose_history]
        zs = [p[3] for p in tester.pose_history]
        pitches = [math.degrees(p[5]) for p in tester.pose_history]
        rolls = [math.degrees(p[4]) for p in tester.pose_history]

        tester.get_logger().info("==========================================")
        tester.get_logger().info("TEST SUMMARY & VERIFICATION RESULTS")
        tester.get_logger().info(f"X Traversal Range: {min(xs):.3f} m to {max(xs):.3f} m (Total Travel: {max(xs) - min(xs):.3f} m)")
        tester.get_logger().info(f"Y Lateral Deviation: min={min(ys):.3f} m, max={max(ys):.3f} m (max lateral error: {max(abs(min(ys)), abs(max(ys))):.3f} m)")
        tester.get_logger().info(f"Z Vertical Range: min={min(zs):.3f} m, max={max(zs):.3f} m")
        tester.get_logger().info(f"Max Absolute Roll: {max(abs(r) for r in rolls):.1f}°")
        tester.get_logger().info(f"Max Absolute Pitch: {max(abs(p) for p in pitches):.1f}°")
        tester.get_logger().info("==========================================")

    tester.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
