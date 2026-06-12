#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

import math
import ast


class WaypointFollower(Node):

    def __init__(self):
        super().__init__('waypoint_follower')

        # ================= PARAM =================

        self.grid_resolution = 0.5

        self.k_linear = 0.8
        self.k_angular = 2.0

        self.max_linear = 0.3
        self.max_angular = 1.5

        self.goal_tolerance = 0.05

        # Sensor fusion weight
        self.alpha = 0.8

        # ================= PATH =================

        self.path = []
        self.current_target_index = 0

        # ================= ROBOT STATE =================

        self.robot_x = 0.0
        self.robot_y = 0.0

        self.odom_orientation = None
        self.imu_orientation = None

        # ================= EVALUASI =================

        self.start_time = None
        self.end_time = None

        self.prev_x = None
        self.prev_y = None

        self.total_distance = 0.0

        self.prev_angle = None
        self.turn_count = 0

        self.goal_logged = False

        # ================= SUBSCRIBER =================

        self.create_subscription(
            String,
            '/ga_path',
            self.path_callback,
            10
        )

        self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.create_subscription(
            Imu,
            '/imu',
            self.imu_callback,
            10
        )

        # ================= PUBLISHER =================

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # ================= TIMER =================

        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

    # ==================================================
    # CALLBACK
    # ==================================================

    def path_callback(self, msg):

        self.get_logger().info("Path received!")

        raw_path = ast.literal_eval(msg.data)

        self.path = [
            (
                (p[0] + 0.5) * self.grid_resolution,
                (p[1] + 0.5) * self.grid_resolution
            )
            for p in raw_path
        ]

        self.current_target_index = 0

        # reset evaluasi

        self.start_time = self.get_clock().now()

        self.total_distance = 0.0
        self.turn_count = 0

        self.prev_x = None
        self.prev_y = None

        self.prev_angle = None

        self.goal_logged = False

    def odom_callback(self, msg):

        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

        self.odom_orientation = msg.pose.pose.orientation

        # hitung panjang lintasan aktual

        if self.prev_x is not None:

            dx = self.robot_x - self.prev_x
            dy = self.robot_y - self.prev_y

            self.total_distance += math.sqrt(
                dx * dx +
                dy * dy
            )

        self.prev_x = self.robot_x
        self.prev_y = self.robot_y

    def imu_callback(self, msg):

        self.imu_orientation = msg.orientation

    # ==================================================
    # UTIL
    # ==================================================

    def quaternion_to_yaw(self, q):

        siny_cosp = 2.0 * (
            q.w * q.z +
            q.x * q.y
        )

        cosy_cosp = 1.0 - 2.0 * (
            q.y * q.y +
            q.z * q.z
        )

        return math.atan2(
            siny_cosp,
            cosy_cosp
        )

    def normalize_angle(self, angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    # ==================================================
    # SENSOR FUSION
    # ==================================================

    def get_fused_yaw(self):

        if self.imu_orientation is None:
            return 0.0

        yaw_imu = self.quaternion_to_yaw(
            self.imu_orientation
        )

        if self.odom_orientation is None:
            return yaw_imu

        yaw_odom = self.quaternion_to_yaw(
            self.odom_orientation
        )

        diff = self.normalize_angle(
            yaw_imu - yaw_odom
        )

        yaw_fused = yaw_odom + (
            self.alpha * diff
        )

        return self.normalize_angle(
            yaw_fused
        )

    # ==================================================
    # CONTROL LOOP
    # ==================================================

    def control_loop(self):

        if not self.path:
            return

        if self.imu_orientation is None:
            return

        # ================= GOAL =================

        if self.current_target_index >= len(self.path):

            self.stop_robot()

            if not self.goal_logged:

                self.end_time = self.get_clock().now()

                duration = (
                    self.end_time -
                    self.start_time
                ).nanoseconds / 1e9

                self.get_logger().info(
                    "🎯 Goal reached!"
                )

                self.get_logger().info(
                    f"📏 Total Distance: "
                    f"{self.total_distance:.2f} m"
                )

                self.get_logger().info(
                    f"⏱️ Time: "
                    f"{duration:.2f} s"
                )

                self.get_logger().info(
                    f"🔄 Turns: "
                    f"{self.turn_count}"
                )

                if duration > 0:

                    self.get_logger().info(
                        f"⚡ Avg Speed: "
                        f"{self.total_distance/duration:.2f} m/s"
                    )

                self.goal_logged = True

            return

        # ================= TARGET =================

        target = self.path[
            self.current_target_index
        ]

        dx = target[0] - self.robot_x
        dy = target[1] - self.robot_y

        distance = math.sqrt(
            dx * dx +
            dy * dy
        )

        # ================= WAYPOINT REACHED =================

        if distance < self.goal_tolerance:

            self.current_target_index += 1
            return

        # ================= HEADING =================

        target_angle = math.atan2(
            dy,
            dx
        )

        yaw = self.get_fused_yaw()

        angle_error = self.normalize_angle(
            target_angle - yaw
        )

        # ================= TURN COUNT =================

        if self.prev_angle is not None:

            delta_angle = abs(
                self.normalize_angle(
                    angle_error -
                    self.prev_angle
                )
            )

            if delta_angle > 0.5:
                self.turn_count += 1

        self.prev_angle = angle_error

        # ================= CONTROL =================

        twist = Twist()

        twist.angular.z = (
            self.k_angular *
            angle_error
        )

        twist.angular.z = max(
            -self.max_angular,
            min(
                self.max_angular,
                twist.angular.z
            )
        )

        if abs(angle_error) < 0.3:

            twist.linear.x = (
                self.k_linear *
                distance
            )

            twist.linear.x = min(
                self.max_linear,
                twist.linear.x
            )

        else:

            twist.linear.x = 0.0

        self.cmd_pub.publish(twist)

        # ================= DEBUG =================

        yaw_imu = self.quaternion_to_yaw(
            self.imu_orientation
        )

        yaw_odom = 0.0

        if self.odom_orientation is not None:

            yaw_odom = self.quaternion_to_yaw(
                self.odom_orientation
            )

        self.get_logger().info(
            f"Target={target} | "
            f"Dist={distance:.2f} | "
            f"IMU={math.degrees(yaw_imu):.1f}° | "
            f"ODOM={math.degrees(yaw_odom):.1f}° | "
            f"FUSED={math.degrees(yaw):.1f}°"
        )

    # ==================================================
    # STOP
    # ==================================================

    def stop_robot(self):

        twist = Twist()

        twist.linear.x = 0.0
        twist.angular.z = 0.0

        self.cmd_pub.publish(twist)


# ==================================================
# MAIN
# ==================================================

def main(args=None):

    rclpy.init(args=args)

    node = WaypointFollower()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()