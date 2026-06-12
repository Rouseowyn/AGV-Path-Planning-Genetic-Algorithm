#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

import math
import csv
from datetime import datetime


class TrajectoryLogger(Node):

    def __init__(self):

        super().__init__('trajectory_logger')

        # ==========================================
        # PARAMETER SENSOR FUSION
        # ==========================================

        self.alpha = 0.8

        # ==========================================
        # DATA ODOM
        # ==========================================

        self.x_odom = 0.0
        self.y_odom = 0.0

        self.yaw_odom = 0.0
        self.yaw_imu = 0.0
        self.yaw_fusion = 0.0

        self.odom_orientation = None
        self.imu_orientation = None

        self.data = []

        # ==========================================
        # SUBSCRIBER
        # ==========================================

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

        # ==========================================
        # TIMER
        # ==========================================

        self.timer = self.create_timer(
            0.1,
            self.log_data
        )

        # ==========================================
        # FILE CSV
        # ==========================================

        timestamp = datetime.now().strftime(
            "Skema1_%Y%m%d_%H%M%S"
        )

        self.filename = (
            f"/home/nayaah/agv_ws/"
            f"trajectory_{timestamp}.csv"
        )

        self.get_logger().info(
            "Trajectory Logger Started"
        )

    # ==========================================
    # UTIL
    # ==========================================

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

    # ==========================================
    # SENSOR FUSION
    # ==========================================

    def compute_fusion(self):

        if self.imu_orientation is None:
            return

        self.yaw_imu = self.quaternion_to_yaw(
            self.imu_orientation
        )

        if self.odom_orientation is None:

            self.yaw_fusion = self.yaw_imu
            return

        self.yaw_odom = self.quaternion_to_yaw(
            self.odom_orientation
        )

        diff = self.normalize_angle(
            self.yaw_imu -
            self.yaw_odom
        )

        self.yaw_fusion = self.normalize_angle(
            self.yaw_odom +
            self.alpha * diff
        )

    # ==========================================
    # CALLBACK
    # ==========================================

    def odom_callback(self, msg):

        self.x_odom = (
            msg.pose.pose.position.x
        )

        self.y_odom = (
            msg.pose.pose.position.y
        )

        self.odom_orientation = (
            msg.pose.pose.orientation
        )

        self.compute_fusion()

    def imu_callback(self, msg):

        self.imu_orientation = (
            msg.orientation
        )

        self.compute_fusion()

    # ==========================================
    # LOG DATA
    # ==========================================

    def log_data(self):

        t = (
            self.get_clock()
            .now()
            .nanoseconds / 1e9
        )

        self.data.append([
            t,

            self.x_odom,
            self.y_odom,

            self.yaw_odom,
            self.yaw_imu,
            self.yaw_fusion,

            math.degrees(self.yaw_odom),
            math.degrees(self.yaw_imu),
            math.degrees(self.yaw_fusion)
        ])

    # ==========================================
    # SAVE CSV
    # ==========================================

    def save_to_csv(self):

        with open(
            self.filename,
            'w',
            newline=''
        ) as f:

            writer = csv.writer(f)

            writer.writerow([
                'time',

                'x_odom',
                'y_odom',

                'yaw_odom_rad',
                'yaw_imu_rad',
                'yaw_fusion_rad',

                'yaw_odom_deg',
                'yaw_imu_deg',
                'yaw_fusion_deg'
            ])

            writer.writerows(self.data)

        self.get_logger().info(
            f"Saved to {self.filename}"
        )

    # ==========================================
    # SHUTDOWN
    # ==========================================

    def destroy_node(self):

        self.save_to_csv()

        super().destroy_node()


# ==========================================
# MAIN
# ==========================================

def main():

    rclpy.init()

    node = TrajectoryLogger()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()