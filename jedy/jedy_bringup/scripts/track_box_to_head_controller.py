#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from opencv_apps.msg import RotatedRectStamped
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

class TrackBoxToHeadController(Node):
    def __init__(self):
        super().__init__('track_box_to_head_controller')
        self.rect = RotatedRectStamped()  # メンバ変数として定義
        self.subscription = self.create_subscription(
            RotatedRectStamped,
            '/camshift/track_box',
            self.listener_callback,
            10)
        self.publisher_ = self.create_publisher(JointTrajectory, '/head_controller/joint_trajectory', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10Hzのタイマー

    def listener_callback(self, msg):
        area = msg.rect.size.width * msg.rect.size.height
        self.get_logger().info(f'Area: {area}, Center: ({msg.rect.center.x}, {msg.rect.center.y})')
        if area > 100 * 100:
            self.rect = msg  # メンバ変数に結果を保存

    def timer_callback(self):
        joint_trajectory = JointTrajectory()
        joint_trajectory.header.stamp = self.get_clock().now().to_msg()
        joint_trajectory.joint_names = ['head_joint0', 'head_joint1']

        # ROS 2では get_clock() を使って現在の時間を取得
        now = self.get_clock().now()
        rect_arrived = now - rclpy.time.Time.from_msg(self.rect.header.stamp)

        point = JointTrajectoryPoint()
        if rect_arrived.nanoseconds / 1e9 < 1.0:  # 最大1秒前の認識結果を利用
            x_range = 640
            angle_range = 3.14 / 4
            point.positions = [(self.rect.rect.center.x - x_range / 2) * angle_range / x_range, 0]
        else:
            point.positions = [0, 0]
        point.time_from_start = Duration(sec=0, nanosec=100000000)
        joint_trajectory.points.append(point)

        # 古いデータの場合、あるいは最初からデータがない場合は、ゼロのcmd_velがpublishされる
        # これにより、対象物がカメラから消えた場合はロボットは止まる
        self.get_logger().info(f'Publishing head.positions[0]: {joint_trajectory.points[0].positions}')
        self.publisher_.publish(joint_trajectory)

def main(args=None):
    rclpy.init(args=args)
    node = TrackBoxToHeadController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
