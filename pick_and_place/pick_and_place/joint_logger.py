#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import csv, os, time

class JointLogger(Node):
    def __init__(self):
        super().__init__('joint_logger')
        self.subscription = self.create_subscription(
            JointState,
            '/arm1_joint_states',
            self.listener_callback,
            10
        )
        self.log_file = f"joint_log_{int(time.time())}.csv"
        self.csv_path = os.path.join(os.getcwd(), self.log_file)

        # CSV 초기화
        with open(self.csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['time'] + [f'j{i+1}' for i in range(6)])

        self.start_time = self.get_clock().now().nanoseconds * 1e-9
        self.get_logger().info(f"Logging joint_states to {self.csv_path}")

    def listener_callback(self, msg: JointState):
        now = self.get_clock().now().nanoseconds * 1e-9 - self.start_time
        row = [now] + list(msg.position[:6])  # 6자유도만 저장
        with open(self.csv_path, 'a', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(row)

def main():
    rclpy.init()
    node = JointLogger()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
