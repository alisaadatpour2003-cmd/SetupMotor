#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tutorial_interfaces.msg import Mcmd

import csv
import os

class MinimalPublisher(Node):

    def __init__(self):
        super().__init__('minimal_publisher')
        self.publisher_ = self.create_publisher(Mcmd, 'topic', 1)

        # CSV file path (change if needed)
        csv_file = 'DegreeTorque_Knee.csv'
        self.trajectory = self.load_csv_trajectory(csv_file)
        self.index = 0

        # Publish one trajectory sample every 10 ms (100 Hz).
        timer_period = 0.01
        self.timer = self.create_timer(timer_period, self.timer_callback)
#//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    def load_csv_trajectory(self, filename):
        trajectory = []
        try:
            with open(filename, 'r') as csvfile:
                reader = csv.reader(csvfile)
                for row in reader:
                    if len(row) == 0:
                        continue
                    try:
                        position=float(row[0])
                        torque=float(row[1])
                        torque_a=float(row[2])
                        trajectory.append({'pos': position, 'tq': torque, 'tq_a': torque_a})
                    except ValueError:
                        continue  # skip header or non-numeric rows
            self.get_logger().info(f"Loaded {len(trajectory)} points from CSV.")
        except FileNotFoundError:
            self.get_logger().error(f"CSV file '{filename}' not found.")
        return trajectory
#/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    def timer_callback(self):
        msg = Mcmd()
        if self.index >= len(self.trajectory):
            self.get_logger().info("Finished publishing all trajectory points.")
            msg.smctorque = 0.0
            msg.fumtorque = 0.0
            self.timer.cancel()
            return
        msg.maxonposition = float(self.trajectory[self.index]['pos'])
        msg.smctorque = float(self.trajectory[self.index]['tq'])
        msg.fumtorque = float(self.trajectory[self.index]['tq_a'])

        self.publisher_.publish(msg)
        self.index += 1

def main(args=None):
    rclpy.init(args=args)
    minimal_publisher = MinimalPublisher()

    try:
        rclpy.spin(minimal_publisher)
    except KeyboardInterrupt:
        print("KeyboardInterrupt: Shutting down...")
    finally:
        minimal_publisher.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
