#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tutorial_interfaces.msg import CANrespond
import pandas as pd
import time

class MinimalSubscriber(Node):

    def __init__(self):
        super().__init__('minimal_subscriber')
        self.subscription = self.create_subscription(
            CANrespond,
            'CANdata',
            self.listener_callback,
            1  # Adjust the queue size according to your requirements
            )
        self.data_list = []  # Initialize list to store received data
        self.message_count = 0
        self.timer_period = 1.0  # Interval for printing frequency in seconds
        self.create_timer(self.timer_period, self.print_frequency)
        self.data_rate_frequency = 0

    def listener_callback(self, data):
        # Get current time
        logged_time = (time.time())
        # Append received data and callback time to the list
        self.data_list.append({
            'callback_time': logged_time,
            'smc_pos': data.smcr_pos, 'smc_vel': data.smcr_vel, 'smc_trq': data.smcr_trq,
            'mx_pos': data.maxon_pos, 'mx_vel': data.maxon_vel, 'fum_trq': data.fum_torque,
            'fum_pos': data.fum_position, 'fum_vel': data.fum_speed, 'trq': data.fum_ain2,
            'sampeling_Rate': self.data_rate_frequency
        })
        self.message_count += 1

    def print_frequency(self):
        self.data_rate_frequency = self.message_count / self.timer_period
        print(f"Data rate frequency: {self.data_rate_frequency} Hz")
        self.message_count = 0  # Reset message count for the next interval


def main(args=None):
    file_name = input("enter the file name please : ")
    file_name = './'+ '12_25' + file_name + '.csv'
    rclpy.init(args=args)
    minimal_subscriber = MinimalSubscriber()

    try:
        rclpy.spin(minimal_subscriber)
    except KeyboardInterrupt:
        print("KeyboardInterrupt: App stopping...")
    finally:
        # Convert the list of dictionaries to a DataFrame
        data_df = pd.DataFrame(minimal_subscriber.data_list)

        # Save DataFrame to CSV file
        data_df.to_csv(file_name, index=False)  # Adjust file name as needed
        print('Data saved to ',file_name , ".csv")

        minimal_subscriber.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':

    main()
