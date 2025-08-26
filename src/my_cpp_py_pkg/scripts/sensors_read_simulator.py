#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from tutorial_interfaces.msg import CANrespond
from tutorial_interfaces.msg import LMRdata

import os
import pandas as pd
import time
## ROS Class Definition
class MinimalPublisher(Node):

    def __init__(self):
        super().__init__('minimal_publisher')
        timer_period = 0.005
        self.publisher_ = self.create_publisher(CANrespond, 'CANdata', 1)
        self.timer_1 = self.create_timer(timer_period, self.sensors_data_read)

        # Read CSV file (change your path here)
        csv_path = os.environ["NEXA_SENSOR_CSV"]
        self.df = pd.read_csv(csv_path)

        self.total_row = self.df.shape[0]
        self.current_row_index = 0

    def sensors_data_read(self):
        if self.current_row_index >= self.total_row:
            # Optionally: shut down the node when done
            rclpy.shutdown()
            return
        column_data = self.df.iloc[self.current_row_index,:]
        msg = CANrespond()
        msg.back_ax = column_data['back_ax']
        msg.back_ay = column_data['back_ay']
        msg.back_az = column_data['back_az']
        msg.back_gx = column_data['back_gx']
        msg.back_gy = column_data['back_gy']
        msg.back_gz = column_data['back_gz']
        msg.thigh_axl = column_data['thigh_axl']
        msg.thigh_ayl = column_data['thigh_ayl']
        msg.thigh_azl = column_data['thigh_azl']
        msg.thigh_gxl = column_data['thigh_gxl']
        msg.thigh_gyl = column_data['thigh_gyl']
        msg.thigh_gzl = column_data['thigh_gzl']
        msg.thigh_axr = column_data['thigh_axr']
        msg.thigh_ayr = column_data['thigh_ayr']
        msg.thigh_azr = column_data['thigh_azr']
        msg.thigh_gxr = column_data['thigh_gxr']
        msg.thigh_gyr = column_data['thigh_gyr']
        msg.thigh_gzr = column_data['thigh_gzr']
        msg.ax = column_data['ax']
        msg.ay = column_data['ay']
        msg.az = column_data['az']
        msg.gx = column_data['gx']
        msg.gy = column_data['gy']
        msg.gz = column_data['gz']
        msg.mr_pos = column_data['mr_pos']
        msg.ml_pos = column_data['ml_pos']
        msg.mr_vel = column_data['mr_vel']
        msg.ml_vel = column_data['ml_vel']
        msg.mr_trq = column_data['mr_trq']
        msg.ml_trq = column_data['ml_trq']
        msg.enc_r = column_data['enc_r']
        msg.enc_l = column_data['enc_l']
        msg.fsr0 = int(column_data['fsr0L'])
        msg.fsr1 = int(column_data['fsr1L'])
        msg.fsr2 = int(column_data['fsr2L'])
        msg.fsr3 = int(column_data['fsr3L'])
        msg.fsr4 = int(column_data['fsr4L'])
        msg.fsr5 = int(column_data['fsr5L'])
        msg.fsr6 = int(column_data['fsr6L'])
        msg.fsr7 = int(column_data['fsr7L'])
        msg.fsr8 = int(column_data['fsr0L'])
        msg.fsr9 = int(column_data['fsr1L'])
        msg.fsr10 = int(column_data['fsr2L'])
        msg.fsr11 = int(column_data['fsr3L'])
        msg.fsr12 = int(column_data['fsr4L'])
        msg.fsr13 = int(column_data['fsr5L'])
        msg.fsr14 = int(column_data['fsr6L'])
        msg.fsr15 = int(column_data['fsr7L'])

        self.current_row_index += 1
        self.publisher_.publish(msg)


##################################################################################################################
##################################################################################################################
def main(args=None):
    rclpy.init(args=args)
    sensors_read_simulator_node = MinimalPublisher()

    try:
        rclpy.spin(sensors_read_simulator_node)
    except KeyboardInterrupt:
        print("KeyboardInterrupt: Shutting down...")
    finally:

        sensors_read_simulator_node.destroy_node()

    rclpy.shutdown()

if __name__ == '__main__':
    main()
