#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from message_filters import Subscriber, ApproximateTimeSynchronizer
from tutorial_interfaces.msg import CANrespond

import os
import pandas as pd
import time

class MinimalSubscriber(Node):

    def __init__(self):
        super().__init__('minimal_subscriber')

        print('data gather started')
        self.subscription = self.create_subscription(CANrespond, 'CANdata', self.can, 1)
        self.data_list = []

        self.encR = 0.0
        self.encL = 0.0
        self.mr_pos = 0.0
        self.ml_pos = 0.0
        self.ml_vel = 0.0
        self.mr_vel = 0.0
        self.mr_trq = 0.0
        self.ml_trq = 0.0
        self.back_ax = 0.0
        self.back_ay = 0.0
        self.back_az = 0.0
        self.back_gx = 0.0
        self.back_gy = 0.0
        self.back_gz = 0.0
        self.thigh_axl = 0.0
        self.thigh_ayl = 0.0
        self.thigh_azl = 0.0
        self.thigh_gxl = 0.0
        self.thigh_gyl = 0.0
        self.thigh_gzl = 0.0
        self.thigh_axr = 0.0
        self.thigh_ayr = 0.0
        self.thigh_azr = 0.0
        self.thigh_gxr = 0.0
        self.thigh_gyr = 0.0
        self.thigh_gzr = 0.0
        self.ax = 0.0
        self.ay = 0.0
        self.az = 0.0
        self.gx = 0.0
        self.gy = 0.0
        self.gz = 0.0
        self.fsr0 = 0.0
        self.fsr1 = 0.0
        self.fsr2 = 0.0
        self.fsr3 = 0.0
        self.fsr4 = 0.0
        self.fsr5 = 0.0
        self.fsr6 = 0.0
        self.fsr7 = 0.0
        self.fsr8 = 0.0
        self.fsr9 = 0.0
        self.fsr10 = 0.0
        self.fsr11 = 0.0
        self.fsr12 = 0.0
        self.fsr13 = 0.0
        self.fsr14 = 0.0
        self.fsr15 = 0.0


    def log_callback(self):

        logged_time = (time.time())
        self.data_list.append({
            'logged_time': logged_time,'encR': self.encR,'encL': self.encL,'mr_pos': self.mr_pos,'ml_pos': self.ml_pos,'ml_vel': self.ml_vel,'mr_vel': self.mr_vel,'mr_trq': self.mr_trq,'ml_trq': self.ml_trq,'back_ax': self.back_ax,'back_ay': self.back_ay,'back_az': self.back_az,'back_gx': self.back_gx,'back_gy': self.back_gy,'back_gz': self.back_gz,'thigh_axl': self.thigh_axl,'thigh_ayl': self.thigh_ayl,'thigh_azl': self.thigh_azl,'thigh_gxl': self.thigh_gxl,'thigh_gyl': self.thigh_gyl,'thigh_gzl': self.thigh_gzl,'thigh_axr': self.thigh_axr,'thigh_ayr': self.thigh_ayr,'thigh_azr': self.thigh_azr,'thigh_gxr': self.thigh_gxr,'thigh_gyr': self.thigh_gyr,'thigh_gzr': self.thigh_gzr,'ax': self.ax,'ay': self.ay,'az': self.az,'gx': self.gx,'gy': self.gy,'gz': self.gz,'fsr0': self.fsr0,'fsr1': self.fsr1,'fsr2': self.fsr2,'fsr3': self.fsr3,'fsr4': self.fsr4,'fsr5': self.fsr5,'fsr6': self.fsr6,'fsr7': self.fsr7,'fsr8': self.fsr8,'fsr9': self.fsr9,'fsr10': self.fsr10,'fsr11': self.fsr11,'fsr12': self.fsr12,'fsr13': self.fsr13,'fsr14': self.fsr14,'fsr15': self.fsr15
        })


    def can(self, data):

        self.listenTime = data.timestamp
        self.time_can = data.time_can
        self.encR = data.enc_r
        self.encL = data.enc_l
        self.mr_pos = data.mr_pos
        self.ml_pos = data.ml_pos
        self.ml_vel = data.ml_vel
        self.mr_vel = data.mr_vel
        self.mr_trq =  data.mr_trq
        self.ml_trq = data.ml_trq
        self.back_ax = data.back_ax
        self.back_ay = data.back_ay
        self.back_az = data.back_az
        self.back_gx = data.back_gx
        self.back_gy = data.back_gy
        self.back_gz = data.back_gz
        self.thigh_axl =  data.thigh_axl
        self.thigh_ayl =  -1.0 * data.thigh_ayl
        self.thigh_azl =  -1.0 * data.thigh_azl
        self.thigh_gxl = data.thigh_gxl
        self.thigh_gyl = -1.0 * data.thigh_gyl
        self.thigh_gzl = -1.0 * data.thigh_gzl
        self.thigh_axr =  data.thigh_axr
        self.thigh_ayr = -1.0 * data.thigh_ayr
        self.thigh_azr =  -1.0 * data.thigh_azr
        self.thigh_gxr =  data.thigh_gxr
        self.thigh_gyr =  -1.0 * data.thigh_gyr
        self.thigh_gzr = -1.0 * data.thigh_gzr
        self.ax= data.ax
        self.ay= data.ay
        self.az= data.az
        self.gx= data.gx
        self.gy= data.gy
        self.gz= data.gz
        self.fsr0 = data.fsr0
        self.fsr1 = data.fsr1
        self.fsr2 = data.fsr2
        self.fsr3 = data.fsr3
        self.fsr4 = data.fsr4
        self.fsr5 = data.fsr5
        self.fsr6 = data.fsr6
        self.fsr7 = data.fsr7
        self.fsr8 = data.fsr8
        self.fsr9 = data.fsr9
        self.fsr10 = data.fsr10
        self.fsr11 = data.fsr11
        self.fsr12 = data.fsr12
        self.fsr13 = data.fsr13
        self.fsr14 = data.fsr14
        self.fsr15 = data.fsr15
        self.log_callback()
        print("data_recieved")

def main(args=None):
    file_name = input("enter the file name please : ")
    file_name = os.path.join(os.path.expanduser("~"), file_name + '.csv')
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
