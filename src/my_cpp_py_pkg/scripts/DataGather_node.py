#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from message_filters import Subscriber, ApproximateTimeSynchronizer
from tutorial_interfaces.msg import Mcmd
from tutorial_interfaces.msg import CANrespond
from tutorial_interfaces.msg import LMRdata
from tutorial_interfaces.msg import PatientNumber
from std_msgs.msg import String
import os
import pandas as pd
import time
import signal

# 1404/03/22 21:00
RECORD_DIR = os.path.expanduser(os.environ.get(
    "NEXA_RECORD_DIR", "~/.local/share/nexa/records"
)).rstrip(os.sep) + os.sep
class MinimalSubscriber(Node):

    def __init__(self):
        super().__init__('minimal_subscriber')

        self.data_list = []
        self.activate = None
        self.patient_id = ""
        self.time_now = ""
        self.user_id = ""
        self.date = ""

        # Create message filters subscribers
        print('data gather started')
        self.subscription = self.create_subscription(PatientNumber, 'PatientNumber', self.web_data, 1)
        self.subscription = self.create_subscription(CANrespond, 'CANdata', self.can, 1)
        self.subscription = self.create_subscription(LMRdata, 'LMR_node', self.lmr, 1)
        self.subscription = self.create_subscription(Mcmd, 'Torque', self.control, 1)

        self.timer_1 = self.create_timer(1, self.print_frequency)
        self.timer_1 = self.create_timer(0.001, self.log_callback)
        self.message_count = 0
        self.data_rate_frequency = 0
        self.can_flag = False
        self.lmr_flag = False
        self.control_flag = False

        self.listenTime = 0.0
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
        self.lmr_mode = 0
        self.timestamp = 0.0
        self.stand_peak_torque = 0.0
        self.sit_peak_torque = 0.0
        self.rff_knee_ang = 0.0
        self.lff_knee_ang = 0.0
        self.rhs_knee_ang = 0.0
        self.lhs_knee_ang = 0.0
        self.rho_knee_ang = 0.0
        self.lho_knee_ang = 0.0
        self.ss_right_knee_ang = 0.0
        self.ss_left_knee_ang = 0.0
        self.left_step_dist = 0.0
        self.step_distance_right = 0.0
        self.walking_flag = 0
        self.sit_stand_flag = 0
        self.turning_flag = 0
        self.torque1 = 0.0
        self.torque2 = 0.0

    def web_data(self, web_data_msg):
            # self.activate = web_data_msg.activate
            self.patient_id = web_data_msg.patientid
            self.time_now = web_data_msg.time
            self.user_id = web_data_msg.user_id
            self.date = web_data_msg.date

    def log_callback(self):
        if self.can_flag == True and self.control_flag == True and self.lmr_flag == True:
        # Get current time
            logged_time = (time.time())
            # Append received data and callback time to the list
            self.data_list.append({
                'logged_time': logged_time,'encR': self.encR,'encL': self.encL,'mr_pos': self.mr_pos,'ml_pos': self.ml_pos,'ml_vel': self.ml_vel,'mr_vel': self.mr_vel,'mr_trq': self.mr_trq,'ml_trq': self.ml_trq,'back_ax': self.back_ax,'back_ay': self.back_ay,'back_az': self.back_az,'back_gx': self.back_gx,'back_gy': self.back_gy,'back_gz': self.back_gz,'thigh_axl': self.thigh_axl,'thigh_ayl': self.thigh_ayl,'thigh_azl': self.thigh_azl,'thigh_gxl': self.thigh_gxl,'thigh_gyl': self.thigh_gyl,'thigh_gzl': self.thigh_gzl,'thigh_axr': self.thigh_axr,'thigh_ayr': self.thigh_ayr,'thigh_azr': self.thigh_azr,'thigh_gxr': self.thigh_gxr,'thigh_gyr': self.thigh_gyr,'thigh_gzr': self.thigh_gzr,'ax': self.ax,'ay': self.ay,'az': self.az,'gx': self.gx,'gy': self.gy,'gz': self.gz,'fsr0': self.fsr0,'fsr1': self.fsr1,'fsr2': self.fsr2,'fsr3': self.fsr3,'fsr4': self.fsr4,'fsr5': self.fsr5,'fsr6': self.fsr6,'fsr7': self.fsr7,'fsr8': self.fsr8,'fsr9': self.fsr9,'fsr10': self.fsr10,'fsr11': self.fsr11,'fsr12': self.fsr12,'fsr13': self.fsr13,'fsr14': self.fsr14,'fsr15': self.fsr15,'lmr_mode': self.lmr_mode  ,'timestamp': self.timestamp ,'stand_peak_torque': self.stand_peak_torque ,'sit_peak_torque': self.sit_peak_torque ,'rff_knee_ang': self.rff_knee_ang ,'lff_knee_ang': self.lff_knee_ang ,'rhs_knee_ang': self.rhs_knee_ang ,'lhs_knee_ang': self.lhs_knee_ang ,'rho_knee_ang': self.rho_knee_ang ,'lho_knee_ang': self.lho_knee_ang ,'ss_right_knee_ang': self.ss_right_knee_ang ,'ss_left_knee_ang': self.ss_left_knee_ang ,'left_step_dist': self.left_step_dist ,'step_distance_right': self.step_distance_right ,'walking_flag': self.walking_flag ,'sit_stand_flag': self.sit_stand_flag ,'turning_flag': self.turning_flag ,'torque1': self.torque1 ,'torque2': self.torque2
            })
            self.can_flag = False
            self.control_flag = False
            self.lmr_flag = False
            self.message_count += 1
    def can(self, data):
        self.can_flag = True
        self.listenTime = data.timestamp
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

    def print_frequency(self):
        self.data_rate_frequency = self.message_count
        print(f"Data rate frequency: {self.data_rate_frequency} Hz")
        self.message_count = 0  # Reset message count for the next interval



    def lmr(self, lmr):
        self.lmr_flag = True
        self.lmr_mode = lmr.lmr_mode
        self.timestamp = lmr.timestamp
        self.stand_peak_torque = lmr.stand_peak_torque
        self.sit_peak_torque = lmr.sit_peak_torque
        self.rff_knee_ang = lmr.rff_knee_ang
        self.lff_knee_ang = lmr.lff_knee_ang
        self.rhs_knee_ang = lmr.rhs_knee_ang
        self.lhs_knee_ang = lmr.lhs_knee_ang
        self.rho_knee_ang = lmr.rho_knee_ang
        self.lho_knee_ang = lmr.lho_knee_ang
        self.ss_right_knee_ang = lmr.ss_right_knee_ang
        self.ss_left_knee_ang = lmr.ss_left_knee_ang
        self.left_step_dist = lmr.left_step_dist
        self.step_distance_right = lmr.step_distance_right
        self.walking_flag = lmr.walking_flag
        self.sit_stand_flag = lmr.sit_stand_flag
        self.turning_flag = lmr.turning_flag

    def control(self, torq):
        self.control_flag = True
        self.torque1 = torq.torque1
        self.torque2 = torq.torque2

def main(args=None):
    rclpy.init(args=args)
    minimal_subscriber = MinimalSubscriber()

    def sigterm_handler(signum, frame):
        print("SIGTERM received, saving data...")
        save_data(minimal_subscriber)
        # time.sleep(0.5)
        minimal_subscriber.destroy_node()
        rclpy.shutdown()

    def save_data(minimal_subscriber):
        data_df = pd.DataFrame(minimal_subscriber.data_list)
        file_name = RECORD_DIR + minimal_subscriber.patient_id + minimal_subscriber.user_id + '/' + minimal_subscriber.patient_id +'_'+ minimal_subscriber.user_id +'_'+ minimal_subscriber.date +'_'+ minimal_subscriber.time_now + '.csv'
        data_df.to_csv(file_name, index=False)
        print (f'file name is: {file_name}')
        print('Data saved to', file_name)

    signal.signal(signal.SIGTERM, sigterm_handler)

    try:
        rclpy.spin(minimal_subscriber)
    except KeyboardInterrupt:
        print("KeyboardInterrupt: App stopping...")
    finally:
        save_data(minimal_subscriber)
        minimal_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
