#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from collections import deque
from tutorial_interfaces.msg import Mcmd
from tutorial_interfaces.msg import CANrespond
from tutorial_interfaces.msg import LMRdata
from tutorial_interfaces.msg import WebsocketControl
from enum import Enum
import numpy as np

################################################### Code Descriptions ###########################################################################

# 1404/01/28


## State Definition
class State(Enum):
    ZEROTORQUE = 100
    STANDING_UP = -9
    SEATED_TO_STANDING_UP = -8
    SEATED = -7
    SITTING_DOWN_FINAL = -6
    SITTING_DOWN_MIDDLE = -5
    SITTING_DOWN_START = -4
    TURNING_FINAL = -3
    TURNING_MIDDLE = -2
    TURNING_START = -1
    STANDING_STILL = 0
    WALKING_START = 1
    RIGHT_LATE_SWING = 2
    RIGHT_HEEL_STRIKE = 3
    LEFT_HEEL_OFF_TO_MAX_FLEXION = 4
    LEFT_FLEXION_TO_EXTENSION_TRANSITION = 5
    LEFT_EXTENSION = 6
    LEFT_EXTENDED = 7
    LEFT_LATE_SWING = 8
    LEFT_HEEL_STRIKE = 9
    RIGHT_HEEL_OFF_TO_MAX_FLEXION = 10
    RIGHT_FLEXION_TO_EXTENSION_TRANSITION = 11
    RIGHT_EXTENSION = 12
    RIGHT_EXTENDED = 13
    NO_STATE_DETECTED = 14
    SQUAT_START = -10
    SQUAT_MIDDLE = -11
    SQUAT_DEEP = -12


## ROS Class Definition
class MinimalPublisher(Node):

    def __init__(self):
        super().__init__('minimal_publisher')
        print("Control Node is Started...")
        self.subscription_1= self.create_subscription(CANrespond, 'CANdata', self.timer_callback, 1)
        self.subscription_3 = self.create_subscription(WebsocketControl, 'WebsocketControl', self.websocketlistener_callback, 1)
        self.subscription_2 = self.create_subscription(LMRdata, 'LMR_node', self.LMRlistener_callback, 1)
        self.publisher_ = self.create_publisher(Mcmd, 'Torque', 1)

        self.timer_1 = self.create_timer((1/50), self.Torq_pub_callback)
        # self.timer_2 = self.create_timer(1, self.print_frequency)
        # self.timer_torq_freq = self.create_timer(1, self.print_frequency_toruqe)
        self.torque_call_back_frequency_counter = 0
        self.torque_call_back_frequency = 0.0

        self.control_lmr_can = 0.0
        self.can_control = 0.0
        #################################### User-Tunable Parameters

        ## Walking Flexion

        # Right Leg
        self.rfMaxTorque = 7.5  # Maximum desired flexion torque in Nm
        self.rfK = 0.5       # Steepness of the transition
        self.rfAngLim = 60.0    # Ending angle in degrees (FULL FLEXION)

        # Left Leg
        self.lfMaxTorque = 7.5  # Maximum desired flexion torque in Nm
        self.lfK = 0.5       # Steepness of the transition
        self.lfAngLim = -60.0    # Ending angle in degrees (FULL FLEXION)

        ## Walking Extension

        # Right Leg
        self.reMaxTorque = 3.5  # Maximum desired torque in Nm
        self.reK = 0.5       # Steepness of the transition
        self.reAngLim = 10.0    # Ending angle in degrees (FULL FLEXION)

        # Left Leg
        self.leMaxTorque = 3.5  # Maximum desired torque in Nm
        self.leK = 0.5       # Steepness of the transition
        self.leAngLim = -10.0    # Ending angle in degrees (FULL FLEXION)


        ## Walking Eccentric

        # Right Leg
        self.wREccMaxTorque = 4.0  # Maximum desired torque in Nm
        self.wREccK = 0.2 # Steepness of the transition

        # Left Leg
        self.wLEccMaxTorque = 4.0  # Maximum desired torque in Nm
        self.wLEccK = 0.2 # Steepness of the transition

        ## Standing Still Eccentric

        # Right and Left Leg
        self.ssEccMaxTorque = 8.0
        self.ssEccK = 0.25


        #################################### Advanced Parameters (Admin-Tunable Parameters and Thresholds)

        self.assit_weight = 70.0
        self.sdFinalKneeAngTh = 65.0
        self.timeRisePeak = 0.15

        #################################### Fixed Parameters, Initial Conditions and Parameters which are detected by code

        self.state = State.STANDING_STILL.value

        self.sitPeakTorque = 0.0
        self.standPeakTorque = 0.0

        self.torqueRight = 0.0
        self.torqueLeft = 0.0

        self.rhoKneeAng = 0.0
        self.lhoKneeAng = 0.0
        self.rffKneeAng = 0.0
        self.lffKneeAng = 0.0
        self.rhsKneeAng = 0.0
        self.lhsKneeAng = 0.0

        self.ssRightKneeAng = 0.0
        self.ssLeftKneeAng = 0.0

        self.msgCount = 0
        self.dataRateFreq = 0.0

        # Stand2Sit and Sit2Stand Torque Profiles
        self.standTorqueProfile = [0.0,0.2,0.35,0.55,0.8,0.95,1.1,1.3,1.7,2,2.3,2.5,2.75,3,3.5,3.75,4,4.3,4.7,5,5.75,7,8.3,10,12,14,16,18,20,22,23.7,26,28.5,31,34,37,39.5,42,44,46.5,49,51,53,55,57.5,60,62.8,65,67,69,72,75,78,80,82.5,85,87,89.5,92,94.5,97,98.5,99.5,100,100.5,101,101,101.5,101.7,102,102.5,102.75,103,103.3,103.6,103.9,104.2,104.5,104.8,105,105.3,105,104.5,104,103.5,103.8,103.5,103.5,103.2,103,102.5,102,101,100,99.5,98,97,96,95,94,93,91,90.5,89.7,89,87,84,81.5,79,77,74.5,73,72,71,70,69.5,69,68.5,68,67.8,67.5,67,66.5,66,65.8,65.5,65.25,65]
        self.sitTorqueProfile  =  [0.0,0.2,0.35,0.55,0.8,0.95,1.1,1.3,1.7,2,2.3,2.5,2.75,3,3.5,3.75,4,4.3,4.7,5,5.75,7,8.3,10,12,14,16,18,20,22,23.7,26,28.5,31,34,37,39.5,42,44,46.5,49,51,53,55,57.5,60,62.8,65,67,69,72,75,78,80,82.5,85,87,89.5,92,94.5,97,98.5,99.5,100,100.5,101,100.8,100.2,99.5,98,97,95,92,89,86.5,83.5,78.5,74,71,68,64.5,60.5,57.5,54,52,49,45,41,38,35.5,32,28,24.7,21,18,16,13,10.3,9.5,8.5,7,6,5.5,5,4.5,3.8,3.2,2.8,2.5,2.1,2,1.8,1.6,1.5,1.2,0.8,0.5,0.2,0.1,0]



        #################################### Sensor Data

        self.listenTime = 0.0
        self.encR = 0.0
        self.encL = 0.0
        self.thigh_gzr = 0.0
        self.thigh_gzl = 0.0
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



    def torq_profile(self,x, a1, b1, c1, a2, b2, c2, a3, b3, c3):
        term1 = a1 * np.exp(-((x - b1) / c1) ** 2)
        term2 = a2 * np.exp(-((x - b2) / c2) ** 2)
        term3 = a3 * np.exp(-((x - b3) / c3) ** 2)
        return term1 + term2 + term3

    def flextion_extension_torque_profile(self, theta, torque_max, k, theta_start, theta_end, leg):

        if leg == 3: # Right Flexion and Left Extension

            if ((theta > theta_start) and (theta < theta_end)):

                term1 = np.tanh(k * (theta - theta_start))
                term2 = np.tanh(k * (theta_end - theta))
                torque_value =  torque_max * (term1) * (term2)
            else:
                torque_value = 0.0

        elif leg == 4: # Right Extension and Left Flexion

            if ((theta < theta_start) and (theta > theta_end)):

                term1 = np.tanh(k * (theta - theta_start))
                term2 = np.tanh(k * (theta_end - theta))
                torque_value =  -torque_max * (term1) * (term2)
            else:
                torque_value = 0.0
        else:
            torque_value = 0.0

        return torque_value


    def eccentric_torque_profile(self, theta, torque_max, k, theta_start, leg):

        if leg == 1: # Right Eccentric

            if theta > theta_start:
                term1 = np.tanh(k * (theta - theta_start))
                torque_value =  -torque_max * (term1)
            else:
                torque_value = 0.0

        elif leg == 2: # Left Eccentric

            if theta < theta_start:
                term1 = np.tanh(k * (theta - theta_start))
                torque_value = -torque_max * (term1)
            else:
                torque_value = 0.0

        else:
            torque_value = 0.0

        return torque_value


    def Torq_pub_callback(self):
        msg = Mcmd()

        if self.state == State.ZEROTORQUE.value:
            self.torqueRight = 0.0
            self.torqueLeft = 0.0

        ############################################### Standing Still ##############################################

        # 0
        if self.state == State.STANDING_STILL.value:
            self.torqueRight = self.eccentric_torque_profile(self.mr_pos, self.ssEccMaxTorque, self.ssEccK, self.ssRightKneeAng, 1)
            self.torqueLeft = self.eccentric_torque_profile(self.ml_pos, self.ssEccMaxTorque, self.ssEccK, self.ssLeftKneeAng, 2)

        ####################################################################### Walking States ################################

        # 1
        elif self.state == State.WALKING_START.value:
            self.torqueRight = 0.0
            self.torqueLeft = 0.0

        # 2
        elif self.state == State.RIGHT_LATE_SWING.value:
            self.torqueRight = 0.0
            self.torqueLeft = 0.0

        # 3
        elif self.state == State.RIGHT_HEEL_STRIKE.value:
            self.torqueRight = self.eccentric_torque_profile(self.mr_pos, self.wREccMaxTorque, self.wREccK, self.rhsKneeAng , 1)
            self.torqueLeft = 0.0

        # 4
        elif self.state == State.LEFT_HEEL_OFF_TO_MAX_FLEXION.value:
            self.torqueRight = self.eccentric_torque_profile(self.mr_pos, self.wREccMaxTorque, self.wREccK, self.rhsKneeAng , 1)
            self.torqueLeft = self.flextion_extension_torque_profile(self.ml_pos, self.lfMaxTorque , self.lfK, self.lhoKneeAng, self.lfAngLim, 4)

        # 5
        elif self.state == State.LEFT_FLEXION_TO_EXTENSION_TRANSITION.value:
            self.torqueRight = self.eccentric_torque_profile(self.mr_pos, self.wREccMaxTorque, self.wREccK, self.rhsKneeAng , 1)
            self.torqueLeft = 0.0

        # 6
        elif self.state == State.LEFT_EXTENSION.value:
            self.torqueRight = self.eccentric_torque_profile(self.mr_pos, self.wREccMaxTorque, self.wREccK, self.rhsKneeAng , 1)
            self.torqueLeft = self.flextion_extension_torque_profile(self.ml_pos, self.leMaxTorque , self.leK, self.lffKneeAng, self.leAngLim, 3)

        # 7
        elif self.state == State.LEFT_EXTENDED.value:
            self.torqueRight = self.eccentric_torque_profile(self.mr_pos, self.wREccMaxTorque, self.wREccK, self.rhsKneeAng , 1)
            self.torqueLeft = 0.0

        # 8
        elif self.state == State.LEFT_LATE_SWING.value:
            self.torqueRight = 0.0
            self.torqueLeft = 0.0

        # 9
        elif self.state == State.LEFT_HEEL_STRIKE.value:
            self.torqueRight = 0.0
            self.torqueLeft =  self.eccentric_torque_profile(self.ml_pos, self.wLEccMaxTorque, self.wLEccK, self.lhsKneeAng , 2)

        # 10
        elif self.state == State.RIGHT_HEEL_OFF_TO_MAX_FLEXION.value:
            self.torqueRight = self.flextion_extension_torque_profile(self.mr_pos, self.rfMaxTorque , self.rfK, self.rhoKneeAng, self.rfAngLim, 3)
            self.torqueLeft =  self.eccentric_torque_profile(self.ml_pos, self.wLEccMaxTorque, self.wLEccK, self.lhsKneeAng , 2)

        # 11
        elif self.state == State.RIGHT_FLEXION_TO_EXTENSION_TRANSITION.value:
            self.torqueRight = 0.0
            self.torqueLeft =  self.eccentric_torque_profile(self.ml_pos, self.wLEccMaxTorque, self.wLEccK, self.lhsKneeAng , 2)

        # 12
        elif self.state == State.RIGHT_EXTENSION.value:
            self.torqueRight = self.flextion_extension_torque_profile(self.mr_pos, self.reMaxTorque , self.reK, self.rffKneeAng, self.reAngLim, 4)
            self.torqueLeft =  self.eccentric_torque_profile(self.ml_pos, self.wLEccMaxTorque, self.wLEccK, self.lhsKneeAng , 2)

        # 13
        elif self.state == State.RIGHT_EXTENDED.value:
            self.torqueRight = 0.0
            self.torqueLeft = self.eccentric_torque_profile(self.ml_pos, self.wLEccMaxTorque, self.wLEccK, self.lhsKneeAng , 2)


        ####################################################### Stand2Sit States #######################################

        # -4
        elif self.state == State.SITTING_DOWN_START.value:
            a = self.eccentric_torque_profile(self.mr_pos, self.ssEccMaxTorque, self.ssEccK, self.ssRightKneeAng, 1)
            b = self.eccentric_torque_profile(self.ml_pos, self.ssEccMaxTorque, self.ssEccK, self.ssLeftKneeAng, 2)
            c = -self.sitTorqueProfile[int(abs(self.mr_pos))] * (self.assit_weight * 18 / 110) / (101.0)
            d = self.sitTorqueProfile[int(abs(self.ml_pos))] * (self.assit_weight * 18 / 110) / (101.0)
            self.torqueRight = min(a, c)
            self.torqueLeft = max (b, d)

        # -5
        elif self.state == State.SITTING_DOWN_MIDDLE.value:
            a = self.eccentric_torque_profile(self.mr_pos, self.ssEccMaxTorque, self.ssEccK, self.ssRightKneeAng, 1)
            b = self.eccentric_torque_profile(self.ml_pos, self.ssEccMaxTorque, self.ssEccK, self.ssLeftKneeAng, 2)
            c = -self.sitTorqueProfile[int(abs(self.mr_pos))] * (self.assit_weight * 18 / 110) / (101.0)
            d = self.sitTorqueProfile[int(abs(self.ml_pos))] * (self.assit_weight * 18 / 110) / (101.0)
            self.torqueRight = min(a, c)
            self.torqueLeft = max (b, d)

        # -6
        elif self.state == State.SITTING_DOWN_FINAL.value:
            self.torqueRight = -(self.sitPeakTorque*(1-(1/15)*(abs(self.mr_pos)-self.sdFinalKneeAngTh))) * (self.assit_weight * 18 / 110) / (101.0)
            self.torqueLeft = (self.sitPeakTorque*(1-(1/15)*(abs(self.ml_pos)-self.sdFinalKneeAngTh))) * (self.assit_weight * 18 / 110) / (101.0)

        # -7
        elif self.state == State.SEATED.value:
            self.torqueRight = 0.0
            self.torqueLeft = 0.0

        ###################################################### Sit2Stand States #########################################

        # -8
        elif self.state == State.SEATED_TO_STANDING_UP.value:
            self.torqueRight = -(self.elapsedTime*(self.standPeakTorque / self.timeRisePeak)) * (self.assit_weight * 18 / 110) / (105.3)                                        ## icreasing to peak1 regarded to sit knee angle
            self.torqueLeft = (self.elapsedTime*(self.standPeakTorque / self.timeRisePeak)) * (self.assit_weight * 18 / 110) / (105.3)                                        ## icreasing to peak1 regarded to sit knee angle
        # -11
        elif self.state == State.STANDING_UP.value:
            self.torqueRight = -self.standTorqueProfile[int(abs(self.mr_pos))] * (self.assit_weight * 18 / 110) / (105.3)                                                            ## sit 2 stand operate torq regarded to torq profile
            self.torqueLeft = self.standTorqueProfile[int(abs(self.ml_pos))] * (self.assit_weight * 18 / 110)/ (105.3)
        ################################################# turning states ###################################################
        # ?
        elif self.state == State.TURNING_FINAL.value:
            self.torqueRight = 0.0
            self.torqueLeft =  0.0
        # ?
        elif self.state == State.TURNING_START.value:
            self.torqueRight = 0.0
            self.torqueLeft =  0.0

        # ?
        elif self.state == State.TURNING_MIDDLE.value:
            self.torqueRight = 0.0
            self.torqueLeft =  0.0

        ######################################################### squat ##################################################

        elif self.state == State.SQUAT_START.value:
            a = self.eccentric_torque_profile(self.mr_pos, self.ssEccMaxTorque, self.ssEccK, self.ssRightKneeAng, 1)
            b = self.eccentric_torque_profile(self.ml_pos, self.ssEccMaxTorque, self.ssEccK, self.ssLeftKneeAng, 2)
            c = -self.sitTorqueProfile[int(abs(self.mr_pos))] * (self.assit_weight * 18 / 110) / (101.0)
            d = self.sitTorqueProfile[int(abs(self.ml_pos))] * (self.assit_weight * 18 / 110) / (101.0)
            self.torqueRight = min(a, c)
            self.torqueLeft = max (b, d)

        # -11
        elif self.state == State.SQUAT_MIDDLE.value:
            a = self.eccentric_torque_profile(self.mr_pos, self.ssEccMaxTorque, self.ssEccK, self.ssRightKneeAng, 1)
            b = self.eccentric_torque_profile(self.ml_pos, self.ssEccMaxTorque, self.ssEccK, self.ssLeftKneeAng, 2)
            c = -self.sitTorqueProfile[int(abs(self.mr_pos))] * (self.assit_weight * 18 / 110) / (101.0)
            d = self.sitTorqueProfile[int(abs(self.ml_pos))] * (self.assit_weight * 18 / 110) / (101.0)
            self.torqueRight = min(a, c)
            self.torqueLeft = max (b, d)

        # -12
        elif self.state == State.SQUAT_DEEP.value:
            a = self.eccentric_torque_profile(self.mr_pos, self.ssEccMaxTorque, self.ssEccK, self.ssRightKneeAng, 1)
            b = self.eccentric_torque_profile(self.ml_pos, self.ssEccMaxTorque, self.ssEccK, self.ssLeftKneeAng, 2)
            c = -self.sitTorqueProfile[int(abs(self.mr_pos))] * (self.assit_weight * 18 / 110) / (101.0)
            d = self.sitTorqueProfile[int(abs(self.ml_pos))] * (self.assit_weight * 18 / 110) / (101.0)
            self.torqueRight = min(a, c)
            self.torqueLeft = max (b, d)

        ################################################# publish torque to motor node #####################################
        else:
            self.torqueRight = 0.0
            self.torqueLeft =  0.0

        msg.torque1 = 0.0  # HARD-LOCKED ZERO TORQUE SAFETY
        msg.torque2 = 0.0  # HARD-LOCKED ZERO TORQUE SAFETY
        msg.control_lmr_can = float(self.control_lmr_can)
        msg.can_control = float(self.can_control)

        self.publisher_.publish(msg)
        self.torque_call_back_frequency_counter +=1

    #####################################################Listen to LMR node ################################################
    def LMRlistener_callback(self, LMR_msg):
        self.control_lmr_can = LMR_msg.can_lmr_time
        self.state = LMR_msg.lmr_mode
        self.elapsedTime = LMR_msg.timestamp
        self.standPeakTorque = LMR_msg.stand_peak_torque
        self.sitPeakTorque = LMR_msg.sit_peak_torque
        self.rhoKneeAng = LMR_msg.rho_knee_ang
        self.lhoKneeAng = LMR_msg.lho_knee_ang
        self.rffKneeAng = LMR_msg.rff_knee_ang
        self.lffKneeAng = LMR_msg.lff_knee_ang
        self.rhsKneeAng = LMR_msg.rhs_knee_ang
        self.lhsKneeAng = LMR_msg.lhs_knee_ang
        self.ssRightKneeAng = LMR_msg.ss_right_knee_ang     # ??
        self.ssLeftKneeAng = LMR_msg.ss_left_knee_ang       # ??
        self.left_step_dist_lmr = LMR_msg.left_step_dist
        self.step_distance_right_lmr = LMR_msg.step_distance_right
        self.walking_flag_lmr = LMR_msg.walking_flag
        self.sit_stand_flag_lmr = LMR_msg.sit_stand_flag
        self.turning_flag_lmr = LMR_msg.turning_flag
        self.can_lmr_time_lmr = LMR_msg.can_lmr_time

    def websocketlistener_callback(self, web_control_msg):
        self.rfMaxTorque = web_control_msg.rfmaxtorque
        self.rfK = web_control_msg.rfk
        self.rfAngLim = web_control_msg.rfanglim
        self.lfMaxTorque = web_control_msg.lfmaxtorque
        self.lfK = web_control_msg.lfk
        self.lfAngLim = web_control_msg.lfanglim
        self.reMaxTorque = web_control_msg.remaxtorque
        self.reK = web_control_msg.rek
        self.reAngLim = web_control_msg.reanglim
        self.leMaxTorque = web_control_msg.lemaxtorque
        self.leK = web_control_msg.lek
        self.leAngLim = web_control_msg.leanglim
        self.wREccMaxTorque = web_control_msg.wreccmaxtorque
        self.wREccK = web_control_msg.wrecck
        self.wLEccMaxTorque = web_control_msg.wleccmaxtorque
        self.wLEccK = web_control_msg.wlecck
        self.ssEccMaxTorque = web_control_msg.sseccmaxtorque
        self.ssEccK = web_control_msg.ssecck
        self.assit_weight = web_control_msg.assit_weight
        self.sdFinalKneeAngTh = web_control_msg.sdfinalkneeangth
        self.timeRisePeak = web_control_msg.timerisepeak
    ## Sensor Data
    def timer_callback(self, data):
        self.can_control = data.time_can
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
        self.thigh_gyr =   -1.0 * data.thigh_gyr
        self.thigh_gzr = -1.0 * data.thigh_gzr

    #     ## ?
    #     self.msgCount += 1
    ###################################################### creating csv file #####################################
    # def print_frequency(self):
    #     self.dataRateFreq = self.msgCount
    #     print(f"Data rate frequency: {self.msgCount} Hz")
    #     self.msgCount = 0
    # ###########################################################
    # def print_frequency_toruqe(self):
    #     self.torque_call_back_frequency = self.torque_call_back_frequency_counter
    #     print(f"Data rate frequency toruqe: {self.torque_call_back_frequency_counter} Hz")
    #     self.torque_call_back_frequency_counter = 0
##################################################################################################################
##################################################################################################################
def main(args=None):
    rclpy.init(args=args)
    torque_generation_intuitive_object = MinimalPublisher()

    try:
        rclpy.spin(torque_generation_intuitive_object)
    except KeyboardInterrupt:
        print("KeyboardInterrupt: Shutting down...")
    finally:

        torque_generation_intuitive_object.destroy_node()

    rclpy.shutdown()

if __name__ == '__main__':
    main()
