#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tutorial_interfaces.msg import CANrespond
from tutorial_interfaces.msg import LMRdata
from tutorial_interfaces.msg import WebsocketLmr
# from tutorial_interfaces.msg import WebsocketLmrDebug
from tutorial_interfaces.msg import BoolArray
from collections import deque
# import numpy as np
import time
from enum import Enum
# import csv
from math import sin, radians

## Date 1404/03/14


class State(Enum):
    ZEROTORQUE = 100
    # SQUAT STATES
    SQUAT_DEEP = -12
    SQUAT_MIDDLE = -11
    SQUAT_START = -10
    # SIT 2 STANDS STATES
    STANDING_UP = -9
    SEATED_TO_STANDING_UP = -8
    SEATED = -7
    SITTING_DOWN_FINAL = -6
    SITTING_DOWN_MIDDLE = -5
    SITTING_DOWN_START = -4
    # TURNIING STATES
    TURNING_FINAL = -3
    TURNING_MIDDLE = -2
    TURNING_START = -1
    # WALK STATES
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

class Task(Enum):
    ZERO = 0
    AUTOMATIC = 1
    SQUAT = 2
    FUZZY = 3

###########################################################################################################################
##########################################ROS PubSub class code block #####################################################
class MinimalSubPub(Node):
    def __init__(self):
        super().__init__('minimal_subscriber')
        self.subscription_1 = self.create_subscription(CANrespond, 'CANdata', self.subscript_callback, 1)  #creat CANdata node to subscribe
        self.subscription_2 = self.create_subscription(WebsocketLmr, "WebsocketLmr", self.websocket_lmr_callback, 1)
        self.publisher_1 = self.create_publisher(LMRdata, 'LMR_node', 1)                                  # creat locomotion_mode node to publish LM_index
        self.publisher_2 = self.create_publisher(BoolArray, 'BoolArray', 1)
        # self.timer_1 = self.create_timer(0.002, self.lmr_control_param_publisher)                                     # creat 1ms loop to publish
        # self.timer_2 = self.create_timer(0.003, self.lmr_websocket_param_publisher)
        self.fix_flag = False
        #################################### User-Tunable-Parameters
        self.can_lmr_time = 0.0
        # Knee Angle Limits
        self.lfAngLim = -60.0  # Left Extension
        self.rfAngLim = 60.0   # Right Flexion
        self.reAngLim = 10.0   # Right Extension
        self.leAngLim = -10.0  # Left Extension

        # Length of Thigh and Shank
        self.thighLen = 45.0e-2      # Unit --> m
        self.shankLen = 54.0e-2      # Unit --> m
        self.legLen = 94.0e-2        # Unit --> m

        #################################### Advanced Parameters (Admin-Tunable Parameters, Window Sizes and Thresholds)

        # Minimum Allowed Knee Angles for Flexion
        self.rfMinAllowAng = 10.0
        self.lfMinAllowAng = -10.0

        # Walking Thresholds
        self.wStopKneeAngTh = 7.5
        self.wStartHipTh = 7.5              # Walking Start Hip Threshold
        self.wStopHipTh = 10.0
        self.wStartTimuXTh = 10.0       # Walking Start Thigh-IMU-Cross-Threshold
        self.rlsTimuTh = 0.0            # rls (Right Late Swing) Thigh-IMU-Threshold
        self.rhsHipTh = 0.0                 # rhs (Right Heel Strike) Threshold
        self.rhoTimuTh = 0.0            # rho (Righ Heel Off) Threshold
        self.rf2etKneeVelTh = 0.0           # rf2et (right Flexion-to-Extension-Transition) Threshold
        self.llsTimuTh = 0.0
        self.lhsHipTh = 0.0
        self.lhoTimuTh = 0.0
        self.lf2etKneeVelTh = 0.0

        # t (turning) Thresholds
        self.tStartTimuTh = 80.0
        self.tStartBimuTh = 40.0
        self.tMiddleTimuTh = 135.0
        self.tMiddleBimuTh = 70.0
        self.tFinalTimuTh = 120.0
        self.tStopTimuTh = 10.0
        self.tStopBimuTh = 10.0

        # sd (Sitting Down) and su (Standing Up) Thresholds
        self.sdStartTimuXTh = -10.0
        self.sdStartKneeAngTh = 5.0
        self.sdStartKneeVelTh = 0.0
        self.sdStartHipTh = 22.0
        self.sdStartBimuTh = -5.0
        self.sdMiddleKneeAngTh = 5.0
        self.sdFinalKneeAngTh = 65.0
        self.seatedTimuTh = 10.0
        self.seatedAddedKneeAng = 15.0
        self.seated2suMinAllowKneeAng = 65.0
        self.seated2suBimuTh = -30.0
        self.timeRisePeak = 0.15
        self.su2ssKneeAngTh = 15.0
        self.su2ssKneeVelTh = 10.0
        self.sdStopKneeAngTh = 10.0
        self.sdStopHTh = 5.0

        # Window Sizes, Counter Limits and Double Ended Queues

        self.hsWS = 5                   # Heel Strike Window Size
        self.wStopCounterLim = 200      # Walking Stop Counter Limit
        self.tWS = 100                  # Turning Window Size
        self.stand2sitWS = 11
        self.seatedWS = 50
        self.seated2suWS = 11
        self.su2ssWS = 20               # Standing Up to Standing Still Window Size
        self.sdStopWS = 100

        self.hsQue = deque(maxlen=self.hsWS)
        self.tEndQue = deque(maxlen=self.tWS)
        self.sdStartQue = deque(maxlen=self.stand2sitWS)
        self.sdMiddleRightQue = deque(maxlen=self.stand2sitWS)
        self.sdMiddleLeftQue = deque(maxlen=self.stand2sitWS)
        self.seatedRQue = deque(maxlen=self.seatedWS)
        self.seatedLQue = deque(maxlen=self.seatedWS)
        self.seated2suQue = deque(maxlen=self.seated2suWS)
        self.su2ssRQue = deque(maxlen = self.su2ssWS)
        self.su2ssLQue = deque(maxlen = self.su2ssWS)
        self.sdStopRightQue =  deque(maxlen = self.sdStopWS)
        self.sdStopLeftQue =  deque(maxlen = self.sdStopWS)
        self.squatStopLeftQue = deque(maxlen = self.sdStopWS)
        self.squatStopRightQue =  deque(maxlen = self.sdStopWS)

        #################################### Fixed Parameters, Initial Conditions and Parameters which are detected by code

        # Flags, Dummy Parameters and Counters

        self.squatFlag = 0
        self.walkingFlag = 0
        self.turningFlag = 0
        self.sitStandFlag = 0
        self.i = 0
        self.j = 0
        self.wStopCounter = 0
        self.state = State.STANDING_STILL.value
        self.tictac = 0
        self.ssFlag = False


        # Parameters which are detected by algorithm

        self.rhoKneeAng = 0.0               # Right Heel Off Knee Angle
        self.lhoKneeAng = 0.0               # Left Heel Off Knee Angle
        self.rffKneeAng = 0.0               # Right Full Flexed Knee Angle
        self.lffKneeAng = 0.0               # Left Full Flexed Knee Angle
        self.rhsKneeAng = 0.0               # Right Heel Strike Knee Angle
        self.lhsKneeAng = 0.0               # Left Heel Strike Knee Angle

        self.ssRightKneeAng = 0.0           # Standing Still Right Knee Angle
        self.ssLeftKneeAng = 0.0            # Standing Still Left Knee Angle

        self.sitPeakTorque = 0.0
        self.seatedKneeAng = 0.0
        self.startTime = 0.0
        self.elapsedTime = 0.0
        self.standPeakTorque = 0.0


        # Stand2Sit and Sit2Stand Torque Profiles
        self.standTorqueProfile = [0,0.2,0.35,0.55,0.8,0.95,1.1,1.3,1.7,2,2.3,2.5,2.75,3,3.5,3.75,4,4.3,4.7,5,5.75,7,8.3,10,12,14,16,18,20,22,23.7,26,28.5,31,34,37,39.5,42,44,46.5,49,51,53,55,57.5,60,62.8,65,67,69,72,75,78,80,82.5,85,87,89.5,92,94.5,97,98.5,99.5,100,100.5,101,101,101.5,101.7,102,102.5,102.75,103,103.3,103.6,103.9,104.2,104.5,104.8,105,105.3,105,104.5,104,103.5,103.8,103.5,103.5,103.2,103,102.5,102,101,100,99.5,98,97,96,95,94,93,91,90.5,89.7,89,87,84,81.5,79,77,74.5,73,72,71,70,69.5,69,68.5,68,67.8,67.5,67,66.5,66,65.8,65.5,65.25,65]
        self.sitTorqueProfile  =  [0,0.2,0.35,0.55,0.8,0.95,1.1,1.3,1.7,2,2.3,2.5,2.75,3,3.5,3.75,4,4.3,4.7,5,5.75,7,8.3,10,12,14,16,18,20,22,23.7,26,28.5,31,34,37,39.5,42,44,46.5,49,51,53,55,57.5,60,62.8,65,67,69,72,75,78,80,82.5,85,87,89.5,92,94.5,97,98.5,99.5,100,100.5,101,100.8,100.2,99.5,98,97,95,92,89,86.5,83.5,78.5,74,71,68,64.5,60.5,57.5,54,52,49,45,41,38,35.5,32,28,24.7,21,18,16,13,10.3,9.5,8.5,7,6,5.5,5,4.5,3.8,3.2,2.8,2.5,2.1,2,1.8,1.6,1.5,1.2,0.8,0.5,0.2,0.1,0]

        # Gait Report Parameters
        self.showLastElapsedTime  = 0.0
        self.showLastCadence = 0.0
        self.showLastVel = 0.0
        self.showLastSteps = 0.0
        self.showLastDist = 0.0
        self.startingTime = 0.0
        self.totalStops = 0
        self.endingTime = 0.0
        self.stepCount = 0
        self.overallCadence = 0.0
        self.rightStepDist = 0.0
        self.leftStepDist = 0.0
        self.overallVel = 0.0
        self.overallDist = 0.0
        self.timePassed = 0.0
        # self.totalSteps = []
        # self.totalDist = []
        # self.totalVel = []
        # self.totalCadence = []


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
        # task selection GUI
        self.current_task = 1000
        self.task = 1
        # FLAG GUI
        # SQUAT
        self.task_walk_flag = False
        self.task_squat_flag = False
        self.task_sit2_stand_flag = False
        self.task_turning_flag = False
        self.SQUAT_DEEP_flag = False
        self.SQUAT_MIDDLE_flag = False
        self.SQUAT_START_flag = False
        self.STANDING_UP_flag = False
        self.SEATED_TO_STANDING_UP_flag = False
        self.SEATED_flag = False
        self.SITTING_DOWN_FINAL_flag = False
        self.SITTING_DOWN_MIDDLE_flag = False
        self.SITTING_DOWN_START_flag = False
        self.TURNING_FINAL_flag = False
        self.TURNING_MIDDLE_flag = False
        self.TURNING_START_flag = False
        self.STANDING_STILL_walk_flag = False
        self.STANDING_STILL_turning_flag = False
        # self.STANDING_STILL_sit2stand_flag = False
        self.STANDING_STILL_sit2stand_sd_flag = False
        self.STANDING_STILL_sit2stand_su_flag = False
        self.STANDING_STILL_squat_flag = False
        self.WALKING_START_flag = False
        self.RIGHT_LATE_SWING_flag = False
        self.RIGHT_HEEL_STRIKE_flag = False
        self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag = False
        self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag = False
        self.LEFT_EXTENSION_flag = False
        self.LEFT_EXTENDED_flag = False
        self.LEFT_LATE_SWING_flag = False
        self.LEFT_HEEL_STRIKE_flag = False
        self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag = False
        self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag = False
        self.RIGHT_EXTENSION_flag = False
        self.RIGHT_EXTENDED_flag = False

        self.SQUAT_START_flag1 = False
        self.SQUAT_START_flag2 = False
        self.SQUAT_START_flag3 = False
        self.SQUAT_START_flag4 = False
        self.SQUAT_START_flag5 = False
        self.SQUAT_START_flag6 = False
        self.SQUAT_START_flag7 = False
        self.SQUAT_START_flag8 = False
        self.SQUAT_START_flag9 = False
        self.SQUAT_START_flag10 = False
        self.SQUAT_START_flag11 = False
        self.SQUAT_MIDDLE_flag1 = False
        self.SQUAT_MIDDLE_flag2 = False
        self.SQUAT_MIDDLE_flag3 = False
        self.SQUAT_DEEP_flag1 = False
        self.SQUAT_DEEP_flag2 = False
        self.SQUAT_2_STANDING_STILL_flag1 = False
        self.SQUAT_2_STANDING_STILL_flag2 = False
        self.SQUAT_2_STANDING_STILL_flag3 = False
        self.SQUAT_2_STANDING_STILL_flag4 = False
        self.SQUAT_2_STANDING_STILL_flag5 = False
        # TURNING
        self.TURNING_START_flag1 = False
        self.TURNING_START_flag2 = False
        self.TURNING_START_flag3 = False
        self.TURNING_START_flag4 = False
        self.TURNING_START_flag5 = False
        self.TURNING_START_flag6 = False
        self.TURNING_START_flag7 = False
        self.TURNING_MIDDLE_flag1 = False
        self.TURNING_MIDDLE_flag2 = False
        self.TURNING_MIDDLE_flag3 = False
        self.TURNING_FINAL_flag1 = False
        self.TURNING_FINAL_flag2 = False
        self.TURNING_2_STANDING_STILL_flag1 = False
        self.TURNING_2_STANDING_STILL_flag2 = False
        self.TURNING_2_STANDING_STILL_flag3 = False
        self.TURNING_2_STANDING_STILL_flag4 = False
        self.TURNING_2_STANDING_STILL_flag5 = False
        # WALK
        self.WALKING_START_flag1 = False
        self.WALKING_START_flag2 = False
        self.WALKING_START_flag3 = False
        self.WALKING_START_flag4 = False
        self.WALKING_START_flag5 = False
        self.WALKING_START_flag6 = False
        self.WALKING_START_flag7 = False
        self.RIGHT_LATE_SWING_flag1 = False
        self.RIGHT_LATE_SWING_flag2 = False
        self.RIGHT_HEEL_STRIKE_flag1 = False
        self.RIGHT_HEEL_STRIKE_flag2 = False
        self.RIGHT_HEEL_STRIKE_flag3 = False
        self.RIGHT_HEEL_STRIKE_flag4 = False
        self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag1 = False
        self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag1 = False
        self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag2 = False
        self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag3 = False
        self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag4 = False
        self.LEFT_EXTENSION_flag1 = False
        self.LEFT_EXTENDED_flag1 = False
        self.LEFT_LATE_SWING_flag1 = False
        self.LEFT_HEEL_STRIKE_flag1 = False
        self.LEFT_HEEL_STRIKE_flag2 = False
        self.LEFT_HEEL_STRIKE_flag3 = False
        self.LEFT_HEEL_STRIKE_flag4 = False
        self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag1 = False
        self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag1 = False
        self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag2 = False
        self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag3 = False
        self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag4 = False
        self.RIGHT_EXTENSION_flag1 = False
        self.RIGHT_EXTENDED_flag1 = False
        self.RIGHT_LATE_SWING_flag1 = False
        # SIT2STAND
        self.SITTING_DOWN_START_flag1 = False
        self.SITTING_DOWN_START_flag2 = False
        self.SITTING_DOWN_START_flag3 = False
        self.SITTING_DOWN_START_flag4 = False
        self.SITTING_DOWN_START_flag5 = False
        self.SITTING_DOWN_START_flag6 = False
        self.SITTING_DOWN_START_flag7 = False
        self.SITTING_DOWN_START_flag8 = False
        self.SITTING_DOWN_START_flag9 = False
        self.SITTING_DOWN_START_flag10 = False
        self.SITTING_DOWN_START_flag11 = False
        self.SITTING_DOWN_START_flag12 = False
        self.SITTING_DOWN_START_flag13 = False
        self.SITTING_DOWN_MIDDLE_flag1 = False
        self.SITTING_DOWN_MIDDLE_flag2 = False
        self.SITTING_DOWN_MIDDLE_flag3 = False
        self.SITTING_DOWN_FINAL_flag1 = False
        self.SITTING_DOWN_FINAL_flag2 = False
        self.SEATED_flag1 = False
        self.SEATED_flag2 = False
        self.SEATED_flag3 = False
        self.SEATED_flag4 = False
        self.SEATED_flag5 = False
        self.SEATED_TO_STANDING_UP_flag1 = False
        self.SEATED_TO_STANDING_UP_flag2 = False
        self.SEATED_TO_STANDING_UP_flag3 = False
        self.SEATED_TO_STANDING_UP_flag4 = False
        self.STANDING_UP_flag1 = False
        self.SU_2_STANDING_STILL_flag1 = False
        self.SU_2_STANDING_STILL_flag2 = False
        self.SU_2_STANDING_STILL_flag3 = False
        self.SU_2_STANDING_STILL_flag4 = False
        self.SU_2_STANDING_STILL_flag5 = False
        self.SD_2_STANDING_STILL_flag1 = False
        self.SD_2_STANDING_STILL_flag2 = False
        self.SD_2_STANDING_STILL_flag3 = False
        self.SD_2_STANDING_STILL_flag4 = False
        self.SD_2_STANDING_STILL_flag5 = False
        self.WLAKING_2_STANDING_STILL_flag1 = False
        self.WLAKING_2_STANDING_STILL_flag2 = False
        self.WLAKING_2_STANDING_STILL_flag3 = False
        self.WLAKING_2_STANDING_STILL_flag4 = False

    def walking_stop(self):
        if self.walkingFlag == 1:
            self.WLAKING_2_STANDING_STILL_flag1 = (abs(self.encR - self.encL) <= self.wStopHipTh)
            self.WLAKING_2_STANDING_STILL_flag2 = abs(self.mr_pos) < self.wStopKneeAngTh
            self.WLAKING_2_STANDING_STILL_flag3 = abs(self.ml_pos) < self.wStopKneeAngTh
            if  self.WLAKING_2_STANDING_STILL_flag1 and self.j == 1 and self.WLAKING_2_STANDING_STILL_flag2 and self.WLAKING_2_STANDING_STILL_flag3:
                self.wStopCounter +=1
                self.WLAKING_2_STANDING_STILL_flag4 = (self.wStopCounter == self.wStopCounterLim)
                if (self.WLAKING_2_STANDING_STILL_flag4):
                    # if self.fix_flag == True:
                    self.endingTime = self.listenTime

                    self.wStopCounter = 0
                    self.i = 0
                    self.j = 0


                    self.STANDING_STILL_walk_flag = True
                    self.WALKING_START_flag = False
                    self.RIGHT_LATE_SWING_flag = False
                    self.RIGHT_HEEL_STRIKE_flag = False
                    self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag = False
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag = False
                    self.LEFT_EXTENSION_flag = False
                    self.LEFT_EXTENDED_flag = False
                    self.LEFT_LATE_SWING_flag = False
                    self.LEFT_HEEL_STRIKE_flag = False
                    self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag = False
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag = False
                    self.RIGHT_EXTENSION_flag = False
                    self.RIGHT_EXTENDED_flag = False
                    self.task_walk_flag = False
                    self.WLAKING_2_STANDING_STILL_flag1 = False
                    self.WLAKING_2_STANDING_STILL_flag2 = False
                    self.WLAKING_2_STANDING_STILL_flag3 = False
                    self.WLAKING_2_STANDING_STILL_flag4 = False
                    self.RIGHT_LATE_SWING_flag1 = False
                    self.RIGHT_LATE_SWING_flag2 = False
                    # self.WLAKING_2_STANDING_STILL_flag = True
                    self.WALKING_START_flag1 = False
                    self.WALKING_START_flag2 = False
                    self.WALKING_START_flag3 = False
                    self.WALKING_START_flag4 = False
                    self.WALKING_START_flag5 = False
                    self.WALKING_START_flag6 = False
                    self.WALKING_START_flag7 = False
                    self.RIGHT_LATE_SWING_flag1 = False
                    self.RIGHT_LATE_SWING_flag2 = False
                    self.RIGHT_HEEL_STRIKE_flag1 = False
                    self.RIGHT_HEEL_STRIKE_flag2 = False
                    self.RIGHT_HEEL_STRIKE_flag3 = False
                    self.RIGHT_HEEL_STRIKE_flag4 = False
                    self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag1 = False
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag1 = False
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag2 = False
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag3 = False
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag4 = False
                    self.LEFT_EXTENSION_flag1 = False
                    self.LEFT_EXTENDED_flag1 = False
                    self.LEFT_LATE_SWING_flag1 = False
                    self.LEFT_HEEL_STRIKE_flag1 = False
                    self.LEFT_HEEL_STRIKE_flag2 = False
                    self.LEFT_HEEL_STRIKE_flag3 = False
                    self.LEFT_HEEL_STRIKE_flag4 = False
                    self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag1 = False
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag1 = False
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag2 = False
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag3 = False
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag4 = False
                    self.RIGHT_EXTENSION_flag1 = False
                    self.RIGHT_EXTENDED_flag1 = False
                    self.RIGHT_LATE_SWING_flag1 = False

                    self.walkingFlag =  0
                    self.turningFlag =  0
                    self.sitStandFlag = 0
                    self.state = State.STANDING_STILL.value
                    #     self.fix_flag = False
                    # else:
                    #     self.fix_flag = True

            else:
                self.wStopCounter = 0


    def stop_turning(self):
        if self.turningFlag == 1:
            self.tEndQue.append(self.thigh_gyl)
            self.TURNING_2_STANDING_STILL_flag4 = len(self.tEndQue) == self.tWS
            if self.TURNING_2_STANDING_STILL_flag4:
                self.TURNING_2_STANDING_STILL_flag5 = all(abs(value) < self.tStopTimuTh for value in self.tEndQue)
                if self.TURNING_2_STANDING_STILL_flag5:
                    # if self.fix_flag == True:
                    self.tEndQue.clear()
                    self.STANDING_STILL_turning_flag = True
                    self.TURNING_START_flag = False
                    self.TURNING_START_flag1 = False
                    self.TURNING_START_flag2 = False
                    self.TURNING_START_flag3 = False
                    self.TURNING_START_flag4 = False
                    self.TURNING_START_flag5 = False
                    self.TURNING_START_flag6 = False
                    self.TURNING_START_flag7 = False
                    self.TURNING_MIDDLE_flag = False
                    self.TURNING_MIDDLE_flag1 = False
                    self.TURNING_MIDDLE_flag2 = False
                    self.TURNING_MIDDLE_flag3 = False
                    self.TURNING_FINAL_flag = False
                    self.TURNING_FINAL_flag1 = False
                    self.TURNING_FINAL_flag2 = False
                    self.TURNING_2_STANDING_STILL_flag1 = False
                    self.TURNING_2_STANDING_STILL_flag2 = False
                    self.TURNING_2_STANDING_STILL_flag3 = False
                    self.TURNING_2_STANDING_STILL_flag4 = False
                    self.TURNING_2_STANDING_STILL_flag5 = False
                    self.turningFlag  =  0
                    self.walkingFlag =  0
                    self.sitStandFlag =  0
                    self.task_turning_flag = False
                    self.state = State.STANDING_STILL.value
                        # self.fix_flag = False
                #     else:
                #         self.fix_flag = True
                #     # print("Turning Force Stop")
                # else:
                #     self.turningFlag = 1

    def stop_sd(self):
        if self.sitStandFlag == 1:
            self.SD_2_STANDING_STILL_flag1 = (self.encR < self.sdStopHTh)
            self.SD_2_STANDING_STILL_flag2 = (self.encL < self.sdStopHTh)
            if self.SD_2_STANDING_STILL_flag1 and self.SD_2_STANDING_STILL_flag2:
                self.sdStopLeftQue.append(self.ml_pos)
                self.sdStopRightQue.append(self.mr_pos)
                self.SD_2_STANDING_STILL_flag3 = len(self.sdStopLeftQue) == self.sdStopWS
                if self.SD_2_STANDING_STILL_flag3:
                    self.SD_2_STANDING_STILL_flag4 = all(valueR < self.sdStopKneeAngTh for valueR in self.sdStopRightQue)
                    self.SD_2_STANDING_STILL_flag5 = all(abs(valueL) < self.sdStopKneeAngTh for valueL in self.sdStopLeftQue)
                    if  self.SD_2_STANDING_STILL_flag4 and self.SD_2_STANDING_STILL_flag5:
                        # if self.fix_flag == True:
                        # print("Standing Still")
                        # self.STANDING_STILL_sit2stand_flag = True
                        self.STANDING_STILL_sit2stand_sd_flag = True
                        self.task_sit2_stand_flag = False
                        self.SITTING_DOWN_START_flag = False
                        self.SITTING_DOWN_START_flag1 = False
                        self.SITTING_DOWN_START_flag2 = False
                        self.SITTING_DOWN_START_flag3 = False
                        self.SITTING_DOWN_START_flag4 = False
                        self.SITTING_DOWN_START_flag5 = False
                        self.SITTING_DOWN_START_flag6 = False
                        self.SITTING_DOWN_START_flag7 = False
                        self.SITTING_DOWN_START_flag8 = False
                        self.SITTING_DOWN_START_flag9 = False
                        self.SITTING_DOWN_START_flag10 = False
                        self.SITTING_DOWN_START_flag11 = False
                        self.SITTING_DOWN_START_flag12 = False
                        self.SITTING_DOWN_START_flag13 = False
                        self.SITTING_DOWN_MIDDLE_flag = False
                        self.SITTING_DOWN_MIDDLE_flag1 = False
                        self.SITTING_DOWN_MIDDLE_flag2 = False
                        self.SITTING_DOWN_MIDDLE_flag3 = False
                        self.SITTING_DOWN_FINAL_flag = False
                        self.SITTING_DOWN_FINAL_flag1 = False
                        self.SITTING_DOWN_FINAL_flag2 = False
                        self.SEATED_flag = False
                        self.SEATED_flag1 = False
                        self.SEATED_flag2 = False
                        self.SEATED_flag3 = False
                        self.SEATED_flag4 = False
                        self.SEATED_flag5 = False
                        self.SEATED_TO_STANDING_UP_flag = False
                        self.SEATED_TO_STANDING_UP_flag1 = False
                        self.SEATED_TO_STANDING_UP_flag2 = False
                        self.SEATED_TO_STANDING_UP_flag3 = False
                        self.SEATED_TO_STANDING_UP_flag4 = False
                        self.STANDING_UP_flag = False
                        self.STANDING_UP_flag1 = False
                        self.SU_2_STANDING_STILL_flag1 = False
                        self.SU_2_STANDING_STILL_flag2 = False
                        self.SU_2_STANDING_STILL_flag3 = False
                        self.SU_2_STANDING_STILL_flag4 = False
                        self.SU_2_STANDING_STILL_flag5 = False
                        self.SD_2_STANDING_STILL_flag1 = False
                        self.SD_2_STANDING_STILL_flag2 = False
                        self.SD_2_STANDING_STILL_flag3 = False
                        self.SD_2_STANDING_STILL_flag4 = False
                        self.SD_2_STANDING_STILL_flag5 = False
                        self.turningFlag  =  0
                        self.walkingFlag =  0
                        self.sitStandFlag =  0
                        self.squatFlag = 0
                        self.state = State.STANDING_STILL.value
                        self.sdStopLeftQue.clear()
                        self.sdStopRightQue.clear()
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True
                    # else:
                    #     self.fix_flag = True
    def stop_squat(self):
        self.SQUAT_2_STANDING_STILL_flag1 = self.encR < self.sdStopHTh
        self.SQUAT_2_STANDING_STILL_flag2 = self.encL < self.sdStopHTh
        if self.SQUAT_2_STANDING_STILL_flag1 and self.SQUAT_2_STANDING_STILL_flag2:
            self.squatStopLeftQue.append(self.ml_pos)
            self.squatStopRightQue.append(self.mr_pos)
            self.SQUAT_2_STANDING_STILL_flag3 = len(self.squatStopLeftQue) == self.sdStopWS
            if self.SQUAT_2_STANDING_STILL_flag3:
                self.SQUAT_2_STANDING_STILL_flag4 = all(valueR < self.sdStopKneeAngTh for valueR in self.squatStopRightQue)
                self.SQUAT_2_STANDING_STILL_flag5 = all(abs(valueL) < self.sdStopKneeAngTh for valueL in self.squatStopLeftQue)
                if self.SQUAT_2_STANDING_STILL_flag4 and self.SQUAT_2_STANDING_STILL_flag5:
                    # if self.fix_flag == True:
                    self.squatStopLeftQue.clear()
                    self.squatStopRightQue.clear()
                    # print("Standing Still")
                    self.SQUAT_DEEP_flag = False
                    self.SQUAT_MIDDLE_flag = False
                    self.SQUAT_START_flag = False
                    self.STANDING_STILL_squat_flag = True
                    self.task_squat_flag = False
                    self.SQUAT_MIDDLE_flag1 = False
                    self.SQUAT_MIDDLE_flag2 = False
                    self.SQUAT_MIDDLE_flag3 = False
                    self.SQUAT_DEEP_flag1 = False
                    self.SQUAT_DEEP_flag2 = False
                    self.SQUAT_2_STANDING_STILL_flag1 = False
                    self.SQUAT_2_STANDING_STILL_flag2 = False
                    self.SQUAT_2_STANDING_STILL_flag3 = False
                    self.SQUAT_2_STANDING_STILL_flag4 = False
                    self.SQUAT_2_STANDING_STILL_flag5 = False
                    self.SQUAT_2_STANDING_STILL_flag = True
                    self.SQUAT_START_flag1 = False
                    self.SQUAT_START_flag2 = False
                    self.SQUAT_START_flag3 = False
                    self.SQUAT_START_flag4 = False
                    self.SQUAT_START_flag5 = False
                    self.SQUAT_START_flag6 = False
                    self.SQUAT_START_flag7 = False
                    self.SQUAT_START_flag8 = False
                    self.SQUAT_START_flag9 = False
                    self.SQUAT_START_flag10 = False
                    self.SQUAT_START_flag11 = False

                    self.turningFlag  =  0
                    self.walkingFlag =  0
                    self.sitStandFlag =  0
                    self.squatFlag = 0

                    self.state = State.STANDING_STILL.value
                    #     self.fix_flag = False
                    # else:
                    #     self.fix_flag = True

    def websocket_lmr_callback(self, web_lmr_msg):
        self.task = web_lmr_msg.task
        self.rfAngLim= web_lmr_msg.rfanglim
        self.lfAngLim = web_lmr_msg.lfanglim
        self.reAngLim = web_lmr_msg.reanglim
        self.leAngLim = web_lmr_msg.leanglim
        self.rfMinAllowAng = web_lmr_msg.rfminallowang
        self.lfMinAllowAng = web_lmr_msg.lfminallowang
        self.wStopKneeAngTh = web_lmr_msg.wstopkneeangth
        self.wStartHipTh = web_lmr_msg.wstarthipth
        self.wStopHipTh = web_lmr_msg.wstophipth
        self.wStartTimuXTh = web_lmr_msg.wstarttimuxth
        self.rlsTimuTh = web_lmr_msg.rlstimuth
        self.rhsHipTh = web_lmr_msg.rhshipth
        self.rhoTimuTh = web_lmr_msg.rhotimuth
        self.rf2etKneeVelTh = web_lmr_msg.rf2etkneevelth
        self.llsTimuTh = web_lmr_msg.llstimuth
        self.lhsHipTh = web_lmr_msg.lhshipth
        self.lhoTimuTh = web_lmr_msg.lhotimuth
        self.lf2etKneeVelTh = web_lmr_msg.lf2etkneevelth
        self.tStartTimuTh = web_lmr_msg.tstarttimuth
        self.tStartBimuTh = web_lmr_msg.tstartbimuth
        self.tMiddleTimuTh = web_lmr_msg.tmiddletimuth
        self.tMiddleBimuTh = web_lmr_msg.tmiddlebimuth
        self.tFinalTimuTh = web_lmr_msg.tfinaltimuth
        self.tStopTimuTh = web_lmr_msg.tstoptimuth
        self.tStopBimuTh = web_lmr_msg.tstopbimuth
        self.sdStartTimuXTh = web_lmr_msg.sdstarttimuxth
        self.sdStartKneeAngTh = web_lmr_msg.sdstartkneeangth
        self.sdStartKneeVelTh = web_lmr_msg.sdstartkneevelth
        self.sdStartHipTh = web_lmr_msg.sdstarthipth
        self.sdStartBimuTh = web_lmr_msg.sdstartbimuth
        self.sdMiddleKneeAngTh = web_lmr_msg.sdmiddlekneeangth
        self.sdFinalKneeAngTh = web_lmr_msg.sdfinalkneeangth
        self.seatedTimuTh = web_lmr_msg.seatedtimuth
        self.seatedAddedKneeAng = web_lmr_msg.seatedaddedkneeang
        self.seated2suMinAllowKneeAng = web_lmr_msg.seated2suminallowkneeang
        self.seated2suBimuTh = web_lmr_msg.seated2subimuth
        self.timeRisePeak = web_lmr_msg.timerisepeak
        self.su2ssKneeAngTh = web_lmr_msg.su2sskneeangth
        self.su2ssKneeVelTh = web_lmr_msg.su2sskneevelth
        self.sdStopKneeAngTh = web_lmr_msg.sdstopkneeangth
        self.sdStopHTh = web_lmr_msg.sdstophth
        self.hsWS = web_lmr_msg.hsws
        self.wStopCounterLim = web_lmr_msg.wstopcounterlim
        self.tWS = web_lmr_msg.tws
        self.stand2sitWS = web_lmr_msg.stand2sitws
        self.seatedWS = web_lmr_msg.seatedws
        self.seated2suWS = web_lmr_msg.seated2suws
        self.su2ssWS = web_lmr_msg.su2ssws
        self.sdStopWS = web_lmr_msg.sdstopws

    def subscript_callback(self, data):
        LMR_msg = LMRdata()
        lmr_web_msg = BoolArray()
        self.can_lmr_time = data.time_can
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
        if (self.current_task != self.task):
            self.task_walk_flag = False
            self.task_squat_flag = False
            self.task_sit2_stand_flag = False
            self.task_turning_flag = False
            self.SQUAT_DEEP_flag = False
            self.SQUAT_MIDDLE_flag = False
            self.SQUAT_START_flag = False
            self.STANDING_UP_flag = False
            self.SEATED_TO_STANDING_UP_flag = False
            self.SEATED_flag = False
            self.SITTING_DOWN_FINAL_flag = False
            self.SITTING_DOWN_MIDDLE_flag = False
            self.SITTING_DOWN_START_flag = False
            self.TURNING_FINAL_flag = False
            self.TURNING_MIDDLE_flag = False
            self.TURNING_START_flag = False
            self.STANDING_STILL_walk_flag = False
            self.STANDING_STILL_turning_flag = False
            # self.STANDING_STILL_sit2stand_flag = False
            self.STANDING_STILL_sit2stand_sd_flag = False
            self.STANDING_STILL_sit2stand_su_flag = False
            self.STANDING_STILL_squat_flag = False
            self.WALKING_START_flag = False
            self.RIGHT_LATE_SWING_flag = False
            self.RIGHT_HEEL_STRIKE_flag = False
            self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag = False
            self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag = False
            self.LEFT_EXTENSION_flag = False
            self.LEFT_EXTENDED_flag = False
            self.LEFT_LATE_SWING_flag = False
            self.LEFT_HEEL_STRIKE_flag = False
            self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag = False
            self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag = False
            self.RIGHT_EXTENSION_flag = False
            self.RIGHT_EXTENDED_flag = False

            self.SQUAT_START_flag1 = False
            self.SQUAT_START_flag2 = False
            self.SQUAT_START_flag3 = False
            self.SQUAT_START_flag4 = False
            self.SQUAT_START_flag5 = False
            self.SQUAT_START_flag6 = False
            self.SQUAT_START_flag7 = False
            self.SQUAT_START_flag8 = False
            self.SQUAT_START_flag9 = False
            self.SQUAT_START_flag10 = False
            self.SQUAT_START_flag11 = False
            self.SQUAT_MIDDLE_flag1 = False
            self.SQUAT_MIDDLE_flag2 = False
            self.SQUAT_MIDDLE_flag3 = False
            self.SQUAT_DEEP_flag1 = False
            self.SQUAT_DEEP_flag2 = False
            self.SQUAT_2_STANDING_STILL_flag1 = False
            self.SQUAT_2_STANDING_STILL_flag2 = False
            self.SQUAT_2_STANDING_STILL_flag3 = False
            # TURNING
            self.TURNING_START_flag1 = False
            self.TURNING_START_flag2 = False
            self.TURNING_START_flag3 = False
            self.TURNING_START_flag4 = False
            self.TURNING_START_flag5 = False
            self.TURNING_START_flag6 = False
            self.TURNING_START_flag7 = False
            self.TURNING_MIDDLE_flag1 = False
            self.TURNING_MIDDLE_flag2 = False
            self.TURNING_MIDDLE_flag3 = False
            self.TURNING_FINAL_flag1 = False
            self.TURNING_FINAL_flag2 = False
            self.TURNING_2_STANDING_STILL_flag1 = False
            self.TURNING_2_STANDING_STILL_flag2 = False
            self.TURNING_2_STANDING_STILL_flag3 = False
            self.TURNING_2_STANDING_STILL_flag4 = False
            self.TURNING_2_STANDING_STILL_flag5 = False
            # WALK
            self.WALKING_START_flag1 = False
            self.WALKING_START_flag2 = False
            self.WALKING_START_flag3 = False
            self.WALKING_START_flag4 = False
            self.WALKING_START_flag5 = False
            self.WALKING_START_flag6 = False
            self.WALKING_START_flag7 = False
            self.RIGHT_LATE_SWING_flag1 = False
            self.RIGHT_LATE_SWING_flag2 = False
            self.RIGHT_HEEL_STRIKE_flag1 = False
            self.RIGHT_HEEL_STRIKE_flag2 = False
            self.RIGHT_HEEL_STRIKE_flag3 = False
            self.RIGHT_HEEL_STRIKE_flag4 = False
            self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag1 = False
            self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag1 = False
            self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag2 = False
            self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag3 = False
            self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag4 = False
            self.LEFT_EXTENSION_flag1 = False
            self.LEFT_EXTENDED_flag1 = False
            self.LEFT_LATE_SWING_flag1 = False
            self.LEFT_HEEL_STRIKE_flag1 = False
            self.LEFT_HEEL_STRIKE_flag2 = False
            self.LEFT_HEEL_STRIKE_flag3 = False
            self.LEFT_HEEL_STRIKE_flag4 = False
            self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag1 = False
            self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag1 = False
            self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag2 = False
            self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag3 = False
            self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag4 = False
            self.RIGHT_EXTENSION_flag1 = False
            self.RIGHT_EXTENDED_flag1 = False
            self.RIGHT_LATE_SWING_flag1 = False
            # SIT2STAND
            self.SITTING_DOWN_START_flag1 = False
            self.SITTING_DOWN_START_flag2 = False
            self.SITTING_DOWN_START_flag3 = False
            self.SITTING_DOWN_START_flag4 = False
            self.SITTING_DOWN_START_flag5 = False
            self.SITTING_DOWN_START_flag6 = False
            self.SITTING_DOWN_START_flag7 = False
            self.SITTING_DOWN_START_flag8 = False
            self.SITTING_DOWN_START_flag9 = False
            self.SITTING_DOWN_START_flag10 = False
            self.SITTING_DOWN_START_flag11 = False
            self.SITTING_DOWN_START_flag12 = False
            self.SITTING_DOWN_START_flag13 = False
            self.SITTING_DOWN_MIDDLE_flag1 = False
            self.SITTING_DOWN_MIDDLE_flag2 = False
            self.SITTING_DOWN_MIDDLE_flag3 = False
            self.SITTING_DOWN_FINAL_flag1 = False
            self.SITTING_DOWN_FINAL_flag2 = False
            self.SEATED_flag1 = False
            self.SEATED_flag2 = False
            self.SEATED_flag3 = False
            self.SEATED_flag4 = False
            self.SEATED_flag5 = False
            self.SEATED_TO_STANDING_UP_flag1 = False
            self.SEATED_TO_STANDING_UP_flag2 = False
            self.SEATED_TO_STANDING_UP_flag3 = False
            self.SEATED_TO_STANDING_UP_flag4 = False
            self.STANDING_UP_flag1 = False
            self.SU_2_STANDING_STILL_flag1 = False
            self.SU_2_STANDING_STILL_flag2 = False
            self.SU_2_STANDING_STILL_flag3 = False
            self.SU_2_STANDING_STILL_flag4 = False
            self.SU_2_STANDING_STILL_flag5 = False
            self.SD_2_STANDING_STILL_flag1 = False
            self.SD_2_STANDING_STILL_flag2 = False
            self.SD_2_STANDING_STILL_flag3 = False
            self.SD_2_STANDING_STILL_flag4 = False
            self.SD_2_STANDING_STILL_flag5 = False
            self.WLAKING_2_STANDING_STILL_flag1 = False
            self.WLAKING_2_STANDING_STILL_flag2 = False
            self.WLAKING_2_STANDING_STILL_flag3 = False
            self.WLAKING_2_STANDING_STILL_flag4 = False

        if (self.task == Task.ZERO.value):
            self.current_task = self.task
            self.task_walk_flag = False
            self.task_squat_flag = False
            self.task_sit2_stand_flag = False
            self.task_turning_flag = False
            self.state = State.STANDING_STILL.value
        if (self.task == Task.SQUAT.value):
            self.current_task = self.task
            self.task_squat_flag = True
            if self.state == State.STANDING_STILL.value:
                if not self.ssFlag:
                    self.ssRightKneeAng, self.ssLeftKneeAng = self.mr_pos, self.ml_pos
                    self.squatFlag = 0
                    # print("STANDING_STILL")
                    self.ssFlag = True
            self.SQUAT_START_flag1 = (self.squatFlag == 0)
            self.SQUAT_START_flag2 = (self.state == State.STANDING_STILL.value)
            self.SQUAT_START_flag3 = (self.thigh_gzr * self.thigh_gzl <= self.sdStartTimuXTh)
            self.SQUAT_START_flag4 = (self.mr_pos >= self.sdStartKneeAngTh)
            self.SQUAT_START_flag5 = (abs(self.ml_pos) >= self.sdStartKneeAngTh)
            self.SQUAT_START_flag6 = (self.mr_vel > self.sdStartKneeVelTh)
            self.SQUAT_START_flag7 = (self.ml_vel < self.sdStartKneeVelTh)
            self.SQUAT_START_flag8 = (self.encR >= self.sdStartHipTh)
            self.SQUAT_START_flag9 = (self.encL >= self.sdStartHipTh)
            if ( self.SQUAT_START_flag1 and self.SQUAT_START_flag2 and self.SQUAT_START_flag3 and self.SQUAT_START_flag4 and self.SQUAT_START_flag5 and self.SQUAT_START_flag6 and self.SQUAT_START_flag7 and self.SQUAT_START_flag8 and self.SQUAT_START_flag9):
                # self.sdStartQue.append(self.back_gx)
                # self.SQUAT_START_flag10 = (len(self.sdStartQue)== self.stand2sitWS)
                self.SQUAT_START_flag10 = True
                if self.SQUAT_START_flag10:
                    # self.SQUAT_START_flag11 = all(value < self.sdStartBimuTh for value in self.sdStartQue)
                    self.SQUAT_START_flag11 = True
                    if self.SQUAT_START_flag11:
                        # if self.fix_flag == True:
                            # print("Squat-Start")
                        self.squatFlag = 1
                        self.SQUAT_2_STANDING_STILL_flag = False
                        self.SQUAT_START_flag = True
                        self.STANDING_STILL_walk_flag = False
                        self.STANDING_STILL_turning_flag = False
                        self.STANDING_STILL_squat_flag = False
                        self.STANDING_STILL_sit2stand_flag = False
                        self.STANDING_STILL_sit2stand_sd_flag = False
                        self.STANDING_STILL_sit2stand_su_flag = False

                        self.state = State.SQUAT_START.value
                        self.sdStartQue.clear()
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

            if  self.squatFlag == 1:
                if self.state == State.SQUAT_START.value:
                    self.SQUAT_START_flag1 = False
                    self.SQUAT_START_flag2 = False
                    self.SQUAT_START_flag3 = False
                    self.SQUAT_START_flag4 = False
                    self.SQUAT_START_flag5 = False
                    self.SQUAT_START_flag6 = False
                    self.SQUAT_START_flag7 = False
                    self.SQUAT_START_flag8 = False
                    self.SQUAT_START_flag9 = False
                    self.SQUAT_START_flag10 = False
                    self.SQUAT_START_flag11 = False
                    self.sdMiddleLeftQue.append(self.ml_pos)
                    self.sdMiddleRightQue.append(self.mr_pos)
                    self.SQUAT_MIDDLE_flag1 = len(self.sdMiddleLeftQue) == self.stand2sitWS
                    if self.SQUAT_MIDDLE_flag1:
                        self.SQUAT_MIDDLE_flag2 = all(valueR >= self.sdMiddleKneeAngTh for valueR in self.sdMiddleRightQue)
                        self.SQUAT_MIDDLE_flag3 = all(abs(valueL) >= self.sdMiddleKneeAngTh for valueL in self.sdMiddleLeftQue)
                        if  self.SQUAT_MIDDLE_flag2 and self.SQUAT_MIDDLE_flag3:
                            # if self.fix_flag == True:
                            # print("Squat-Middle")
                            self.SQUAT_START_flag = False
                            self.SQUAT_MIDDLE_flag = True

                            self.state = State.SQUAT_MIDDLE.value
                            self.sdMiddleLeftQue.clear()
                            self.sdMiddleRightQue.clear()
                            #     self.fix_flag = False
                            # else:
                            #     self.fix_flag = True
                elif self.state == State.SQUAT_MIDDLE.value:
                    self.SQUAT_MIDDLE_flag1 = False
                    self.SQUAT_MIDDLE_flag2 = False
                    self.SQUAT_MIDDLE_flag3 = False
                    self.SQUAT_DEEP_flag1 = (self.mr_pos > self.sdFinalKneeAngTh)
                    self.SQUAT_DEEP_flag2 = (abs(self.ml_pos) > self.sdFinalKneeAngTh)
                    if  self.SQUAT_DEEP_flag1 and self.SQUAT_DEEP_flag2:
                        # if self.fix_flag == True:
                            # print("Squat-Deep")
                        self.SQUAT_MIDDLE_flag = False
                        self.SQUAT_DEEP_flag = True

                        self.state = State.SQUAT_DEEP.value
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True
                elif self.state == State.SQUAT_DEEP.value:
                    self.SQUAT_DEEP_flag1 = False
                    self.SQUAT_DEEP_flag2 = False

                self.stop_squat()

        # if (self.task == Task.AUTOMATIC.value and self.state == State.STANDING_STILL.value):
        if (self.task == Task.AUTOMATIC.value):
            self.current_task = self.task
            if self.state == State.STANDING_STILL.value and self.i == 0:
                if not self.ssFlag:
                    self.ssRightKneeAng, self.ssLeftKneeAng = self.mr_pos, self.ml_pos
                    self.walkingFlag = 0
                    self.turningFlag = 0
                    self.sitStandFlag = 0
                    # print("STANDING_STILL")
                    # print(f"Total Stops: {self.totalStops}")
                    # if self.totalStops > 0:
                    #     self.showLastElapsedTime  = self.timePassed / 60.0
                    #     self.showLastCadence = self.totalCadence[-1]
                    #     self.showLastVel = self.totalVel[-1]
                    #     self.showLastSteps = self.totalSteps[-1]
                    #     self.showLastDist = self.totalDist[-1]
                    self.ssFlag = True
                # if self.totalStops > 0:
                #     pass
                    # print("\n\n")
                    # print(f"Elapsed time is {self.timePassed} seconds.\n")
                    # print(f"Elapsed time is {self.showLastElapsedTime} minutes.\n")
                    # print(f"Cadence is {self.showLastCadence} steps/min.\n")
                    # print(f"Average Velocity is {self.showLastVel} m/s.\n")
                    # print(f"Number of steps:{self.showLastSteps}\n")
                    # print(f"Distance is {self.showLastDist} meters.\n")
                    # print("\n\n")

            ############################################################ Turning ####################################################################
            self.TURNING_START_flag1 = (abs(self.thigh_gyr) > self.tStartTimuTh)
            self.TURNING_START_flag2 = (abs(self.thigh_gyl) > self.tStartTimuTh)
            self.TURNING_START_flag3 = (abs(self.back_gy) > self.tStartBimuTh)
            self.TURNING_START_flag4 = (self.walkingFlag == 0)
            self.TURNING_START_flag5 = (self.turningFlag ==  0)
            self.TURNING_START_flag6 = (self.sitStandFlag == 0)
            self.TURNING_START_flag7 = (self.state == State.STANDING_STILL.value)
            if  self.TURNING_START_flag5 and self.TURNING_START_flag4 and self.TURNING_START_flag6 and self.TURNING_START_flag7 and ( self.TURNING_START_flag2 or self.TURNING_START_flag1) and self.TURNING_START_flag3:
                # if self.fix_flag == True:
                self.ssFlag = False
                self.turningFlag = 1
                # self.WLAKING_2_STANDING_STILL_flag = False
                self.STANDING_STILL_walk_flag = False
                self.TURNING_START_flag = True
                self.STANDING_STILL_walk_flag = False
                self.STANDING_STILL_turning_flag = False
                self.STANDING_STILL_squat_flag = False
                # self.STANDING_STILL_sit2stand_flag = False
                self.STANDING_STILL_sit2stand_sd_flag = False
                self.STANDING_STILL_sit2stand_su_flag = False
                self.task_turning_flag = True
                self.state = State.TURNING_START.value

                #     self.fix_flag = False
                # else:
                #     self.fix_flag = True

                # print("Turning-Start")

            if self.turningFlag == 1 and self.walkingFlag == 0 and self.sitStandFlag == 0:

                if self.state == State.TURNING_START.value:
                    self.TURNING_START_flag1 = False
                    self.TURNING_START_flag2 = False
                    self.TURNING_START_flag3 = False
                    self.TURNING_START_flag4 = False
                    self.TURNING_START_flag5 = False
                    self.TURNING_START_flag6 = False
                    self.TURNING_START_flag7 = False
                    self.TURNING_MIDDLE_flag1 = (abs(self.thigh_gyr) > self.tMiddleTimuTh)
                    self.TURNING_MIDDLE_flag2 = (abs(self.thigh_gyl) > self.tMiddleTimuTh)
                    self.TURNING_MIDDLE_flag3 = (abs(self.back_gy) > self.tMiddleBimuTh)
                    # print("Turning-Start")
                    if  (self.TURNING_MIDDLE_flag2 or self.TURNING_MIDDLE_flag1) and self.TURNING_MIDDLE_flag3:
                        # if self.fix_flag == True:
                        self.TURNING_START_flag = False
                        self.TURNING_MIDDLE_flag = True

                        self.state= State.TURNING_MIDDLE.value
                            # print("Turning-Middle")
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.TURNING_MIDDLE.value:
                    self.TURNING_MIDDLE_flag1 = False
                    self.TURNING_MIDDLE_flag2 = False
                    self.TURNING_MIDDLE_flag3 = False
                    # print("Turning-Middle")
                    self.TURNING_FINAL_flag1 = (abs(self.thigh_gyr) > self.tFinalTimuTh)
                    self.TURNING_FINAL_flag2 = (abs(self.thigh_gyl) > self.tFinalTimuTh)
                    if self.TURNING_FINAL_flag2 or self.TURNING_FINAL_flag1:
                        # if self.fix_flag == True:
                        self.TURNING_MIDDLE_flag = False
                        self.TURNING_FINAL_flag = True

                        self.state = State.TURNING_FINAL.value
                            # print("Turning-Final")
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.TURNING_FINAL.value:
                    self.TURNING_FINAL_flag1 = False
                    self.TURNING_FINAL_flag2 = False
                    # print("Turning-Final")
                    self.TURNING_2_STANDING_STILL_flag1 = (abs(self.thigh_gyr) < self.tStopTimuTh)
                    self.TURNING_2_STANDING_STILL_flag2 = (abs(self.thigh_gyl) < self.tStopTimuTh)
                    self.TURNING_2_STANDING_STILL_flag3 = (abs(self.back_gy) < self.tStopBimuTh)
                    if  (self.TURNING_2_STANDING_STILL_flag1 or self.TURNING_2_STANDING_STILL_flag2) and self.TURNING_2_STANDING_STILL_flag3:
                        # if self.fix_flag == True:
                        self.TURNING_FINAL_flag = False
                        self.STANDING_STILL_turning_flag = True
                        self.TURNING_2_STANDING_STILL_flag1 = False
                        self.TURNING_2_STANDING_STILL_flag2 = False
                        self.TURNING_2_STANDING_STILL_flag3 = False
                        self.TURNING_2_STANDING_STILL_flag4 = False
                        self.TURNING_2_STANDING_STILL_flag5 = False
                        self.turningFlag  = 0
                        self.walkingFlag = 0
                        self.sitStandFlag = 0
                        self.task_turning_flag = False
                        self.state = State.STANDING_STILL.value
                            # print("Turning Stop")
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                self.stop_turning()

            ############################################################ Stand2Sit and Sit2Stand ####################################################################
            self.SITTING_DOWN_START_flag1 = (self.thigh_gzr * self.thigh_gzl <= self.sdStartTimuXTh)
            self.SITTING_DOWN_START_flag2 = (self.mr_pos >= self.sdStartKneeAngTh)
            self.SITTING_DOWN_START_flag3 = (abs(self.ml_pos) >= self.sdStartKneeAngTh)
            self.SITTING_DOWN_START_flag4 = (self.mr_vel > self.sdStartKneeVelTh)
            self.SITTING_DOWN_START_flag5 = (self.ml_vel < self.sdStartKneeVelTh)
            self.SITTING_DOWN_START_flag6 = (self.encR >= self.sdStartHipTh)
            self.SITTING_DOWN_START_flag7 = (self.encL >= self.sdStartHipTh)
            self.SITTING_DOWN_START_flag8 = (self.walkingFlag == 0)
            self.SITTING_DOWN_START_flag9 = (self.turningFlag == 0)
            self.SITTING_DOWN_START_flag10 = (self.sitStandFlag == 0)
            self.SITTING_DOWN_START_flag11 = (self.state == State.STANDING_STILL.value)


            if (self.SITTING_DOWN_START_flag8 and self.SITTING_DOWN_START_flag9 and self.SITTING_DOWN_START_flag10 and  self.SITTING_DOWN_START_flag11 and self.SITTING_DOWN_START_flag1 and self.SITTING_DOWN_START_flag2 and self.SITTING_DOWN_START_flag3 and self.SITTING_DOWN_START_flag4 and self.SITTING_DOWN_START_flag5 and self.SITTING_DOWN_START_flag6 and self.SITTING_DOWN_START_flag7):
                # self.sdStartQue.append(self.back_gx)
                # self.SITTING_DOWN_START_flag12 = len(self.sdStartQue)== self.stand2sitWS
                self.SITTING_DOWN_START_flag12 = True

                if self.SITTING_DOWN_START_flag12:
                    # self.SITTING_DOWN_START_flag13 = all(value < self.sdStartBimuTh for value in self.sdStartQue)
                    self.SITTING_DOWN_START_flag13 = True

                    if self.SITTING_DOWN_START_flag13:
                        # if self.fix_flag == True:
                            # print("Sitting-Down-Start")
                        self.sitStandFlag = 1
                        # self.WLAKING_2_STANDING_STILL_flag = False
                        self.SITTING_DOWN_START_flag = True
                        self.STANDING_STILL_walk_flag = False
                        self.STANDING_STILL_turning_flag = False
                        self.STANDING_STILL_squat_flag = False
                        # self.STANDING_STILL_sit2stand_flag = False
                        self.STANDING_STILL_sit2stand_sd_flag = False
                        self.STANDING_STILL_sit2stand_su_flag = False
                        self.task_sit2_stand_flag = True
                        # self.SITTING_DOWN_START_flag12 = False
                        # self.SITTING_DOWN_START_flag13 = False
                        self.state = State.SITTING_DOWN_START.value
                        self.sdStartQue.clear()
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

            if self.sitStandFlag == 1 and self.walkingFlag == 0 and self.turningFlag == 0:

                if self.state == State.SITTING_DOWN_START.value:
                    self.sdMiddleLeftQue.append(self.ml_pos)
                    self.sdMiddleRightQue.append(self.mr_pos)
                    self.SITTING_DOWN_MIDDLE_flag1 = len(self.sdMiddleLeftQue) == self.stand2sitWS
                    if len(self.sdMiddleLeftQue) == self.stand2sitWS:
                        self.SITTING_DOWN_MIDDLE_flag2 = all(valueR >= self.sdMiddleKneeAngTh for valueR in self.sdMiddleRightQue)
                        self.SITTING_DOWN_MIDDLE_flag3 = all(abs(valueL) >= self.sdMiddleKneeAngTh for valueL in self.sdMiddleLeftQue)
                        if  self.SITTING_DOWN_MIDDLE_flag2 and self.SITTING_DOWN_MIDDLE_flag3 :
                            # if self.fix_flag == True:
                            # print("Sitting-Down-Middle")
                            self.SITTING_DOWN_START_flag = False
                            self.SITTING_DOWN_MIDDLE_flag = True

                            self.state = State.SITTING_DOWN_MIDDLE.value
                            self.sdMiddleLeftQue.clear()
                            self.sdMiddleRightQue.clear()
                            #     self.fix_flag = False
                            # else:
                            #     self.fix_flag = True

                elif self.state == State.SITTING_DOWN_MIDDLE.value:
                    self.SITTING_DOWN_MIDDLE_flag1 = False
                    self.SITTING_DOWN_MIDDLE_flag2 = False
                    self.SITTING_DOWN_MIDDLE_flag3 = False
                    self.SITTING_DOWN_FINAL_flag1 = (self.mr_pos > self.sdFinalKneeAngTh)
                    self.SITTING_DOWN_FINAL_flag2 = (abs(self.ml_pos) > self.sdFinalKneeAngTh)
                    if  self.SITTING_DOWN_FINAL_flag1 and self.SITTING_DOWN_FINAL_flag2:
                        # if self.fix_flag == True:
                        self.sitPeakTorque = self.sitTorqueProfile[int(abs(self.mr_pos))]
                        self.SITTING_DOWN_MIDDLE_flag = False
                        self.SITTING_DOWN_FINAL_flag = True

                        self.state = State.SITTING_DOWN_FINAL.value
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.SITTING_DOWN_FINAL.value:
                    self.SITTING_DOWN_FINAL_flag1 = False
                    self.SITTING_DOWN_FINAL_flag2 = False
                    # print("Sitting-Down-Final")
                    self.seatedRQue.append(abs(self.thigh_gzr))
                    self.seatedLQue.append(abs(self.thigh_gzl))
                    self.SEATED_flag1 = (len(self.seatedRQue) == self.seatedWS)
                    if self.SEATED_flag1:
                        self.SEATED_flag2 = all(valueR < self.seatedTimuTh for valueR in self.seatedRQue)
                        self.SEATED_flag3 = all(valueL < self.seatedTimuTh for valueL in self.seatedLQue)
                        if self.SEATED_flag2 and self.SEATED_flag3:
                            # if self.fix_flag == True:
                            self.SITTING_DOWN_FINAL_flag = False
                            self.SEATED_flag = True

                            self.state=State.SEATED.value
                            self.seatedRQue.clear()
                            self.seatedLQue.clear()
                            #     self.fix_flag = False
                            # else:
                            #     self.fix_flag = True

                    self.SEATED_flag4 = (self.mr_pos > self.sdFinalKneeAngTh + self.seatedAddedKneeAng)
                    self.SEATED_flag5 = (abs(self.ml_pos) > self.sdFinalKneeAngTh + self.seatedAddedKneeAng)
                    if self.SEATED_flag4 and self.SEATED_flag5:
                        # if self.fix_flag == True:
                        self.SITTING_DOWN_FINAL_flag = False
                        self.SEATED_flag = True
                        self.state = State.SEATED.value
                        self.seatedRQue.clear()
                        self.seatedLQue.clear()
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.SEATED.value:
                    self.SEATED_flag1 = False
                    self.SEATED_flag2 = False
                    self.SEATED_flag3 = False
                    self.SEATED_flag4 = False
                    self.SEATED_flag5 = False
                    self.ssFlag = False
                    # print("Seated")
                    self.SEATED_TO_STANDING_UP_flag1 = (self.mr_pos > self.seated2suMinAllowKneeAng)
                    self.SEATED_TO_STANDING_UP_flag2 = (abs(self.ml_pos) > self.seated2suMinAllowKneeAng)
                    if self.SEATED_TO_STANDING_UP_flag1 and self.SEATED_TO_STANDING_UP_flag2:
                        self.seated2suQue.append(self.back_gx)
                        self.SEATED_TO_STANDING_UP_flag3 = len(self.seated2suQue) == self.seated2suWS
                        if self.SEATED_TO_STANDING_UP_flag3:
                            self.SEATED_TO_STANDING_UP_flag4 = all(value < self.seated2suBimuTh for value in self.seated2suQue)
                            if self.SEATED_TO_STANDING_UP_flag4:
                                # if self.fix_flag == True:
                                self.seated2suQue.clear()
                                self.SEATED_flag = False
                                self.SEATED_TO_STANDING_UP_flag = True

                                self.seatedKneeAng = self.mr_pos
                                self.standPeakTorque = self.standTorqueProfile[int(abs(self.seatedKneeAng))]
                                self.tictac = 0
                                self.state = State.SEATED_TO_STANDING_UP.value
                                #     self.fix_flag = False
                                # else:
                                #     self.fix_flag = True
                elif self.state == State.SEATED_TO_STANDING_UP.value:
                    self.SEATED_TO_STANDING_UP_flag1 = False
                    self.SEATED_TO_STANDING_UP_flag2 = False
                    self.SEATED_TO_STANDING_UP_flag3 = False
                    self.SEATED_TO_STANDING_UP_flag4 = False
                    # print("Seated to Standing-Up")
                    if self.tictac == 0:
                        self.tictac = 1
                        self.startTime = time.time()
                    elif self.tictac == 1:
                        self.elapsedTime = time.time() - self.startTime
                        self.STANDING_UP_flag1 = (self.elapsedTime > self.timeRisePeak)
                        if self.STANDING_UP_flag1:
                            # if self.fix_flag == True:
                            self.SEATED_TO_STANDING_UP_flag = False
                            self.STANDING_UP_flag = True

                            self.elapsedTime = 0.0
                            self.state = State.STANDING_UP.value
                            #     self.fix_flag = False
                            # else:
                            #     self.fix_flag = True

                elif self.state == State.STANDING_UP.value:
                    self.STANDING_UP_flag1 = False
                    # print(f"self.su2ssKneeAngTh = {self.su2ssKneeAngTh}")
                    # print(f"self.su2ssRQue = {self.su2ssRQue}")
                    # print(f"self.su2ssKneeVelTh = {self.su2ssKneeVelTh}")
                    # print("Standing Up")
                    self.SU_2_STANDING_STILL_flag1 = (self.mr_pos < self.su2ssKneeAngTh)
                    self.SU_2_STANDING_STILL_flag2 = (abs(self.ml_pos) < self.su2ssKneeAngTh)
                    if self.SU_2_STANDING_STILL_flag1 and self.SU_2_STANDING_STILL_flag2:
                        self.su2ssRQue.append(self.mr_vel)
                        self.su2ssLQue.append(self.ml_vel)
                        self.SU_2_STANDING_STILL_flag3 = len(self.su2ssRQue) == self.su2ssWS
                        if self.SU_2_STANDING_STILL_flag3:
                            self.SU_2_STANDING_STILL_flag4 = all(abs(valueR) < self.su2ssKneeVelTh for valueR in self.su2ssRQue)
                            self.SU_2_STANDING_STILL_flag5 = all(abs(valueL) < self.su2ssKneeVelTh for valueL in self.su2ssLQue)
                            if self.SU_2_STANDING_STILL_flag4 and self.SU_2_STANDING_STILL_flag5:
                                # if self.fix_flag == True:
                                self.su2ssRQue.clear()
                                self.su2ssLQue.clear()
                                # self.STANDING_STILL_sit2stand_flag = True
                                self.STANDING_STILL_sit2stand_su_flag = True
                                self.STANDING_UP_flag = False
                                self.task_sit2_stand_flag = False
                                self.SU_2_STANDING_STILL_flag1 = False
                                self.SU_2_STANDING_STILL_flag2 = False
                                self.SU_2_STANDING_STILL_flag3 = False
                                self.SU_2_STANDING_STILL_flag4 = False
                                self.SU_2_STANDING_STILL_flag5 = False
                                self.SD_2_STANDING_STILL_flag1 = False
                                self.SD_2_STANDING_STILL_flag2 = False
                                self.SD_2_STANDING_STILL_flag3 = False
                                self.SD_2_STANDING_STILL_flag4 = False
                                self.SD_2_STANDING_STILL_flag5 = False
                                self.sitStandFlag = 0
                                self.walkingFlag = 0
                                self.turningFlag = 0
                                self.state = State.STANDING_STILL.value
                                #     self.fix_flag = False
                                # else:
                                #     self.fix_flag = True
                self.stop_sd()

            ############################################################ Walking ####################################################################
            self.WALKING_START_flag1 = (self.encR > self.wStartHipTh)
            self.WALKING_START_flag2 = (abs(self.encR - self.encL)  > self.wStartHipTh)
            self.WALKING_START_flag3 = (self.thigh_gzl * self.thigh_gzr >= self.wStartTimuXTh)
            self.WALKING_START_flag4 = (self.walkingFlag == 0)
            self.WALKING_START_flag5 = (self.turningFlag == 0)
            self.WALKING_START_flag6 = (self.sitStandFlag ==  0)
            self.WALKING_START_flag7 = (self.state == State.STANDING_STILL.value)

            if  self.WALKING_START_flag4 and self.WALKING_START_flag5 and self.WALKING_START_flag6 and self.WALKING_START_flag7 and self.WALKING_START_flag2 and self.WALKING_START_flag1 and self.WALKING_START_flag3:
                # if self.fix_flag == True:
                self.ssFlag = False
                self.walkingFlag = 1
                # self.WLAKING_2_STANDING_STILL_flag = False
                self.STANDING_STILL_walk_flag = False
                self.STANDING_STILL_turning_flag = False
                self.STANDING_STILL_squat_flag = False
                # self.STANDING_STILL_sit2stand_flag = False
                self.STANDING_STILL_sit2stand_sd_flag = False
                self.STANDING_STILL_sit2stand_su_flag = False
                self.WALKING_START_flag = True
                self.task_walk_flag = True
                self.startingTime = self.listenTime
                self.j = 1
                self.state = State.WALKING_START.value
                # print("right leg is moving for the first time and walking has been started !!!")
                #     self.fix_flag = False
                # else:
                #     self.fix_flag = True

            if self.walkingFlag == 1 and self.turningFlag == 0 and self.sitStandFlag == 0:

                if self.state == State.WALKING_START.value and (self.i == 0):
                    ########### state 1
                    self.RIGHT_LATE_SWING_flag1 = (self.encR <= self.wStartHipTh)
                    self.RIGHT_LATE_SWING_flag2 = (self.thigh_gzr <= self.rlsTimuTh)
                    if (self.RIGHT_LATE_SWING_flag2):
                        # if self.fix_flag == True:
                        self.WALKING_START_flag = False
                        self.RIGHT_LATE_SWING_flag  = True

                        self.i =1
                        self.state = State.RIGHT_LATE_SWING.value
                        # self.fix_flag = False
                        # print("right leg is moving for the first time and walking has been started !!!")
                        # else:
                        #     self.fix_flag = True
                    else:
                        pass

                elif self.state == State.RIGHT_LATE_SWING.value:
                    self.RIGHT_LATE_SWING_flag1 = False
                    self.RIGHT_LATE_SWING_flag2 = False
                    ########### state 2
                    self.RIGHT_HEEL_STRIKE_flag1 = (self.thigh_gzr <= self.rlsTimuTh)
                    self.RIGHT_HEEL_STRIKE_flag2 = (self.encR > self.rhsHipTh)
                    if (self.RIGHT_HEEL_STRIKE_flag1 and self.RIGHT_HEEL_STRIKE_flag2):
                        # print("right leg is between late swing and heel strike and left leg is in stance")
                        self.hsQue.append(self.mr_pos)
                        self.RIGHT_HEEL_STRIKE_flag3 = len(self.hsQue) == self.hsWS
                        if self.RIGHT_HEEL_STRIKE_flag3:
                            self.RIGHT_HEEL_STRIKE_flag4 = all(value >= self.hsQue[2] for value in self.hsQue)
                            if self.RIGHT_HEEL_STRIKE_flag4:
                                self.RIGHT_LATE_SWING_flag  = False
                                self.RIGHT_HEEL_STRIKE_flag = True

                                self.state = State.RIGHT_HEEL_STRIKE.value
                                self.hsQue.clear()
                                self.rhsKneeAng = self.mr_pos
                                self.stepCount += 1
                                self.rightStepDist = ( self.thighLen*sin(radians(self.encR)) + self.shankLen*sin(radians(self.encR)-radians(self.mr_pos)) ) + ( abs(self.thighLen*sin(radians(self.encL))) + abs(self.shankLen*sin(radians(self.encL)+radians(self.ml_pos))) )
                                self.overallDist += self.rightStepDist

                elif self.state == State.RIGHT_HEEL_STRIKE.value:
                    ########### state 3
                    self.RIGHT_HEEL_STRIKE_flag1 = False
                    self.RIGHT_HEEL_STRIKE_flag2 = False
                    self.RIGHT_HEEL_STRIKE_flag3 = False
                    self.RIGHT_HEEL_STRIKE_flag4 = False
                    self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag1 = (self.thigh_gzl <= self.lhoTimuTh)
                    if not self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag1:
                        # print("Both right and left legs are between heel strike and foot off")
                        pass
                    else:
                        # if self.fix_flag == True:
                        self.RIGHT_HEEL_STRIKE_flag = False
                        self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag = True

                        self.state = State.LEFT_HEEL_OFF_TO_MAX_FLEXION.value
                        self.lhoKneeAng = self.ml_pos
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.LEFT_HEEL_OFF_TO_MAX_FLEXION.value:
                    self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag1 = False
                    # self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag1 = False
                    ########### state 4
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag1 = (self.ml_pos <= (self.lfAngLim))
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag2 = (self.ml_pos>(self.lfAngLim))
                    if self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag2:
                        # print("right leg is between heel strike and foot off and left leg is between foot off and flexed")
                        self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag3 = (self.ml_pos <= self.lfMinAllowAng + self.lhoKneeAng)
                        self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag4 = (self.ml_vel >= self.lf2etKneeVelTh)
                        if (self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag3 and self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag4):
                            # if self.fix_flag == True:
                            self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag = True
                            self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag = False

                            self.state = State.LEFT_FLEXION_TO_EXTENSION_TRANSITION.value
                            #     self.fix_flag = False
                            # else:
                            #     self.fix_flag = True
                    else:
                        # if  self.fix_flag == True:
                        self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag = True
                        self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag = False
                        self.state = State.LEFT_FLEXION_TO_EXTENSION_TRANSITION.value
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True


                elif self.state == State.LEFT_FLEXION_TO_EXTENSION_TRANSITION.value:
                    ########### state 5
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag1 = False
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag2 = False
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag3 = False
                    self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag4 = False
                    self.LEFT_EXTENSION_flag1 = (self.ml_vel > self.lf2etKneeVelTh)
                    if not self.LEFT_EXTENSION_flag1:
                        # print("Left leg is in transition between flexion and extension")
                        pass
                    else:
                        # if self.fix_flag == True:
                        self.state = State.LEFT_EXTENSION.value
                        self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag = False
                        self.LEFT_EXTENSION_flag = True
                        self.lffKneeAng = self.ml_pos
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.LEFT_EXTENSION.value:
                    self.LEFT_EXTENSION_flag1 = False
                    ########### state 6
                    self.LEFT_EXTENDED_flag1 = (self.ml_pos >= (self.leAngLim))
                    if not self.LEFT_EXTENDED_flag1:
                        # print("right leg is between heel strike and foot off and left leg is between flexed and extended")
                        pass
                    else:
                        # if self.fix_flag == True:
                        self.LEFT_EXTENSION_flag = False
                        self.LEFT_EXTENDED_flag = True
                        self.state = State.LEFT_EXTENDED.value
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.LEFT_EXTENDED.value:
                    self.LEFT_EXTENDED_flag1 = False
                    ########### state 7
                    self.LEFT_LATE_SWING_flag1 = (self.thigh_gzl >= self.llsTimuTh)
                    if not self.LEFT_LATE_SWING_flag1:
                        # print("right leg is between heel strike and foot off and left leg is between extended and late swing")
                        pass
                    else:
                        # if self.fix_flag == True:
                        self.LEFT_EXTENDED_flag = False
                        self.LEFT_LATE_SWING_flag = True

                        self.state = State.LEFT_LATE_SWING.value
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.LEFT_LATE_SWING.value:
                    self.LEFT_LATE_SWING_flag1 = False
                    ########### state 8
                    self.LEFT_HEEL_STRIKE_flag1 = (self.thigh_gzl >= self.llsTimuTh)
                    self.LEFT_HEEL_STRIKE_flag2 = (self.encL > self.lhsHipTh)
                    if (self.LEFT_HEEL_STRIKE_flag1 and self.LEFT_HEEL_STRIKE_flag2):
                        # print("left leg is between late swing and heel strike and right leg is in stance")
                        self.hsQue.append(self.ml_pos)
                        self.LEFT_HEEL_STRIKE_flag3 = len(self.hsQue) == self.hsWS
                        if self.LEFT_HEEL_STRIKE_flag3:
                            self.LEFT_HEEL_STRIKE_flag4 = all(value <= self.hsQue[2] for value in self.hsQue)
                            if self.LEFT_HEEL_STRIKE_flag4:
                                self.LEFT_LATE_SWING_flag = False
                                self.LEFT_HEEL_STRIKE_flag = True

                                self.state = State.LEFT_HEEL_STRIKE.value
                                self.hsQue.clear()
                                self.lhsKneeAng = self.ml_pos
                                self.stepCount += 1
                                self.leftStepDist = ( self.thighLen*sin(radians(self.encL)) + self.shankLen*sin(radians(self.encL)+radians(self.ml_pos)) ) + ( abs(self.thighLen*sin(radians(self.encR))) + abs(self.shankLen*sin(radians(self.encR)-radians(self.mr_pos))) )
                                self.overallDist += self.leftStepDist

                elif self.state == State.LEFT_HEEL_STRIKE.value:
                    self.LEFT_HEEL_STRIKE_flag1 = False
                    self.LEFT_HEEL_STRIKE_flag2 = False
                    self.LEFT_HEEL_STRIKE_flag3 = False
                    self.LEFT_HEEL_STRIKE_flag4 = False
                    ########### state 9
                    self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag1 = self.thigh_gzr >= self.rhoTimuTh
                    if self.thigh_gzr < self.rhoTimuTh:
                        # print("both legs are between heel strike and foot off!!!")
                        pass
                    else:
                        # if self.fix_flag == True:
                        self.LEFT_HEEL_STRIKE_flag = False
                        self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag = True

                        self.rhoKneeAng = self.mr_pos
                        self.state = State.RIGHT_HEEL_OFF_TO_MAX_FLEXION.value
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.RIGHT_HEEL_OFF_TO_MAX_FLEXION.value:
                    self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag1 = False
                    ########### state 10
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag1 = (self.mr_pos >= (self.rfAngLim))
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag2 = (self.mr_pos < (self.rfAngLim))
                    if self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag2:
                        # print("left leg is between heel strike and foot off and right leg is between foot off and flexed")
                        self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag3 = (self.mr_pos >= self.rfMinAllowAng + self.rhoKneeAng)
                        self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag4 = (self.mr_vel <= self.rf2etKneeVelTh)
                        if (self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag3 and self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag4):
                            # if self.fix_flag == True:
                            self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag = False
                            self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag = True

                            self.state = State.RIGHT_FLEXION_TO_EXTENSION_TRANSITION.value
                            #     self.fix_flag = False
                            # else:
                            #     self.fix_flag = True
                    else:
                        # if self.fix_flag == True:
                        self.state = State.RIGHT_FLEXION_TO_EXTENSION_TRANSITION.value
                        self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag = False
                        self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag = True

                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.RIGHT_FLEXION_TO_EXTENSION_TRANSITION.value:
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag1 = False
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag2 = False
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag3 = False
                    self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag4 = False
                    ########### state 11
                    self.RIGHT_EXTENSION_flag1 = (self.mr_vel < self.rf2etKneeVelTh)
                    if not self.RIGHT_EXTENSION_flag1:
                        # print("right leg is in transition between flexion and extension")
                        pass
                    else:
                        # if self.fix_flag == True:
                        self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag = False
                        self.RIGHT_EXTENSION_flag = True

                        self.state = State.RIGHT_EXTENSION.value
                        self.rffKneeAng = self.mr_pos
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True


                elif self.state == State.RIGHT_EXTENSION.value:
                    self.RIGHT_EXTENSION_flag1 = False
                    ########### state 12
                    self.RIGHT_EXTENDED_flag1 = (self.mr_pos <= (self.reAngLim))
                    if not self.RIGHT_EXTENDED_flag1:
                        # print("left leg is between heel strike and foot off and right leg is between flexed and extended")
                        pass
                    else:
                        # if self.fix_flag == True:
                        self.RIGHT_EXTENDED_flag = True
                        self.RIGHT_EXTENSION_flag = False

                        self.state = State.RIGHT_EXTENDED.value
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True

                elif self.state == State.RIGHT_EXTENDED.value:
                    self.RIGHT_EXTENDED_flag1 = False
                    ########### state 13
                    self.RIGHT_LATE_SWING_flag2 = (self.thigh_gzr <= self.rlsTimuTh)
                    if not self.RIGHT_LATE_SWING_flag2:
                        pass
                        # print("left leg is between heel strike and foot off and right leg is between extended and late swing")
                    else:
                        # if self.fix_flag == True:
                        self.RIGHT_EXTENDED_flag = False
                        self.RIGHT_LATE_SWING_flag = True

                        self.state = State.RIGHT_LATE_SWING.value
                        #     self.fix_flag = False
                        # else:
                        #     self.fix_flag = True
                else:
                    ########### state 14
                    self.state = State.NO_STATE_DETECTED.value
                    # print("NO State detected NO State detected NO State detected NO State detected NO State detected !!!!!")
                    rclpy.shutdown()

                self.walking_stop()
        # print(f"{self.state}")
        # print(f"encL{self.encL}------- encR{self.encR} ")
        LMR_msg.can_lmr_time= self.can_lmr_time
        LMR_msg.lmr_mode = self.state
        LMR_msg.timestamp = self.elapsedTime
        LMR_msg.stand_peak_torque = float(self.standPeakTorque)
        LMR_msg.sit_peak_torque = float(self.sitPeakTorque)
        LMR_msg.rff_knee_ang = self.rffKneeAng
        LMR_msg.lff_knee_ang = self.lffKneeAng
        LMR_msg.rho_knee_ang = self.rhoKneeAng
        LMR_msg.lho_knee_ang = self.lhoKneeAng
        LMR_msg.left_step_dist = self.leftStepDist
        LMR_msg.walking_flag = self.walkingFlag
        LMR_msg.sit_stand_flag = self.sitStandFlag
        LMR_msg.turning_flag = self.turningFlag
        LMR_msg.rhs_knee_ang = self.rhsKneeAng
        LMR_msg.lhs_knee_ang = self.lhsKneeAng
        LMR_msg.ss_right_knee_ang = self.ssRightKneeAng
        LMR_msg.ss_left_knee_ang = self.ssLeftKneeAng


        lmr_web_msg.web_lmr_debugging = [self.task_walk_flag, self.STANDING_STILL_walk_flag, self.WALKING_START_flag, self.RIGHT_LATE_SWING_flag, self.RIGHT_HEEL_STRIKE_flag, self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag, self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag, self.LEFT_EXTENSION_flag, self.LEFT_EXTENDED_flag, self.LEFT_LATE_SWING_flag, self.LEFT_HEEL_STRIKE_flag, self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag, self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag, self.RIGHT_EXTENSION_flag, self.RIGHT_EXTENDED_flag, self.WLAKING_2_STANDING_STILL_flag1, self.WLAKING_2_STANDING_STILL_flag2, self.WLAKING_2_STANDING_STILL_flag3, self.WLAKING_2_STANDING_STILL_flag4, self.WALKING_START_flag1, self.WALKING_START_flag2, self.WALKING_START_flag3, self.WALKING_START_flag4, self.WALKING_START_flag5, self.WALKING_START_flag6, self.WALKING_START_flag7, self.RIGHT_LATE_SWING_flag1, self.RIGHT_LATE_SWING_flag2, self.RIGHT_HEEL_STRIKE_flag1, self.RIGHT_HEEL_STRIKE_flag2, self.RIGHT_HEEL_STRIKE_flag3, self.RIGHT_HEEL_STRIKE_flag4, self.LEFT_HEEL_OFF_TO_MAX_FLEXION_flag1, self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag1, self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag2, self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag3, self.LEFT_FLEXION_TO_EXTENSION_TRANSITION_flag4, self.LEFT_EXTENSION_flag1, self.LEFT_EXTENDED_flag1, self.LEFT_LATE_SWING_flag1, self.LEFT_HEEL_STRIKE_flag1, self.LEFT_HEEL_STRIKE_flag2, self.LEFT_HEEL_STRIKE_flag3, self.LEFT_HEEL_STRIKE_flag4, self.RIGHT_HEEL_OFF_TO_MAX_FLEXION_flag1,  self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag1, self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag2, self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag3, self.RIGHT_FLEXION_TO_EXTENSION_TRANSITION_flag4, self.RIGHT_EXTENSION_flag1, self.RIGHT_EXTENDED_flag1, self.task_sit2_stand_flag, self.STANDING_STILL_sit2stand_sd_flag, self.SITTING_DOWN_START_flag, self.SITTING_DOWN_MIDDLE_flag, self.SITTING_DOWN_FINAL_flag, self.SEATED_flag, self.SEATED_TO_STANDING_UP_flag, self.STANDING_UP_flag, self.STANDING_STILL_sit2stand_su_flag, self.SD_2_STANDING_STILL_flag1, self.SD_2_STANDING_STILL_flag2, self.SD_2_STANDING_STILL_flag3, self.SD_2_STANDING_STILL_flag4, self.SD_2_STANDING_STILL_flag5, self.SITTING_DOWN_START_flag1, self.SITTING_DOWN_START_flag2, self.SITTING_DOWN_START_flag3, self.SITTING_DOWN_START_flag4, self.SITTING_DOWN_START_flag5, self.SITTING_DOWN_START_flag6, self.SITTING_DOWN_START_flag7, self.SITTING_DOWN_START_flag8, self.SITTING_DOWN_START_flag9, self.SITTING_DOWN_START_flag10, self.SITTING_DOWN_START_flag11, self.SITTING_DOWN_START_flag12, self.SITTING_DOWN_START_flag13, self.SITTING_DOWN_MIDDLE_flag1, self.SITTING_DOWN_MIDDLE_flag2, self.SITTING_DOWN_MIDDLE_flag3, self.SITTING_DOWN_FINAL_flag1, self.SITTING_DOWN_FINAL_flag2, self.SEATED_flag1, self.SEATED_flag2, self.SEATED_flag3, self.SEATED_flag4, self.SEATED_flag5, self.SEATED_TO_STANDING_UP_flag1, self.SEATED_TO_STANDING_UP_flag2, self.SEATED_TO_STANDING_UP_flag3, self.SEATED_TO_STANDING_UP_flag4, self.STANDING_UP_flag1, self.SU_2_STANDING_STILL_flag1, self.SU_2_STANDING_STILL_flag2, self.SU_2_STANDING_STILL_flag3, self.SU_2_STANDING_STILL_flag4, self.SU_2_STANDING_STILL_flag5, self.task_turning_flag, self.TURNING_START_flag, self.TURNING_MIDDLE_flag, self.TURNING_FINAL_flag, self.STANDING_STILL_turning_flag, self.TURNING_START_flag1, self.TURNING_START_flag2, self.TURNING_START_flag3, self.TURNING_START_flag4, self.TURNING_START_flag5, self.TURNING_START_flag6, self.TURNING_START_flag7, self.TURNING_MIDDLE_flag1, self.TURNING_MIDDLE_flag2, self.TURNING_MIDDLE_flag3, self.TURNING_FINAL_flag1, self.TURNING_FINAL_flag2, self.TURNING_2_STANDING_STILL_flag1, self.TURNING_2_STANDING_STILL_flag2, self.TURNING_2_STANDING_STILL_flag3, self.TURNING_2_STANDING_STILL_flag4, self.TURNING_2_STANDING_STILL_flag5, self.task_squat_flag, self.STANDING_STILL_squat_flag, self.SQUAT_START_flag, self.SQUAT_MIDDLE_flag, self.SQUAT_DEEP_flag, self.SQUAT_2_STANDING_STILL_flag1, self.SQUAT_2_STANDING_STILL_flag2, self.SQUAT_2_STANDING_STILL_flag3,self.SQUAT_2_STANDING_STILL_flag4, self.SQUAT_2_STANDING_STILL_flag5, self.SQUAT_START_flag1, self.SQUAT_START_flag2, self.SQUAT_START_flag3, self.SQUAT_START_flag4, self.SQUAT_START_flag5, self.SQUAT_START_flag6, self.SQUAT_START_flag7, self.SQUAT_START_flag8, self.SQUAT_START_flag9, self.SQUAT_START_flag10, self.SQUAT_START_flag11, self.SQUAT_MIDDLE_flag1, self.SQUAT_MIDDLE_flag2, self.SQUAT_MIDDLE_flag3,  self.SQUAT_DEEP_flag1, self.SQUAT_DEEP_flag2]
        self.publisher_2.publish(lmr_web_msg)
        self.publisher_1.publish(LMR_msg)

########################################################## main code ########################################################
def main(args=None):
    rclpy.init(args=args)
    minimal_subscriber = MinimalSubPub()

    try:
        rclpy.spin(minimal_subscriber)
    except KeyboardInterrupt:
        print("shutdown...")
    finally:


        minimal_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
