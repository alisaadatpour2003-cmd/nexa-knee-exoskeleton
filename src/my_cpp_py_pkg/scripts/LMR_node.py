#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tutorial_interfaces.msg import CANrespond
from tutorial_interfaces.msg import LMRdata
from collections import deque
import numpy as np
import time
from enum import Enum
import csv
from math import sin, cos, radians, sqrt

## Date 1404/01/28


class State(Enum):
    SQUAT_DEEP = -12
    SQUAT_MIDDLE = -11
    SQUAT_START = -10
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

class Task(Enum):
    AUTOMATIC = 1
    SQUAT = 2
    FUZZY = 3

###########################################################################################################################
##########################################ROS PubSub class code block #####################################################
class MinimalSubPub(Node):
    def __init__(self):
        super().__init__('minimal_subscriber')
        self.subscription = self.create_subscription(CANrespond, 'CANdata', self.subscript_callback, 1)  #creat CANdata node to subscribe
        self.publisher_ = self.create_publisher(LMRdata, 'LMR_node', 1)                                  # creat locomotion_mode node to publish LM_index
        self.timer = self.create_timer(0.001, self.publish_callback)                                     # creat 1ms loop to publish


        #################################### User-Tunable-Parameters

        # Knee Angle Limits
        self.rfAngLim = 60.0   # Right Flexion
        self.lfAngLim = -60.0  # Left Extension
        self.reAngLim = 10.0   # Right Extension
        self.leAngLim = -10.0  # Left Extension

        # Length of Thigh and Shank
        self.shankLen = 54.0e-2      # Unit --> m
        self.thighLen = 45.0e-2      # Unit --> m
        self.legLen = 94.0e-2        # Unit --> m

        #################################### Advanced Parameters (Admin-Tunable Parameters, Window Sizes and Thresholds)

        # Minimum Allowed Knee Angles for Flexion
        self.rfMinAllowAng = 10.0
        self.lfMinAllowAng = -10.0

        # Walking Thresholds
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
        self.sdStopKneeAngTh = 5.0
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
        self.totalSteps = []
        self.totalDist = []
        self.totalVel = []
        self.totalCadence = []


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
        self.task = 0

    def walking_stop(self):
        if ((abs(self.encR - self.encL) <= self.wStopHipTh) and self.j == 1 and abs(self.mr_pos) < 5.0 and abs(self.ml_pos) <= 5.0):
            self.wStopCounter +=1
            if (self.wStopCounter == self.wStopCounterLim):

                self.endingTime = self.listenTime
                print("Walking terminated, waiting for the task detection command ...")

                self.wStopCounter = 0
                self.i = 0
                self.j = 0
                self.totalStops += 1
                self.timePassed = (self.endingTime - self.startingTime) * 1e-9  # Nano Seconds to  Seconds
                self.overallCadence = ((self.stepCount * 60.0)) / self.timePassed  # steps/min
                self.overallVel = self.overallDist/self.timePassed     # m/s

                self.totalSteps.append(self.stepCount)
                self.totalCadence.append(self.overallCadence)
                self.totalVel.append(self.overallVel)
                self.totalDist.append(self.overallDist)

                self.stepCount = 0
                self.overallDist = 0

                self.state = State.STANDING_STILL.value
                self.walkingFlag =  0
                self.turningFlag =  0
                self.sitStandFlag = 0
        else:
            self.wStopCounter = 0


    def stop_turning(self):
        self.tEndQue.append(self.thigh_gyl)
        if len(self.tEndQue) == self.tWS:
            if all(abs(value) < self.tStopTimuTh for value in self.tEndQue):
                self.tEndQue.clear()
                self.state = State.STANDING_STILL.value
                self.turningFlag  =  0
                self.walkingFlag =  0
                self.sitStandFlag =  0
                print("Turning Force Stop")
            else:
                self.turningFlag = 1


    def stop_sd(self):
        if self.encR < self.sdStopHTh and self.encL < self.sdStopHTh:
            self.sdStopLeftQue.append(self.ml_pos)
            self.sdStopRightQue.append(self.mr_pos)
            if len(self.sdStopLeftQue) == self.sdStopWS:
                if all(valueR < self.sdStopKneeAngTh for valueR in self.sdStopRightQue) and all(abs(valueL) < self.sdStopKneeAngTh for valueL in self.sdStopLeftQue):
                    print("Standing Still")
                    self.state = State.STANDING_STILL.value
                    self.turningFlag  =  0
                    self.walkingFlag =  0
                    self.sitStandFlag =  0
                    self.squatFlag = 0
                    self.sdStopLeftQue.clear()
                    self.sdStopRightQue.clear()


    def subscript_callback(self, data):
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




        if (self.task == Task.SQUAT.value):

            if (self.squatFlag == 0 and  self.state == State.STANDING_STILL.value and (self.thigh_gzr * self.thigh_gzl <= self.sdStartTimuXTh) and (self.mr_pos >= self.sdStartKneeAngTh) and (abs(self.ml_pos) >= self.sdStartKneeAngTh) and (self.mr_vel > self.sdStartKneeVelTh) and (self.ml_vel < self.sdStartKneeVelTh) and (self.encR >= self.sdStartHipTh) and (self.encL >= self.sdStartHipTh)):
                self.sdStartQue.append(self.back_gx)
                if len(self.sdStartQue)== self.stand2sitWS:
                    if all(value < self.sdStartBimuTh for value in self.sdStartQue):
                        print("Squat-Start")
                        self.squatFlag = 1
                        self.state = State.SQUAT_START.value
                        self.sdStartQue.clear()
            if self.squatFlag == 1:
                if self.state == State.SQUAT_START.value:
                    self.sdMiddleLeftQue.append(self.ml_pos)
                    self.sdMiddleRightQue.append(self.mr_pos)
                    if len(self.sdMiddleLeftQue) == self.stand2sitWS:
                        if all(valueR >= self.sdMiddleKneeAngTh for valueR in self.sdMiddleRightQue) and all(abs(valueL) >= self.sdMiddleKneeAngTh for valueL in self.sdMiddleLeftQue):
                            print("Squat-Middle")
                            self.state = State.SQUAT_MIDDLE.value
                            self.sdMiddleLeftQue.clear()
                            self.sdMiddleRightQue.clear()
                elif self.state == State.SQUAT_MIDDLE.value:
                    if (self.mr_pos > self.sdFinalKneeAngTh) and (abs(self.ml_pos) > self.sdFinalKneeAngTh):
                        print("Squat-Deep")
                        self.state = State.SQUAT_DEEP.value
                self.stop_sd()

        if (self.task == Task.AUTOMATIC.value):
            if self.state == State.STANDING_STILL.value and self.i == 0:
                if not self.ssFlag:
                    self.ssRightKneeAng, self.ssLeftKneeAng = self.mr_pos, self.ml_pos
                    self.walkingFlag = 0
                    self.turningFlag = 0
                    self.sitStandFlag = 0
                    print("STANDING_STILL")
                    print(f"Total Stops: {self.totalStops}")
                    if self.totalStops > 0:
                        self.showLastElapsedTime  = self.timePassed / 60.0
                        self.showLastCadence = self.totalCadence[-1]
                        self.showLastVel = self.totalVel[-1]
                        self.showLastSteps = self.totalSteps[-1]
                        self.showLastDist = self.totalDist[-1]
                    self.ssFlag = True
                if self.totalStops > 0:
                    print("\n\n")
                    print(f"Elapsed time is {self.timePassed} seconds.\n")
                    print(f"Elapsed time is {self.showLastElapsedTime} minutes.\n")
                    print(f"Cadence is {self.showLastCadence} steps/min.\n")
                    print(f"Average Velocity is {self.showLastVel} m/s.\n")
                    print(f"Number of steps:{self.showLastSteps}\n")
                    print(f"Distance is {self.showLastDist} meters.\n")
                    print("\n\n")

            ############################################################ Turning ####################################################################

            if (self.walkingFlag == 0) and (self.turningFlag ==  0) and (self.sitStandFlag == 0) and (self.state == State.STANDING_STILL.value) and ((abs(self.thigh_gyl) > self.tStartTimuTh) or (abs(self.thigh_gyr) > self.tStartTimuTh)) and (abs(self.back_gy) > self.tStartBimuTh):
                self.ssFlag = False
                self.turningFlag = 1
                self.state = State.TURNING_START.value
                print("Turning-Start")

            if self.turningFlag == 1 and self.walkingFlag == 0 and self.sitStandFlag == 0:
                if self.state == State.TURNING_START.value:
                    print("Turning-Start")
                    if ((abs(self.thigh_gyl) > self.tMiddleTimuTh) or (abs(self.thigh_gyr) > self.tMiddleTimuTh)) and (abs(self.back_gy) > self.tMiddleBimuTh):
                        self.state= State.TURNING_MIDDLE.value
                        print("Turning-Middle")

                elif self.state == State.TURNING_MIDDLE.value:
                    print("Turning-Middle")
                    if (abs(self.thigh_gyr) > self.tFinalTimuTh) or (abs(self.thigh_gyl) > self.tFinalTimuTh):
                        self.state = State.TURNING_FINAL.value
                        print("Turning-Final")

                elif self.state == State.TURNING_FINAL.value:
                    print("Turning-Final")
                    if ((abs(self.thigh_gyl) < self.tStopTimuTh) or (abs(self.thigh_gyr) < self.tStopTimuTh)) and (abs(self.back_gy) < self.tStopBimuTh):
                        self.state = State.STANDING_STILL.value
                        self.turningFlag  = 0
                        self.walkingFlag = 0
                        self.sitStandFlag = 0
                        print("Turning Stop")

                self.stop_turning()

            ############################################################ Stand2Sit and Sit2Stand ####################################################################

            if (self.walkingFlag == 0 and self.sitStandFlag == 0 and self.turningFlag ==  0 and  self.state == State.STANDING_STILL.value  and (self.thigh_gzr * self.thigh_gzl <= self.sdStartTimuXTh) and (self.mr_pos >= self.sdStartKneeAngTh) and (abs(self.ml_pos) >= self.sdStartKneeAngTh) and (self.mr_vel > self.sdStartKneeVelTh) and (self.ml_vel < self.sdStartKneeVelTh) and (self.encR >= self.sdStartHipTh) and (self.encL >= self.sdStartHipTh)):
                self.sdStartQue.append(self.back_gx)
                if len(self.sdStartQue)== self.stand2sitWS:
                    if all(value < self.sdStartBimuTh for value in self.sdStartQue):
                        print("Sitting-Down-Start")
                        self.sitStandFlag = 1
                        self.state = State.SITTING_DOWN_START.value
                        self.sdStartQue.clear()

            if self.sitStandFlag == 1 and self.walkingFlag == 0 and self.turningFlag == 0:

                if self.state == State.SITTING_DOWN_START.value:
                    self.sdMiddleLeftQue.append(self.ml_pos)
                    self.sdMiddleRightQue.append(self.mr_pos)
                    if len(self.sdMiddleLeftQue) == self.stand2sitWS:
                        if all(valueR >= self.sdMiddleKneeAngTh for valueR in self.sdMiddleRightQue) and all(abs(valueL) >= self.sdMiddleKneeAngTh for valueL in self.sdMiddleLeftQue):
                            print("Sitting-Down-Middle")
                            self.state = State.SITTING_DOWN_MIDDLE.value
                            self.sdMiddleLeftQue.clear()
                            self.sdMiddleRightQue.clear()

                elif self.state == State.SITTING_DOWN_MIDDLE.value:

                    if (self.mr_pos > self.sdFinalKneeAngTh) and (abs(self.ml_pos) > self.sdFinalKneeAngTh):
                        self.sitPeakTorque = self.sitTorqueProfile[int(abs(self.mr_pos))]
                        self.state = State.SITTING_DOWN_FINAL.value


                elif self.state == State.SITTING_DOWN_FINAL.value:
                    print("Sitting-Down-Final")
                    self.seatedRQue.append(abs(self.thigh_gzr))
                    self.seatedLQue.append(abs(self.thigh_gzl))
                    if len(self.seatedRQue) == self.seatedWS:
                        if all(valueR < self.seatedTimuTh for valueR in self.seatedRQue) and all(valueL < self.seatedTimuTh for valueL in self.seatedLQue):
                            self.state=State.SEATED.value
                            self.seatedRQue.clear()
                            self.seatedLQue.clear()

                    if (self.mr_pos > self.sdFinalKneeAngTh + self.seatedAddedKneeAng) and (abs(self.ml_pos) > self.sdFinalKneeAngTh + self.seatedAddedKneeAng):
                        self.state=State.SEATED.value
                        self.seatedRQue.clear()
                        self.seatedLQue.clear()

                elif self.state == State.SEATED.value:
                    self.ssFlag = False
                    print("Seated")

                    if (self.mr_pos > self.seated2suMinAllowKneeAng) and (abs(self.ml_pos) > self.seated2suMinAllowKneeAng):
                        self.seated2suQue.append(self.back_gx)
                        if len(self.seated2suQue) == self.seated2suWS:
                            if all(value < self.seated2suBimuTh for value in self.seated2suQue):
                                self.seated2suQue.clear()
                                self.state = State.SEATED_TO_STANDING_UP.value
                                self.seatedKneeAng = self.mr_pos
                                self.standPeakTorque = self.standTorqueProfile[int(abs(self.seatedKneeAng))]
                                self.tictac = 0
                elif self.state == State.SEATED_TO_STANDING_UP.value:
                    print("Seated to Standing-Up")
                    if self.tictac == 0:
                        self.tictac = 1
                        self.startTime = time.time()
                    elif self.tictac == 1:
                        self.elapsedTime = time.time() - self.startTime
                        if(self.elapsedTime > self.timeRisePeak):
                            self.state = State.STANDING_UP.value
                            self.elapsedTime = 0.0

                elif self.state == State.STANDING_UP.value:
                    print("Standing Up")
                    if (self.mr_pos < self.su2ssKneeAngTh) and (abs(self.ml_pos) < self.su2ssKneeAngTh):
                        self.su2ssRQue.append(self.mr_vel)
                        self.su2ssLQue.append(self.ml_vel)
                        if len(self.su2ssRQue) == self.su2ssWS:
                            if all(abs(valueR) < self.su2ssKneeVelTh for valueR in self.su2ssRQue) and all(abs(valueL) < self.su2ssKneeVelTh for valueL in self.su2ssLQue):
                                self.su2ssRQue.clear()
                                self.su2ssLQue.clear()
                                self.state = State.STANDING_STILL.value
                                self.sitStandFlag = 0
                                self.walkingFlag = 0
                                self.turningFlag = 0

                self.stop_sd()


            ############################################################ Walking ####################################################################

            if (self.walkingFlag ==  0) and (self.turningFlag ==  0) and (self.sitStandFlag ==  0) and (self.state == State.STANDING_STILL.value ) and (abs(self.encR - self.encL)  > self.wStartHipTh) and (self.encR > self.wStartHipTh) and (self.thigh_gzl * self.thigh_gzr >= self.wStartTimuXTh):
                self.ssFlag = False
                self.walkingFlag = 1
                self.state = State.WALKING_START.value
                self.startingTime = self.listenTime
                self.j = 1
                print("right leg is moving for the first time and walking has been started !!!")

            if self.walkingFlag == 1 and self.turningFlag == 0 and self.sitStandFlag == 0:

                if self.state == State.WALKING_START.value and (self.i == 0):
                    ########### state 1
                    if (self.encR > self.wStartHipTh) and (self.thigh_gzr > self.rlsTimuTh):
                        print("right leg is moving for the first time and walking has been started !!!")
                    else:
                        self.state = State.RIGHT_LATE_SWING.value
                        self.i =1

                elif self.state == State.RIGHT_LATE_SWING.value:
                    ########### state 2
                    if ((self.thigh_gzr <= self.rlsTimuTh) and (self.encR > self.rhsHipTh)):
                        print("right leg is between late swing and heel strike and left leg is in stance")
                        self.hsQue.append(self.mr_pos)
                        if len(self.hsQue) == self.hsWS:
                            if all(value >= self.hsQue[2] for value in self.hsQue):
                                self.state = State.RIGHT_HEEL_STRIKE.value
                                self.hsQue.clear()
                                self.rhsKneeAng = self.mr_pos
                                self.stepCount += 1
                                self.rightStepDist = ( self.thighLen*sin(radians(self.encR)) + self.shankLen*sin(radians(self.encR)-radians(self.mr_pos)) ) + ( abs(self.thighLen*sin(radians(self.encL))) + abs(self.shankLen*sin(radians(self.encL)+radians(self.ml_pos))) )
                                # self.rightStepDist = sqrt(2*self.legLen**2 * (1 - cos(radians(self.encR - self.encL))))
                                self.overallDist += self.rightStepDist

                elif self.state == State.RIGHT_HEEL_STRIKE.value:
                    ########### state 3
                    if self.thigh_gzl > self.lhoTimuTh:
                        print("Both right and left legs are between heel strike and foot off")
                    else:
                        self.state = State.LEFT_HEEL_OFF_TO_MAX_FLEXION.value
                        self.lhoKneeAng = self.ml_pos

                elif self.state == State.LEFT_HEEL_OFF_TO_MAX_FLEXION.value:
                    ########### state 4
                    if (self.ml_pos>(self.lfAngLim)):
                        print("right leg is between heel strike and foot off and left leg is between foot off and flexed")
                        if ((self.ml_pos <= self.lfMinAllowAng + self.lhoKneeAng) and (self.ml_vel >= self.lf2etKneeVelTh)):
                            self.state = State.LEFT_FLEXION_TO_EXTENSION_TRANSITION.value
                    else:
                        self.state = State.LEFT_FLEXION_TO_EXTENSION_TRANSITION.value

                elif self.state == State.LEFT_FLEXION_TO_EXTENSION_TRANSITION.value:
                    ########### state 5
                    if (self.ml_vel<= self.lf2etKneeVelTh):
                        print("Left leg is in transition between flexion and extension")
                    else:
                        self.state = State.LEFT_EXTENSION.value
                        self.lffKneeAng = self.ml_pos

                elif self.state == State.LEFT_EXTENSION.value :
                    ########### state 6
                    if (self.ml_pos<(self.leAngLim)):
                        print("right leg is between heel strike and foot off and left leg is between flexed and extended")
                    else:
                        self.state = State.LEFT_EXTENDED.value

                elif self.state == State.LEFT_EXTENDED.value:
                    ########### state 7
                    if (self.thigh_gzl < self.llsTimuTh):
                        print("right leg is between heel strike and foot off and left leg is between extended and late swing")
                    else:
                        self.state = State.LEFT_LATE_SWING.value


                elif self.state == State.LEFT_LATE_SWING.value:
                    ########### state 8
                    if ((self.thigh_gzl >= self.llsTimuTh) and (self.encL > self.lhsHipTh)):
                        print("left leg is between late swing and heel strike and right leg is in stance")
                        self.hsQue.append(self.ml_pos)
                        if len(self.hsQue) == self.hsWS:
                            if all(value <= self.hsQue[2] for value in self.hsQue):
                                self.state = State.LEFT_HEEL_STRIKE.value
                                self.hsQue.clear()
                                self.lhsKneeAng = self.ml_pos
                                self.stepCount += 1
                                self.leftStepDist = ( self.thighLen*sin(radians(self.encL)) + self.shankLen*sin(radians(self.encL)+radians(self.ml_pos)) ) + ( abs(self.thighLen*sin(radians(self.encR))) + abs(self.shankLen*sin(radians(self.encR)-radians(self.mr_pos))) )
                                # self.leftStepDist = sqrt(2*self.legLen**2 * (1 - cos(radians(self.encR - self.encL))))
                                self.overallDist += self.leftStepDist

                elif self.state == State.LEFT_HEEL_STRIKE.value:
                    ########### state 9
                    if self.thigh_gzr < self.rhoTimuTh:
                        print("both legs are between heel strike and foot off!!!")
                    else:
                        self.state = State.RIGHT_HEEL_OFF_TO_MAX_FLEXION.value
                        self.rhoKneeAng = self.mr_pos

                elif self.state == State.RIGHT_HEEL_OFF_TO_MAX_FLEXION.value:
                    ########### state 10
                    if (self.mr_pos < (self.rfAngLim)):
                        print("left leg is between heel strike and foot off and right leg is between foot off and flexed")
                        if ((self.mr_pos >= self.rfMinAllowAng + self.rhoKneeAng) and (self.mr_vel <= self.rf2etKneeVelTh)):
                            self.state = State.RIGHT_FLEXION_TO_EXTENSION_TRANSITION.value
                    else:
                        self.state = State.RIGHT_FLEXION_TO_EXTENSION_TRANSITION.value

                elif self.state == State.RIGHT_FLEXION_TO_EXTENSION_TRANSITION.value:
                    ########### state 11
                    if (self.mr_vel >= self.rf2etKneeVelTh):
                        print("right leg is in transition between flexion and extension")
                    else:
                        self.state = State.RIGHT_EXTENSION.value
                        self.rffKneeAng = self.mr_pos

                elif self.state == State.RIGHT_EXTENSION.value:
                    ########### state 12
                    if (self.mr_pos > (self.reAngLim)):
                        print("left leg is between heel strike and foot off and right leg is between flexed and extended")
                    else:
                        self.state = State.RIGHT_EXTENDED.value

                elif self.state == State.RIGHT_EXTENDED.value:
                    ########### state 13
                    if (self.thigh_gzr > self.rlsTimuTh):
                        print("left leg is between heel strike and foot off and right leg is between extended and late swing")
                    else:
                        self.state = State.RIGHT_LATE_SWING.value

                else:
                    ########### state 14
                    self.state = State.NO_STATE_DETECTED.value
                    print("NO State detected NO State detected NO State detected NO State detected NO State detected !!!!!")
                    rclpy.shutdown()

                self.walking_stop()


##############################################################################################################################
##################################Share Locomotion Mode in 'locomotion_mode' node  as LMRdata ################################
    def publish_callback(self):
        LMR_msg = LMRdata()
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

        self.publisher_.publish(LMR_msg)
########################################################## main code ########################################################
def main(args=None):
    rclpy.init(args=args)
    minimal_subscriber = MinimalSubPub()
    minimal_subscriber.task = int (input("Enter task mode please : "))
    try:
        rclpy.spin(minimal_subscriber)
    except KeyboardInterrupt:
        print("shutdown...")
    finally:
        walkingStepsSum = sum(minimal_subscriber.totalSteps)
        minimal_subscriber.totalSteps.append(walkingStepsSum)

        walkingDistSum = sum(minimal_subscriber.totalDist)
        minimal_subscriber.totalDist.append(walkingDistSum)

        walkingVelAvg = np.mean(minimal_subscriber.totalVel)
        minimal_subscriber.totalVel.append(walkingVelAvg)

        walkingCadenceAvg = np.mean(minimal_subscriber.totalCadence)
        minimal_subscriber.totalCadence.append(walkingCadenceAvg)

        gait_parmeters_matrix = np.column_stack([minimal_subscriber.totalSteps, minimal_subscriber.totalDist, minimal_subscriber.totalVel, minimal_subscriber.totalCadence])

        with open("gait_parmeters_matrix2.csv", mode = 'w', newline ='') as file:
            writer = csv.writer(file)
            writer.writerow(["steps","distance","velocity","cadence"])
            writer.writerows(gait_parmeters_matrix)
        minimal_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
