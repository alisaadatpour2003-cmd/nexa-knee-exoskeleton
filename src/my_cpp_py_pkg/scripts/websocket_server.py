#!/usr/bin/env python3
import threading
import rclpy
from rclpy.node import Node

from tutorial_interfaces.msg import CANrespond
from tutorial_interfaces.msg import BoolArray
from tutorial_interfaces.msg import WebsocketLmr
from tutorial_interfaces.msg import WebsocketControl
from tutorial_interfaces.msg import PatientNumber
from tutorial_interfaces.msg import String

from functools import partial
import time
import asyncio
import websockets
import json
import subprocess
import os
import signal
import sqlite3
import shutil
import base64
import aiofiles
import logging

logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')

RECORD_DIR = os.path.expanduser(os.environ.get(
    "NEXA_RECORD_DIR", "~/.local/share/nexa/records"
)).rstrip(os.sep) + os.sep
DB_PATH = os.path.join(RECORD_DIR, "sessions.db")
WS_HOST = os.environ.get("NEXA_WS_HOST", "127.0.0.1")

CHUNK_SIZE = 32768

STORAGE_THRESHOLD = 100 * 1024 * 1024

def init_db():

    os.makedirs(RECORD_DIR, exist_ok=True)
    conn = None
    try:
        conn = sqlite3.connect(DB_PATH)
        cursor = conn.cursor()
        cursor.execute("""
            CREATE TABLE IF NOT EXISTS patients (
                user_id TEXT PRIMARY KEY,
                name TEXT,
                gender TEXT,
                age INTEGER,
                height REAL,
                weight REAL,
                lfAngLim REAL,
                rfAngLim REAL,
                reAngLim REAL,
                leAngLim REAL,
                thighLen REAL,
                shankLen REAL,
                rfMinAllowAng REAL,
                lfMinAllowAng REAL,
                wStopKneeAngTh REAL,
                wStartHipTh REAL,
                wStopHipTh REAL,
                wStartTimuXTh REAL,
                rlsTimuTh REAL,
                rhsHipTh REAL,
                rhoTimuTh REAL,
                rf2etKneeVelTh REAL,
                llsTimuTh REAL,
                lhsHipTh REAL,
                lhoTimuTh REAL,
                lf2etKneeVelTh REAL,
                tStartTimuTh REAL,
                tStartBimuTh REAL,
                tMiddleTimuTh REAL,
                tMiddleBimuTh REAL,
                tFinalTimuTh REAL,
                tStopTimuTh REAL,
                tStopBimuTh REAL,
                sdStartTimuXTh REAL,
                sdStartKneeAngTh REAL,
                sdStartKneeVelTh REAL,
                sdStartHipTh REAL,
                sdStartBimuTh REAL,
                sdMiddleKneeAngTh REAL,
                sdFinalKneeAngTh REAL,
                seatedTimuTh REAL,
                seatedAddedKneeAng REAL,
                seated2suMinAllowKneeAng REAL,
                seated2suBimuTh REAL,
                timeRisePeak REAL,
                su2ssKneeAngTh REAL,
                su2ssKneeVelTh REAL,
                sdStopKneeAngTh REAL,
                sdStopHTh REAL,
                hsWS INTEGER,
                wStopCounterLim INTEGER,
                tWS INTEGER,
                stand2sitWS INTEGER,
                seatedWS INTEGER,
                seated2suWS INTEGER,
                su2ssWS INTEGER,
                sdStopWS INTEGER,
                rfMaxTorque REAL,
                rfK REAL,
                lfMaxTorque REAL,
                lfK REAL,
                reMaxTorque REAL,
                reK REAL,
                leMaxTorque REAL,
                leK REAL,
                wREccMaxTorque REAL,
                wREccK REAL,
                wLEccMaxTorque REAL,
                wLEccK REAL,
                ssEccMaxTorque REAL,
                ssEccK REAL,
                assit_weight REAL
            )
        """)
        conn.commit()
        logging.info("Database initialized successfully. Table 'patients' created or already exists.")
    except sqlite3.Error as e:
        logging.error(f"Error initializing database: {e}")
    finally:
        if conn:
            conn.close()

class Websocket_server_node(Node):

    def __init__(self):
        super().__init__('websocket_server')
        print("Websocket Server Node is Started...")
        self.subscription = self.create_subscription(BoolArray, 'BoolArray', self.websopcket_debugging_callback, 1)
        self.publisher_2 = self.create_publisher(WebsocketLmr, 'WebsocketLmr', 1)
        self.publisher_3 = self.create_publisher(WebsocketControl, 'WebsocketControl', 1)

        self.publisher_1 = self.create_publisher(PatientNumber, 'PatientNumber', 1)
        self.publisher_4 = self.create_publisher(String, 'String_web', 1)
        self.timer_1 = self.create_timer(5, self.sensors_feed)
        self.user_id = ""
        self.date = ""
        self.lmr_debug_array = []
        self.right_assistance = 0.0
        self.left_assistance = 0.0
        self.process = None
        self.data_gather_process = None
        self.name = ""
        # self.assit_weight = 0.0
        self.task = 0
        self.shankLen = 0.0
        self.thighLen = 0.0
        self.superviser = 0
        self.time = 0
        self.activate = False
        self.patient_id = ""
        self.time_now = ""
        self.wStopKneeAngTh = 7.5
        self.sdStopHTh = 5.0
        self.rhoTimuTh = 0.0
        self.rfMinAllowAng = 10.0
        self.lfMinAllowAng = 10.0
        # self.leMinAllowAng = -10.0
        self.wStartHipTh = 7.5
        self.wStopHipTh = 10.0
        # self.wStopKneeAngTh = 5.0
        self.wStartTimuXTh = 10.0
        self.rlsTimuTh = 0.0
        self.rhsHipTh = 0.0
        self.rhoThighImuTh = 0.0
        self.rf2etKneeVelTh = 0.0
        self.llsTimuTh = 0.0
        self.lhsHipTh = 0.0
        self.tMiddleBimuTh = 70.0
        self.lhoTimuTh = 0.0
        self.lf2etKneeVelTh = 0.0
        self.tStartTimuTh = 80.0
        self.tStartBackImuTh = 40.0
        self.tMiddleTimuTh = 135.0
        self.tMiddleBackImuTh = 70.0
        self.tFinalThighImuTh = 120.0
        self.tStopThighImuTh = 10.0
        self.tStopBackImuTh = 10.0
        self.sdStartTimuXTh = -10.0
        self.sdStartKneeAngTh = 5.0
        self.sdStartKneeVelTh = 0.0
        # self.sdStartHipVelTh = 22.0
        self.sdStartBackImuTh = -5.0
        self.sdMiddleKneeAngTh = 5.0
        self.sdFinalKneeAngTh = 65.0
        self.seatedTimuTh = 10.0
        self.seatedAddedKneeAng = 15.0
        self.seated2suMinAllowKneeAng = 65.0
        self.seated2suBackImuTh = -30.0
        self.timeRisePeak = 0.15
        self.su2ssKneeAngTh = 15.0
        self.su2ssKneeVelTh = 10.0
        self.tStartBimuTh = 40.0
        self.tFinalTimuTh = 120.0
        self.tStopTimuTh = 10.0
        self.tStopBimuTh = 10.0
        self.sdStartBimuTh = -5.0
        self.seated2suBimuTh = -30.0
        self.sdStopKneeAngTh = 10.0
        self.sdStartHipTh = 22.0
        self.sdStopWS = 100
        self.hsWS = 5
        self.wStopCounterLim = 200
        self.tWS = 100
        self.stand2sitWS = 11
        self.seatedWS = 50
        self.seated2suWS = 11
        self.su2ssWS = 20
        self.rfMaxTorque = 0.0
        self.rfK = 0.5
        self.rfAngLim = 60.0
        self.lfMaxTorque = 0.0
        self.lfK = 0.5
        self.lfAngLim = -60.0
        self.reMaxTorque = 0.0
        self.reK = 0.5
        self.reAngLim = 10.0
        self.leMaxTorque = 0.0
        self.leK = 0.5
        self.leAngLim = -10.0
        self.wREccMaxTorque = 0.0
        self.wREccK = 0.2
        self.wLEccMaxTorque = 0.0
        self.wLEccK = 0.2
        self.ssEccMaxTorque = 0.0
        self.ssEccK = 0.25
        self.assit_weight = 60.0
        self.sdFinalKneeAngTh = 65.0
        self.timeRisePeak = 0.15
        self.task_mode = 0
        self.control_mode = 0
        self.state_detection_mode = 0
        self.fuz_max_r_torq = 0.0
        self.fuz_max_l_torq = 0.0

        self.sdstartflag_1 = False
        self.sdstartflag_2 = False
        self.sdstartflag_3 = False
        self.sdstartflag_4 = False
        self.sdstartflag_5 = False
        self.sdstartflag_6 = False
        self.sdstartflag_7 = False
        self.sdstartflag_8 = False
        self.sdstartflag_9 = False
        self.sdstartflag_10 = False
        self.sdstartflag_11 = False
        self.sdstartflag_12 = False
        self.sdstartflag_13 = False
        self.sdmiddle_flag1 = False
        self.sdmiddle_flag2 = False
        self.sdmiddle_flag3 = False
        self.sdfinal_flag1 = False
        self.sdfinal_flag2 = False
        self.seated_flag1 = False
        self.seated_flag2 = False
        self.seated_flag3 = False
        self.seated_flag4 = False
        self.seated_flag5 = False
        self.seated2su_flag1 = False
        self.seated2su_flag2 = False
        self.seated2su_flag3 = False
        self.seated2su_flag4 = False
        self.standingup_flag1 = False
        self.standinstill_flag1 = False
        self.standinstill_flag2 = False
        self.standinstill_flag3 = False
        self.standinstill_flag4 = False
        self.standinstill_flag5 = False
        self.walkingstart_flag1 = False
        self.walkingstart_flag2 = False
        self.walkingstart_flag3 = False
        self.walkingstart_flag4 = False
        self.walkingstart_flag5 = False
        self.walkingstart_flag6 = False
        self.walkingstart_flag7 = False
        self.rls_flag1 = False
        self.rls_flag2 = False
        self.rhs_flag1 = False
        self.rhs_flag2 = False
        self.rhs_flag3 = False
        self.rhs_flag4 = False
        self.lho2mf_flag1 = False
        self.lf2et_flag1 = False
        self.lf2et_flag2 = False
        self.lf2et_flag3 = False
        self.lf2et_flag4 = False
        self.lextension_flag1 = False
        self.lextended_flag1 = False
        self.lls_flag1 = False
        self.lhs_flag1 = False
        self.lhs_flag2 = False
        self.lhs_flag3 = False
        self.lhs_flag4 = False
        self.rho2mf_flag1 = False
        self.rf2et_flag1 = False
        self.rf2et_flag2 = False
        self.rf2et_flag3 = False
        self.rf2et_flag4 = False
        self.rextension_flag1 = False
        self.rextended_flag1 = False
        self.rextended2rls_flag1 = False
        self.sdstartflag_1 = False
        self.sdstartflag_2 = False
        self.sdstartflag_3 = False
        self.sdstartflag_4 = False
        self.sdstartflag_5 = False
        self.sdstartflag_6 = False
        self.sdstartflag_7 = False
        self.sdstartflag_8 = False
        self.sdstartflag_9 = False
        self.sdstartflag_10 = False
        self.sdstartflag_11 = False
        self.sdstartflag_12 = False
        self.sdstartflag_13 = False
        self.standinstill_flag1 = False
        self.standinstill_flag2 = False
        self.standinstill_flag3 = False
        self.standinstill_flag4 = False
        self.standinstill_flag5 = False
        self.walkingstart_flag1 = False
        self.walkingstart_flag2 = False
        self.walkingstart_flag3 = False
        self.walkingstart_flag4 = False
        self.walkingstart_flag5 = False
        self.walkingstart_flag6 = False
        self.walkstandingstill_flag1 = False
        self.turningstart_flag1 = False
        self.turningstart_flag2 = False
        self.turningstart_flag3 = False
        self.turningstart_flag4 = False
        self.turningstart_flag5 = False
        self.turningstart_flag6 = False
        self.turningstart_flag7 = False
        self.turningmiddle_flag1 = False
        self.turningmiddle_flag2 = False
        self.turningmiddle_flag3 = False
        self.turningfinal_flag1 = False
        self.turningfinal_flag2 = False
        self.stopturning_flag1 = False
        self.stopturning_flag2 = False
        self.stopturning_flag3 = False
        self.stopturning_flag4 = False
        self.stopturning_flag5 = False
        self.fsr1_flag = False
        self.fsr2_flag = False
        self.enc_right_flag = False
        self.enc_left_flag = False
        self.Imu_thigh_right_flag = False
        self.Imu_thigh_left_flag = False
        self.Imu_back_flag = False
        self.motor_right_flag = False
        self.motor_left_flag = False
        self.mode = "disable"

    def web_data(self):
        web_data_msg = PatientNumber()
        web_data_msg.date = self.date
        # web_data_msg.activate = self.activate
        web_data_msg.patientid = self.patient_id
        web_data_msg.time = self.time_now
        web_data_msg.user_id = self.user_id
# self.user_id
# self.patient_id
        # print(self.activate)
        # print(self.patient_id)
        # print(self.time_now)

        self.publisher_1.publish(web_data_msg)

    def websocket_lmr_pub(self):
        web_lmr_msg = WebsocketLmr()
        web_lmr_msg.task = int(self.task)
        web_lmr_msg.assit_weight = float(self.assit_weight)
        web_lmr_msg.lfanglim = float(self.lfAngLim)
        web_lmr_msg.rfanglim = float(self.rfAngLim)
        web_lmr_msg.leanglim = float(self.leAngLim)
        web_lmr_msg.reanglim = float(self.reAngLim)
        web_lmr_msg.shanklen= float(self.shankLen)
        web_lmr_msg.thighlen= float(self.thighLen)
        web_lmr_msg.rfminallowang = float(self.rfMinAllowAng)
        web_lmr_msg.lfminallowang = float(self.lfMinAllowAng)
        web_lmr_msg.wstopkneeangth = float(self.wStopKneeAngTh)
        web_lmr_msg.wstarthipth = float(self.wStartHipTh)
        web_lmr_msg.wstophipth = float(self.wStopHipTh)
        web_lmr_msg.wstarttimuxth = float(self.wStartTimuXTh)
        web_lmr_msg.rlstimuth = float(self.rlsTimuTh)
        web_lmr_msg.rhshipth = float(self.rhsHipTh)
        web_lmr_msg.rhotimuth = float(self.rhoTimuTh)
        web_lmr_msg.rf2etkneevelth = float(self.rf2etKneeVelTh)
        web_lmr_msg.llstimuth = float(self.llsTimuTh)
        web_lmr_msg.lhshipth = float(self.lhsHipTh)
        web_lmr_msg.lhotimuth = float(self.lhoTimuTh)
        web_lmr_msg.lf2etkneevelth = float(self.lf2etKneeVelTh)
        web_lmr_msg.tstarttimuth = float(self.tStartTimuTh)
        web_lmr_msg.tstartbimuth = float(self.tStartBimuTh)
        web_lmr_msg.tmiddletimuth = float(self.tMiddleTimuTh)
        web_lmr_msg.tmiddlebimuth = float(self.tMiddleBimuTh)
        web_lmr_msg.tfinaltimuth = float(self.tFinalTimuTh)
        web_lmr_msg.tstoptimuth = float(self.tStopTimuTh)
        web_lmr_msg.tstopbimuth = float(self.tStopBimuTh)
        web_lmr_msg.sdstarttimuxth = float(self.sdStartTimuXTh)
        web_lmr_msg.sdstartkneeangth = float(self.sdStartKneeAngTh)
        web_lmr_msg.sdstartkneevelth = float(self.sdStartKneeVelTh)
        web_lmr_msg.sdstarthipth = float(self.sdStartHipTh)
        web_lmr_msg.sdstartbimuth = float(self.sdStartBimuTh)
        web_lmr_msg.sdmiddlekneeangth = float(self.sdMiddleKneeAngTh)
        web_lmr_msg.sdfinalkneeangth = float(self.sdFinalKneeAngTh)
        web_lmr_msg.seatedtimuth = float(self.seatedTimuTh)
        web_lmr_msg.seatedaddedkneeang = float(self.seatedAddedKneeAng)
        web_lmr_msg.seated2suminallowkneeang = float(self.seated2suMinAllowKneeAng)
        web_lmr_msg.seated2subimuth = float(self.seated2suBimuTh)
        web_lmr_msg.timerisepeak = float(self.timeRisePeak)
        web_lmr_msg.su2sskneeangth = float(self.su2ssKneeAngTh)
        web_lmr_msg.su2sskneevelth = float(self.su2ssKneeVelTh)
        web_lmr_msg.sdstopkneeangth = float(self.sdStopKneeAngTh)
        web_lmr_msg.sdstophth = float(self.sdStopHTh)
        web_lmr_msg.hsws = int(self.hsWS)
        web_lmr_msg.wstopcounterlim = int(self.wStopCounterLim)
        web_lmr_msg.tws = int(self.tWS)
        web_lmr_msg.stand2sitws = int(self.stand2sitWS)
        web_lmr_msg.seatedws = int(self.seatedWS)
        web_lmr_msg.seated2suws = int(self.seated2suWS)
        web_lmr_msg.su2ssws = int(self.su2ssWS)
        web_lmr_msg.sdstopws = int(self.sdStopWS)

        self.publisher_2.publish(web_lmr_msg)

    def websocket_control_pub(self):

        web_control_msg = WebsocketControl()

        web_control_msg.rfmaxtorque = self.rfMaxTorque
        web_control_msg.rfk = self.rfK
        web_control_msg.rfanglim = self.rfAngLim
        web_control_msg.lfmaxtorque = self.lfMaxTorque
        web_control_msg.lfk = self.lfK
        web_control_msg.lfanglim = self.lfAngLim
        web_control_msg.remaxtorque = self.reMaxTorque
        web_control_msg.rek = self.reK
        web_control_msg.reanglim = self.reAngLim
        web_control_msg.lemaxtorque = self.leMaxTorque
        web_control_msg.lek = self.leK
        web_control_msg.leanglim = self.leAngLim
        web_control_msg.wreccmaxtorque = self.wREccMaxTorque
        web_control_msg.wrecck = self.wREccK
        web_control_msg.wleccmaxtorque = self.wLEccMaxTorque
        web_control_msg.wlecck = self.wLEccK
        web_control_msg.sseccmaxtorque = self.ssEccMaxTorque
        web_control_msg.ssecck = self.ssEccK
        web_control_msg.assit_weight = self.assit_weight
        web_control_msg.sdfinalkneeangth = self.sdFinalKneeAngTh
        web_control_msg.timerisepeak = self.timeRisePeak

        self.publisher_3.publish(web_control_msg)

    def websopcket_debugging_callback(self, webserv_debug_msg):
        self.lmr_debug_array = webserv_debug_msg.web_lmr_debugging

    def initialization(self):

        self.rfMaxTorque = 0.0
        self.rfK = 0.5
        self.rfAngLim = 60.0
        self.lfMaxTorque = 0.0
        self.lfK = 0.5
        self.lfAngLim = -60.0
        self.reMaxTorque = 0.0
        self.reK = 0.5
        self.reAngLim = 10.0
        self.leMaxTorque = 0.0
        self.leK = 0.5
        self.leAngLim = -10.0
        self.wREccMaxTorque = 0.0
        self.wREccK = 0.2
        self.wLEccMaxTorque = 0.0
        self.wLEccK = 0.2
        self.ssEccMaxTorque = 0.0
        self.ssEccK = 0.25
        self.assit_weight = 70.0
        self.sdFinalKneeAngTh = 65.0
        self.timeRisePeak = 0.15

        self.websocket_control_pub()

    def stop_ros_nodes(self):
        if self.process:
            logging.info(f"Terminating process: {self.process.pid}")
            try:
                os.killpg(os.getpgid(self.process.pid), signal.SIGTERM)
                self.process.wait(timeout=10)
                logging.info("ROS nodes terminated successfully.")
            except subprocess.TimeoutExpired:
                logging.warning("Force killing ROS nodes due to timeout...")
                os.killpg(os.getpgid(self.process.pid), signal.SIGKILL)
            except Exception as e:
                logging.error(f"Error terminating ROS nodes: {e}")
            finally:
                self.process = None
        else:
            logging.info("No ROS process is currently running.")

    def disable(self):
        self.initialization()
        self.websocket_control_pub()
        time.sleep(0.1)
        self.stop_ros_nodes()

    def get_can_ids(self):
        try:
            result = subprocess.run(
                "timeout 0.005 candump can0 | awk '{print $2, $3}' | awk -F'[# ]' '{print $1, $2}' | awk '!seen[$0]++'",
                shell=True, capture_output=True, text=True, timeout=10
            )

            # Convert output to list of tuples (id, dlc), removing empty lines
            can_ids = []
            for line in result.stdout.split('\n'):
                if line.strip():
                    parts = line.strip().split()
                    if len(parts) >= 2:
                        can_id = parts[0]
                        dlc = int(parts[1].strip('[]'))
                        can_ids.append((can_id, dlc))

            return can_ids
        except Exception as e:
            print(f"Error: {e}")
            return []
    def check_get_can_ids(self,can_ids):

        self.fsr1_flag = False
        self.fsr2_flag = False
        self.enc_right_flag = False
        self.enc_left_flag = False
        self.Imu_thigh_right_flag = False
        self.Imu_thigh_left_flag = False
        self.Imu_back_flag = False
        self.motor_right_flag = False
        self.motor_left_flag = False
        for id_val, dlc in can_ids:
            if id_val == "284" and dlc == 6:
                self.fsr2_flag = True
            if id_val == "284" and dlc == 8:
                self.fsr1_flag = True
            if "445" in id_val:
                self.enc_left_flag = True
            if "444" in id_val:
                self.enc_right_flag = True
            if "004" in id_val:
                self.Imu_thigh_left_flag = True
            if "005" in id_val:
                self.Imu_thigh_right_flag = True
            if "001" in id_val:
                self.motor_right_flag = True
            if "002" in id_val:
                self.motor_left_flag = True
    def sensors_feed(self):

        sen_ids = self.get_can_ids()
        # print(sen_ids)
        self.check_get_can_ids(sen_ids)

    async def assist_response(self, websocket):

        try:
            while True:
                # sen_ids = self.get_can_ids()
                # print(sen_ids)
                # self.check_get_can_ids(sen_ids)
                string = String()
                string.str_1 = "hi"
                self.publisher_4.publish(string)
                sensors_list = [self.motor_left_flag,self.motor_right_flag,self.enc_left_flag,self.enc_right_flag,self.Imu_thigh_left_flag,self.Imu_thigh_right_flag,self.fsr2_flag,self.fsr1_flag]
                # print(sensors_list)

                if self.mode in ["Auto","Squat","Sit2Stand","Zero"]:
                        response_dict = {
                                        "status": "success",
                                        "flags": self.lmr_debug_array,
                                        "sensors": sensors_list
                                    }
                else:
                    response_dict = {
                        "status": "success",
                        "sensors": sensors_list
                    }
                # print (response_dict)
                await websocket.send(json.dumps(response_dict))
                await asyncio.sleep(0.004) # work with 200 hz frequency
        except websockets.exceptions.ConnectionClosed:
            logging.info("Client disconnected during assist response.")
        except Exception as e:
            logging.error(f"Error in assist_response: {e}")

    async def handle_client(self, websocket):
        logging.info("Client connected")
        try:
            assist_task = asyncio.create_task(self.assist_response(websocket))
            async for message in websocket:
                logging.info(f"Received message: {message}")

                try:
                    data = json.loads(message)
                    action = data.get("action")
                    response_dict = {}
                    print(f"{action}")

                    if data.get("action") == "load_patient":
                        user_id = data.get("user_id")
                        conn = None
                        try:
                            conn = sqlite3.connect(DB_PATH)
                            conn.row_factory = sqlite3.Row
                            cursor = conn.cursor()
                            cursor.execute("SELECT * FROM patients WHERE user_id = ?", (user_id,))
                            patient = cursor.fetchone()
                            if patient:
                                patient_dict = dict(patient)
                                self.name = str(patient_dict.get('name', self.name))
                                self.user_id = str(patient_dict.get('user_id', self.user_id))

                                self.thighLen = float(patient_dict.get('thighLen', self.thighLen))
                                self.shankLen = float(patient_dict.get('shankLen', self.shankLen))
                                self.lfAngLim = float(patient_dict.get('lfAngLim', self.lfAngLim))
                                self.rfAngLim = float(patient_dict.get('rfAngLim', self.rfAngLim))
                                self.leAngLim = float(patient_dict.get('leAngLim', self.leAngLim))
                                self.reAngLim = float(patient_dict.get('reAngLim', self.reAngLim))
                                self.sdFinalKneeAngTh = float(patient_dict.get('sdFinalKneeAngTh', self.sdFinalKneeAngTh))
                                self.timeRisePeak = float(patient_dict.get('timeRisePeak', self.timeRisePeak))
                                self.rfMinAllowAng = float(patient_dict.get('rfMinAllowAng', self.rfMinAllowAng))
                                self.lfMinAllowAng = float(patient_dict.get('lfMinAllowAng', self.lfMinAllowAng))
                                self.wStopKneeAngTh = float(patient_dict.get('wStopKneeAngTh', self.wStopKneeAngTh))
                                self.wStartHipTh = float(patient_dict.get('wStartHipTh', self.wStartHipTh))
                                self.wStopHipTh = float(patient_dict.get('wStopHipTh', self.wStopHipTh))
                                self.wStartTimuXTh = float(patient_dict.get('wStartTimuXTh', self.wStartTimuXTh))
                                self.rlsTimuTh = float(patient_dict.get('rlsTimuTh', self.rlsTimuTh))
                                self.rhsHipTh = float(patient_dict.get('rhsHipTh', self.rhsHipTh))
                                self.rhoTimuTh = float(patient_dict.get('rhoTimuTh', self.rhoTimuTh))
                                self.rf2etKneeVelTh = float(patient_dict.get('rf2etKneeVelTh', self.rf2etKneeVelTh))
                                self.llsTimuTh = float(patient_dict.get('llsTimuTh', self.llsTimuTh))
                                self.lhsHipTh = float(patient_dict.get('lhsHipTh', self.lhsHipTh))
                                self.lhoTimuTh = float(patient_dict.get('lhoTimuTh', self.lhoTimuTh))
                                self.lf2etKneeVelTh = float(patient_dict.get('lf2etKneeVelTh', self.lf2etKneeVelTh))
                                self.tStartTimuTh = float(patient_dict.get('tStartTimuTh', self.tStartTimuTh))
                                self.tStartBimuTh = float(patient_dict.get('tStartBimuTh', self.tStartBimuTh))
                                self.tMiddleTimuTh = float(patient_dict.get('tMiddleTimuTh', self.tMiddleTimuTh))
                                self.tMiddleBimuTh = float(patient_dict.get('tMiddleBimuTh', self.tMiddleBimuTh))
                                self.tFinalTimuTh = float(patient_dict.get('tFinalTimuTh', self.tFinalTimuTh))
                                self.tStopTimuTh = float(patient_dict.get('tStopTimuTh', self.tStopTimuTh))
                                self.tStopBimuTh = float(patient_dict.get('tStopBimuTh', self.tStopBimuTh))
                                self.sdStartTimuXTh = float(patient_dict.get('sdStartTimuXTh', self.sdStartTimuXTh))
                                self.sdStartKneeAngTh = float(patient_dict.get('sdStartKneeAngTh', self.sdStartKneeAngTh))
                                self.sdStartKneeVelTh = float(patient_dict.get('sdStartKneeVelTh', self.sdStartKneeVelTh))
                                self.sdStartHipTh = float(patient_dict.get('sdStartHipTh', self.sdStartHipTh))
                                self.sdStartBimuTh = float(patient_dict.get('sdStartBimuTh', self.sdStartBimuTh))
                                self.sdMiddleKneeAngTh = float(patient_dict.get('sdMiddleKneeAngTh', self.sdMiddleKneeAngTh))
                                self.sdFinalKneeAngTh = float(patient_dict.get('sdFinalKneeAngTh', self.sdFinalKneeAngTh))
                                self.seatedTimuTh = float(patient_dict.get('seatedTimuTh', self.seatedTimuTh))
                                self.seatedAddedKneeAng = float(patient_dict.get('seatedAddedKneeAng', self.seatedAddedKneeAng))
                                self.seated2suMinAllowKneeAng = float(patient_dict.get('seated2suMinAllowKneeAng', self.seated2suMinAllowKneeAng))
                                self.seated2suBimuTh = float(patient_dict.get('seated2suBimuTh', self.seated2suBimuTh))
                                self.timeRisePeak = float(patient_dict.get('timeRisePeak', self.timeRisePeak))
                                self.su2ssKneeAngTh = float(patient_dict.get('su2ssKneeAngTh', self.su2ssKneeAngTh))
                                self.su2ssKneeVelTh = float(patient_dict.get('su2ssKneeVelTh', self.su2ssKneeVelTh))
                                self.sdStopKneeAngTh = float(patient_dict.get('sdStopKneeAngTh', self.sdStopKneeAngTh))
                                self.sdStopHTh = float(patient_dict.get('sdStopHTh', self.sdStopHTh))
                                self.hsWS = int(patient_dict.get('hsWS', self.hsWS))
                                self.wStopCounterLim = int(patient_dict.get('wStopCounterLim', self.wStopCounterLim))
                                self.tWS = int(patient_dict.get('tWS', self.tWS))
                                self.stand2sitWS = int(patient_dict.get('stand2sitWS', self.stand2sitWS))
                                self.seatedWS = int(patient_dict.get('seatedWS', self.seatedWS))
                                self.seated2suWS = int(patient_dict.get('seated2suWS', self.seated2suWS))
                                self.su2ssWS = int(patient_dict.get('su2ssWS', self.su2ssWS))
                                self.sdStopWS = int(patient_dict.get('sdStopWS', self.sdStopWS))
                                self.rfMaxTorque = float(patient_dict.get('rfMaxTorque', self.rfMaxTorque))
                                self.rfK = float(patient_dict.get('rfK', self.rfK))
                                self.lfMaxTorque = float(patient_dict.get('lfMaxTorque', self.lfMaxTorque))
                                self.lfK = float(patient_dict.get('lfK', self.lfK))
                                self.reMaxTorque = float(patient_dict.get('reMaxTorque', self.reMaxTorque))
                                self.reK = float(patient_dict.get('reK', self.reK))
                                self.leMaxTorque = float(patient_dict.get('leMaxTorque', self.leMaxTorque))
                                self.leK = float(patient_dict.get('leK', self.leK))
                                self.wREccMaxTorque = float(patient_dict.get('wREccMaxTorque', self.wREccMaxTorque))
                                self.wREccK = float(patient_dict.get('wREccK', self.wREccK))
                                self.wLEccMaxTorque = float(patient_dict.get('wLEccMaxTorque', self.wLEccMaxTorque))
                                self.wLEccK = float(patient_dict.get('wLEccK', self.wLEccK))
                                self.ssEccMaxTorque = float(patient_dict.get('ssEccMaxTorque', self.ssEccMaxTorque))
                                self.ssEccK = float(patient_dict.get('ssEccK', self.ssEccK))
                                self.assit_weight = float(patient_dict.get('assit_weight', self.assit_weight))


                                self.websocket_lmr_pub()
                                self.websocket_control_pub()
                                logging.info(f"Patient {user_id} loaded successfully.")
                                params = [-100] * 43
                                params[0]= self.wStopHipTh
                                params[1]= self.wStopKneeAngTh
                                params[2]= self.wStopCounterLim
                                params[3]= self.wStartHipTh
                                params[4]= self.wStartTimuXTh
                                params[5]= self.rlsTimuTh
                                params[6]= self.rhsHipTh
                                params[7]= self.hsWS
                                params[8]= self.lhoTimuTh
                                params[9]= self.lf2etKneeVelTh
                                params[10]= self.llsTimuTh
                                params[11]= self.lhsHipTh
                                params[12]= self.rhoTimuTh
                                params[13]= self.rf2etKneeVelTh
                                params[14]= self.sdStopHTh
                                params[15]= self.sdStopWS
                                params[16]= self.sdStopKneeAngTh
                                params[17]= self.sdStartTimuXTh * -1
                                params[18]= self.sdStartKneeAngTh
                                params[19]= self.sdStartKneeVelTh
                                params[20]= self.sdStartHipTh
                                params[21]= self.stand2sitWS
                                params[22]= self.sdStartBimuTh * -1
                                params[23]= self.sdMiddleKneeAngTh
                                params[24]= self.sdFinalKneeAngTh
                                params[25]= self.seatedWS
                                params[26]= self.seatedTimuTh
                                params[27]= self.seatedAddedKneeAng
                                params[28]= self.seated2suMinAllowKneeAng
                                params[29]= self.seated2suWS
                                params[30]= self.seated2suBimuTh * -1
                                params[31]= self.timeRisePeak
                                params[32]= self.su2ssKneeAngTh
                                params[33]= self.su2ssWS
                                params[34]= self.su2ssKneeVelTh
                                params[35]= self.tStartTimuTh
                                params[36]= self.tStartBimuTh
                                params[37]= self.tMiddleTimuTh
                                params[38]= self.tMiddleBimuTh
                                params[39]= self.tFinalTimuTh
                                params[40]= self.tStopTimuTh
                                params[41]= self.tStopBimuTh
                                params[42]= self.tWS
                                response_dict = {"status": "success","params": params,"user_id": self.user_id, "action": "load_patient","name": self.name,"pt_params":{
                                'lfAngLim':self.lfAngLim * -1,
                                'rfAngLim':self.rfAngLim,
                                'leAngLim':self.leAngLim * -1,
                                'reAngLim':self.reAngLim,
                                'rfMinAllowAng':self.rfMinAllowAng,
                                'lfMinAllowAng':self.lfMinAllowAng * -1,
                                "rfMaxTorque":self.rfMaxTorque,
                                "rfK":self.rfK,
                                "lfMaxTorque":self.lfMaxTorque,
                                "lfK":self.lfK,
                                "reMaxTorque":self.reMaxTorque,
                                "reK":self.reK,
                                "leMaxTorque":self.leMaxTorque,
                                "leK":self.leK,
                                "wREccMaxTorque":self.wREccMaxTorque,
                                "wREccK":self.wREccK,
                                "wLEccMaxTorque":self.wLEccMaxTorque,
                                "wLEccK":self.wLEccK,
                                "ssEccMaxTorque":self.ssEccMaxTorque,
                                "ssEccK":self.ssEccK,
                                "assist_weight":self.assit_weight,
                                "thighLen":self.thighLen,
                                "shankLen":self.shankLen,
                                "user_id": user_id}
                                }

                            else:
                                logging.warning(f"Patient {user_id} not found for loading.")
                                response_dict = {"status": "error", "message": f"Patient {user_id} not found"}
                        except sqlite3.Error as e:
                            logging.error(f"Database error when loading patient: {e}")
                            response_dict = {"status": "error", "message": f"Database error: {e}"}
                        finally:
                            if conn:
                                conn.close()
                    elif action == "delete_patient":
                        user_id = data.get("user_id")
                        conn = None
                        try:
                            conn = sqlite3.connect(DB_PATH)
                            cursor = conn.cursor()
                            cursor.execute("DELETE FROM patients WHERE user_id = ?", (user_id,))
                            conn.commit()

                            await asyncio.sleep(0.5)
                            if cursor.rowcount > 0:
                                logging.info(f"Patient {user_id} deleted successfully.")
                                response_dict = {"status": "success", "message": f"Patient {user_id} deleted"}
                            else:
                                logging.warning(f"Patient {user_id} not found for deletion.")
                                response_dict = {"status": "error", "message": f"Patient {user_id} not found"}
                        except sqlite3.Error as e:
                            logging.error(f"Database error when deleting patient: {e}")
                            response_dict = {"status": "error", "message": f"Database error: {e}"}
                        finally:
                            if conn:
                                conn.close()

                    elif action == "enable":
                        self.process = subprocess.Popen(
                            ["ros2", "launch", "nexa_robot_bringup", "nexa_app.launch.py"],
                            preexec_fn=os.setsid
                        )
                        logging.info("ROS nodes launch file initiated.")
                        # time.sleep()
                        await asyncio.sleep(0.5)
                        response_dict = {"status": "success","action": "enable"}

                    elif action == "disable" :
                        self.disable()
                        logging.info("ROS nodes disabled and parameters initialized.")
                        self.mode = "disable"
                        # time.sleep(8)
                        await asyncio.sleep(8)
                        response_dict = {"status": "success", "action": "disable"}

                    elif action == "shutdown":
                        self.disable()
                        # time.sleep(0.5)
                        await asyncio.sleep(0.5)
                        logging.info("Shutting down the system.")
                        response_dict = {"status": "success", "action": "shutdown"}
                        os.system("sudo shutdown -h now")

                    elif action == "start_record":
                        self.date = str(data.get("date"))
                        self.time_now = str(data.get("time"))
                        self.user_id = str(data.get("user_id"))
                        self.patient_id = str(data.get("name"))
                        logging.info("Attempting to start data gather node.")
                        usage = shutil.disk_usage('/')
                        free_bytes = usage.free
                        logging.info(f"The free storage: {free_bytes / (1024 * 1024):.2f} MB")

                        if free_bytes < STORAGE_THRESHOLD:
                            logging.warning("Insufficient storage to start recording.")
                            response_dict = {"status": "error","action": "error_storage", "message": "Insufficient storage."}
                            await websocket.send(json.dumps(response_dict))
                            continue
                        else:
                            self.patient_id = data.get("name")
                            if not self.patient_id:
                                logging.error("Patient ID not provided for start_record.")
                                response_dict = {"status": "error", "message": "Patient ID is required."}
                                await websocket.send(json.dumps(response_dict))
                                continue

                            patient_record_dir = os.path.join(RECORD_DIR, self.patient_id + self.user_id)
                            os.makedirs(patient_record_dir, exist_ok=True)
                            logging.info(f"Ensured record directory exists: {patient_record_dir}")
                            self.data_gather_process = subprocess.Popen(
                                ["ros2", "run", "my_cpp_py_pkg", "DataGather_node.py"],
                                preexec_fn=os.setsid
                            )
                            # time.sleep(10)
                            await asyncio.sleep(10)
                            # self.activate = True
                            self.web_data()
                            logging.info(f"Data gather process started for patient ID: {self.patient_id}")
                            response_dict = {"status": "success", "action": "data gather started", "message": "Data recording started."}

                    elif action == "stop_record":
                        logging.info("Attempting to stop data gather node.")
                        # self.patient_id = data.get("name")
                        # self.activate = False
                        # self.web_data()
                        # time.sleep(0.5)
                        await asyncio.sleep(0.5)
                        if self.data_gather_process:
                            logging.info(f"Terminating data gather process: {self.data_gather_process.pid}")
                            try:
                                os.killpg(os.getpgid(self.data_gather_process.pid), signal.SIGTERM)
                                self.data_gather_process.wait(timeout=10)
                                response_dict = {"status": "success", "message": "Data recording stopped."}
                                logging.info("Data gather process terminated successfully.")
                            except subprocess.TimeoutExpired:
                                logging.warning("Force killing data gather process due to timeout...")
                                os.killpg(os.getpgid(self.data_gather_process.pid), signal.SIGKILL)
                                response_dict = {"status": "error", "message": "Failed to stop recording gracefully."}
                            except Exception as e:
                                response_dict = {"status": "error", "message": f"Error stopping recording: {e}"}
                                logging.error(f"Error terminating data gather process: {e}")
                            finally:
                                self.data_gather_process = None
                        else:
                            response_dict = {"status": "error","action": "data record stop", "message": "No data gather process is currently running."}
                            logging.info("No data gather process to stop.")

                    elif action == "get_patient_records":
                        user_id = data.get("user_id")
                        self.patient_id = data.get("patient_id")
                        logging.info(f"Request to get records for patient ID: {self.patient_id}")

                        if not self.patient_id:
                            logging.error("Patient ID not provided for get_patient_records.")
                            response_dict = {"status": "error","action": "get_patient_records" , "message": "Patient ID is required."}
                            await websocket.send(json.dumps(response_dict))
                            continue

                        path = os.path.join(RECORD_DIR, self.patient_id)
                        patient_files = []
                        try:
                            if os.path.exists(path) and os.path.isdir(path):
                                files = os.listdir(path)
                                if files:
                                    for f in files:
                                        if f.endswith(".csv"):
                                            patient_files.append({"file_name": f})
                                    logging.info(f"Found {len(patient_files)} CSV files for patient {self.patient_id}.")
                                    response_dict = {
                                        "status": "success",
                                        "action": "get_patient_records",
                                        "patient_id": self.patient_id,
                                        "files": patient_files
                                        }
                                else:
                                    logging.info(f"No CSV files found for patient {self.patient_id}.")
                                    response_dict = {
                                        "status": "error",
                                        "action": "empty_record",
                                        "message": f"No records found for patient {self.patient_id}"
                                        }
                            else:
                                logging.warning(f"Record directory not found for patient {self.patient_id}: {path}")
                                response_dict = {
                                    "status": "error",
                                    "action": "directory_not_found",
                                    "message": f"Record directory for patient {self.patient_id} not found."
                                    }
                        except Exception as e:
                            logging.error(f"Error listing patient records: {e}")
                            response_dict = {
                                "status": "error",
                                "action": "server_error",
                                "message": str(e)
                                }

                    elif action == "download_file":
                        patient_id = data.get("patient_id")
                        file_name = data.get("file_name")
                        logging.info(f"Download request for file: {file_name} from patient {patient_id}")

                        if not patient_id or not file_name:
                            logging.error("Patient ID or file name not provided for download.")
                            response_dict = {"status": "error", "message": "Patient ID and file name are required."}
                            await websocket.send(json.dumps(response_dict))
                            continue

                        patient_dir = os.path.join(RECORD_DIR, patient_id)
                        file_path = os.path.join(patient_dir, file_name)

                        if os.path.exists(file_path) and os.path.isfile(file_path):
                            try:
                                file_size = os.path.getsize(file_path)
                                logging.info(f"Starting download of {file_name} ({file_size} bytes).")

                                response_dict = {
                                    "status": "success",
                                    "action": "file_info",
                                    "file_name": file_name,
                                    "file_size": file_size
                                    }
                                await websocket.send(json.dumps(response_dict))

                                async with aiofiles.open(file_path, "rb") as f:
                                    while True:
                                        chunk = await f.read(CHUNK_SIZE)
                                        if not chunk:
                                            break

                                        encoded_chunk = base64.b64encode(chunk).decode("utf-8")

                                        response_dict = {
                                            "status": "success",
                                            "action": "download_file",
                                            "file_name": file_name,
                                            "content": encoded_chunk
                                            }
                                        await websocket.send(json.dumps(response_dict))

                                response_dict = {
                                    "status": "success",
                                    "action": "end_download",
                                    "message": f"{file_name} downloaded successfully."
                                    }
                                logging.info(f"Finished downloading {file_name}.")
                            except Exception as e:
                                logging.error(f"Error during file download: {e}")
                                response_dict = {"status": "error", "message": f"Error during download: {e}"}
                        else:
                            logging.warning(f"File not found for download: {file_path}")
                            response_dict = {"status": "error", "message": f"File {file_name} not found."}

                    elif action == "delete_record":
                        patient_id = data.get("patient_id")
                        file_name = data.get("file_name")
                        logging.info(f"Delete request for file: {file_name} from patient {patient_id}")

                        if not patient_id or not file_name:
                            logging.error("Patient ID or file name not provided for delete_record.")
                            response_dict = {"status": "error", "message": "Patient ID and file name are required."}
                            await websocket.send(json.dumps(response_dict))
                            continue

                        path = os.path.join(RECORD_DIR, patient_id)
                        deleted_path = os.path.join(path, file_name)

                        if os.path.exists(deleted_path) and os.path.isfile(deleted_path):
                            try:
                                os.remove(deleted_path)
                                logging.info(f"File {deleted_path} deleted successfully.")
                                response_dict = {
                                    "status": "success",
                                    "action": "delete_record",
                                    "message": f"Record {file_name} deleted."
                                    }
                            except Exception as e:
                                logging.error(f"Error deleting file {deleted_path}: {e}")
                                response_dict = {"status": "error", "message": f"Error deleting file: {e}"}
                        else:
                            logging.warning(f"File not found for deletion: {deleted_path}")
                            response_dict = {
                                "status": "error",
                                "action": "delete_record",
                                "message": f"File {file_name} not found."
                                }

                    elif data.get("action") == "initialize":
                        logging.info("Initialization request received.")
                        self.initialization()
                        response_dict = {
                                "status": "success",
                                "action": "initialize"
                            }

                    elif data.get("action") == "advanced_params":
                        # user_id = data.get("user_id")
                        params = data.get("Advance Params")

                        self.wStopHipTh = float(params[0])
                        self.wStopKneeAngTh = float(params[1])
                        self.wStopCounterLim = int(params[2])
                        self.wStartHipTh = float(params[3])
                        self.wStartTimuXTh = float(params[4])
                        self.rlsTimuTh = float(params[5])
                        self.rhsHipTh = float(params[6])
                        self.hsWS = int(params[7])
                        self.lhoTimuTh = float(params[8])
                        self.lf2etKneeVelTh = float(params[9])
                        self.llsTimuTh = float(params[10])
                        self.lhsHipTh = float(params[11])
                        self.rhoTimuTh = float(params[12])
                        self.rf2etKneeVelTh = float(params[13])
                        self.sdStopHTh = float(params[14])
                        self.sdStopWS = int(params[15])
                        self.sdStopKneeAngTh = float(params[16])
                        self.sdStartTimuXTh = float(params[17]) * -1
                        self.sdStartKneeAngTh = float(params[18])
                        self.sdStartKneeVelTh = float(params[19])
                        self.sdStartHipTh = float(params[20])
                        self.stand2sitWS = int(params[21])
                        self.sdStartBimuTh = float(params[22]) * -1
                        self.sdMiddleKneeAngTh = float(params[23])
                        self.sdFinalKneeAngTh = float(params[24])
                        self.seatedWS = int(params[25])
                        self.seatedTimuTh = float(params[26])
                        self.seatedAddedKneeAng = float(params[27])
                        self.seated2suMinAllowKneeAng = float(params[28])
                        self.seated2suWS = int(params[29])
                        self.seated2suBimuTh = float(params[30]) * -1
                        self.timeRisePeak = float(params[31])
                        self.su2ssKneeAngTh = float(params[32])
                        self.su2ssWS = int(params[33])
                        self.su2ssKneeVelTh = float(params[34])
                        self.tStartTimuTh = float(params[35])
                        self.tStartBimuTh = float(params[36])
                        self.tMiddleTimuTh = float(params[37])
                        self.tMiddleBimuTh = float(params[38])
                        self.tFinalTimuTh = float(params[39])
                        self.tStopTimuTh = float(params[40])
                        self.tStopBimuTh = float(params[41])
                        self.tWS = int(params[42])

                        self.websocket_lmr_pub()
                        response_dict = {"status": "success", "action":"advanced_params"}

                    elif data.get("action") == "assist":
                        self.mode = data.get("mode")
                        if data.get("mode") == "Auto":
                            self.task = 1
                            self.thighLen = float (data.get("PT Params").get("thighLen", 0.0))
                            self.shankLen = float (data.get("PT Params").get("shankLen", 0.0))
                            self.assit_weight = float (data.get("PT Params").get("assit_weight", 0.0))
                            self.lfAngLim = float (data.get("PT Params").get("lfAngLim", 0.0)) * -1
                            self.rfAngLim = float (data.get("PT Params").get("rfAngLim", 0.0))
                            self.leAngLim = float (data.get("PT Params").get("leAngLim", 0.0)) * -1
                            self.reAngLim = float (data.get("PT Params").get("reAngLim", 0.0))
                            self.rfMinAllowAng = float (data.get("PT Params").get("rfMinAllowAng", 0.0))
                            self.lfMinAllowAng = float (data.get("PT Params").get("lfMinAllowAng", 0.0)) * -1
                            self.rfMaxTorque = float (data.get("PT Params").get("rfMaxTorque", 0.0))
                            self.rfK = float (data.get("PT Params").get("rfK", 0.0))
                            self.lfMaxTorque = float (data.get("PT Params").get("lfMaxTorque", 0.0))
                            self.lfK = float (data.get("PT Params").get("lfK", 0.0))
                            self.reMaxTorque = float (data.get("PT Params").get("reMaxTorque", 0.0))
                            self.reK = float (data.get("PT Params").get("reK", 0.0))
                            self.leMaxTorque = float (data.get("PT Params").get("leMaxTorque", 0.0))
                            self.leK = float (data.get("PT Params").get("leK", 0.0))
                            self.wREccMaxTorque = float (data.get("PT Params").get("wREccMaxTorque", 0.0))
                            self.wREccK = float (data.get("PT Params").get("wREccK", 0.0))
                            self.wLEccMaxTorque = float (data.get("PT Params").get("wLEccMaxTorque", 0.0))
                            self.wLEccK = float (data.get("PT Params").get("wLEccK", 0.0))
                            self.ssEccMaxTorque = float (data.get("PT Params").get("ssEccMaxTorque", 0.0))
                            self.ssEccK = float (data.get("PT Params").get("ssEccK", 0.0))
                            self.websocket_lmr_pub()
                            self.websocket_control_pub()
                            # asyncio.create_task(self.assist_response(websocket))
                            response_dict = {
                                "status": "success",
                                "action": "assist",
                                "mode": "Automatic"
                            }
                        elif data.get("mode") == "Squat":
                            self.task = 2
                            self.assit_weight = float (data.get("PT Params").get("assit_weight", 0.0))
                            self.ssEccMaxTorque = float (data.get("PT Params").get("ssEccMaxTorque", 0.0))
                            self.ssEccK = float (data.get("PT Params").get("ssEccK", 0.0))
                            self.websocket_lmr_pub()
                            self.websocket_control_pub()
                            # asyncio.create_task(self.assist_response(websocket))
                            response_dict = {
                                "status": "success",
                                "action": "assist",
                                "mode": "SQUAT"
                            }
                        elif data.get("mode") == "Sit2Stand":
                            self.task = 1
                            self.assit_weight = float (data.get("PT Params").get("assit_weight", 0.0))
                            self.ssEccMaxTorque = float (data.get("PT Params").get("ssEccMaxTorque", 0.0))
                            self.ssEccK = float (data.get("PT Params").get("ssEccK", 0.0))
                            self.websocket_lmr_pub()
                            self.websocket_control_pub()
                            # asyncio.create_task(self.assist_response(websocket))
                            response_dict = {
                                "status": "success",
                                "action": "assist",
                                "mode": "SIT_STAND"
                            }
                        elif data.get("mode") == "Zero":
                            self.task = 1
                            self.initialization()
                            self.websocket_lmr_pub()
                            self.websocket_control_pub()
                            # asyncio.create_task(self.assist_response(websocket))
                            response_dict = {
                                "status": "success",
                                "action": "assist",
                                "mode": "zero"
                            }
                        else:
                            response_dict = {
                                "status": "error",
                                "action": "Invalid Mode",
                                "message": "The provided assist mode is not valid."
                            }
                    elif data.get("action") == "add_patient":
                        user_id = data.get("user_id")
                        conn = None
                        try:
                            conn = sqlite3.connect(DB_PATH)
                            conn.row_factory = sqlite3.Row
                            cursor = conn.cursor()
                            cursor.execute("SELECT * FROM patients WHERE user_id = ?", (user_id,))
                            patient = cursor.fetchone()
                            if patient:
                                logging.warning(f"Patient {user_id} are existed.")
                                response_dict = {"status": "error", "message": f"Patient {user_id} are exist try another user_id"}
                            else:
                                cursor.execute("""
                                INSERT OR REPLACE INTO patients (
                                    user_id,name,gender,age,height,weight,lfAngLim,rfAngLim,reAngLim,leAngLim,thighLen,shankLen,rfMinAllowAng,lfMinAllowAng,wStopKneeAngTh,wStartHipTh,wStopHipTh,wStartTimuXTh,rlsTimuTh,rhsHipTh,rhoTimuTh,rf2etKneeVelTh,llsTimuTh,lhsHipTh,lhoTimuTh,lf2etKneeVelTh,tStartTimuTh,tStartBimuTh,tMiddleTimuTh,tMiddleBimuTh,tFinalTimuTh,tStopTimuTh,tStopBimuTh,sdStartTimuXTh,sdStartKneeAngTh,sdStartKneeVelTh,sdStartHipTh,sdStartBimuTh,sdMiddleKneeAngTh,sdFinalKneeAngTh,seatedTimuTh,seatedAddedKneeAng,seated2suMinAllowKneeAng,seated2suBimuTh,timeRisePeak,su2ssKneeAngTh,su2ssKneeVelTh,sdStopKneeAngTh,sdStopHTh,hsWS,wStopCounterLim,tWS,stand2sitWS,seatedWS,seated2suWS,su2ssWS,sdStopWS,rfMaxTorque,rfK,lfMaxTorque,lfK,reMaxTorque,reK,leMaxTorque,leK,wREccMaxTorque,wREccK,wLEccMaxTorque,wLEccK,ssEccMaxTorque,ssEccK,assit_weight
                                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                            """, (
                                data.get("user_id"), data.get("name"),
                                data.get("gender"), data.get("age"), data.get("height"), data.get("weight"),
                                -60.0,60.0,10.0,-10.0,0.45,0.54,10.0,-10.0,7.5,7.5,10.0,10.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,80.0,40.0,135.0,70.0,120.0,10.0,10.0,-10.0,5.0,0.0,22.0,-5.0,5.0,65.0,10.0,15.0,65.0,-30.0,0.15,15.0,10.0,10.0,5.0,5,200,100,11,50,11,20,100,
                                7.5, 0.5, 7.5, 0.5, 3.5, 0.5, 3.5, 0.5, 4.0, 0.5, 4.0, 0.5, 8.0, 0.25, 70.0
                            ))
                            conn.commit()
                            response_dict = {"status": "successfull","action":"add_patient"}
                        except sqlite3.Error as e:
                            logging.error(f"Database error when loading patient: {e}")
                            response_dict = {"status": "error", "message": f"Database error: {e}"}
                        finally:
                            if conn:
                                conn.close()
                    elif data.get("action") == "show_all_user":
                        conn = None
                        try:
                            conn = sqlite3.connect(DB_PATH)
                            conn.row_factory = sqlite3.Row
                            cursor = conn.cursor()

                            # Execute query to get ALL user_ids from patients table
                            cursor.execute("SELECT user_id, name FROM patients")

                            # Fetch all results and extract user_ids
                            rows = cursor.fetchall()
                            user_ids = [row['user_id'] for row in rows]
                            name = [row['name'] for row in rows]

                            response_dict = {
                                "action": "show_all_user",
                                "status": "success",
                                "user_ids": user_ids,  # List of all user IDs
                                "name": name
                            }

                        except sqlite3.Error as e:
                            response_dict = {
                                "action": "show_all_user",
                                "status": "error",
                                "message": f"Database error: {str(e)}"
                            }

                        finally:
                            if conn:
                                conn.close()
                    elif data.get("action") == "pt_params_save":
                        user_id = data.get("user_id")
                        thighLen = float (data.get("PT Params").get("thighLen", 0.0))
                        shankLen = float (data.get("PT Params").get("shankLen", 0.0))
                        assit_weight = float (data.get("PT Params").get("assit_weight", 0.0))
                        lfAngLim = float (data.get("PT Params").get("lfAngLim", 0.0)) * -1
                        rfAngLim = float (data.get("PT Params").get("rfAngLim", 0.0))
                        leAngLim = float (data.get("PT Params").get("leAngLim", 0.0)) * -1
                        reAngLim = float (data.get("PT Params").get("reAngLim", 0.0))
                        rfMinAllowAng = float (data.get("PT Params").get("rfMinAllowAng", 0.0))
                        lfMinAllowAng = float (data.get("PT Params").get("lfMinAllowAng", 0.0)) * -1
                        rfMaxTorque = float (data.get("PT Params").get("rfMaxTorque", 0.0))
                        rfK = float (data.get("PT Params").get("rfK", 0.0))
                        lfMaxTorque = float (data.get("PT Params").get("lfMaxTorque", 0.0))
                        lfK = float (data.get("PT Params").get("lfK", 0.0))
                        reMaxTorque = float (data.get("PT Params").get("reMaxTorque", 0.0))
                        reK = float (data.get("PT Params").get("reK", 0.0))
                        leMaxTorque = float (data.get("PT Params").get("leMaxTorque", 0.0))
                        leK = float (data.get("PT Params").get("leK", 0.0))
                        wREccMaxTorque = float (data.get("PT Params").get("wREccMaxTorque", 0.0))
                        wREccK = float (data.get("PT Params").get("wREccK", 0.0))
                        wLEccMaxTorque = float (data.get("PT Params").get("wLEccMaxTorque", 0.0))
                        wLEccK = float (data.get("PT Params").get("wLEccK", 0.0))
                        ssEccMaxTorque = float (data.get("PT Params").get("ssEccMaxTorque", 0.0))
                        ssEccK = float (data.get("PT Params").get("ssEccK", 0.0))
                        self.thighLen = thighLen
                        self.shankLen = shankLen
                        self.assit_weight = assit_weight
                        self.lfAngLim = lfAngLim
                        self.rfAngLim = rfAngLim
                        self.leAngLim = leAngLim
                        self.reAngLim = reAngLim
                        self.rfMinAllowAng = rfMinAllowAng
                        self.lfMinAllowAng = lfMinAllowAng
                        self.rfMaxTorque = rfMaxTorque
                        self.rfK = rfK
                        self.lfMaxTorque = lfMaxTorque
                        self.lfK = lfK
                        self.reMaxTorque = reMaxTorque
                        self.reK = reK
                        self.leMaxTorque = leMaxTorque
                        self.leK = leK
                        self.wREccMaxTorque = wREccMaxTorque
                        self.wREccK = wREccK
                        self.wLEccMaxTorque = wLEccMaxTorque
                        self.wLEccK = wLEccK
                        self.ssEccMaxTorque = ssEccMaxTorque
                        self.ssEccK = ssEccK
                        self.websocket_control_pub()
                        conn = None
                        try:
                            conn = sqlite3.connect(DB_PATH)
                            cursor = conn.cursor()

                            # SQL UPDATE query to modify only specific columns
                            sql_update_query = """
                            UPDATE patients
                            SET thighLen = ?, shankLen = ?, assit_weight = ?,
                                lfAngLim = ?, rfAngLim = ?, leAngLim = ?, reAngLim = ?,
                                rfMinAllowAng = ?, lfMinAllowAng = ?, rfMaxTorque = ?,
                                rfK = ?, lfMaxTorque = ?, lfK = ?, reMaxTorque = ?,
                                reK = ?, leMaxTorque = ?, leK = ?, wREccMaxTorque = ?,
                                wREccK = ?, wLEccMaxTorque = ?, wLEccK = ?,
                                ssEccMaxTorque = ?, ssEccK = ?
                            WHERE user_id = ?
                            """

                            # Parameters in the same order as the SET clause, with user_id last for WHERE
                            update_data = (
                                thighLen, shankLen, assit_weight, lfAngLim, rfAngLim,
                                leAngLim, reAngLim, rfMinAllowAng, lfMinAllowAng, rfMaxTorque,
                                rfK, lfMaxTorque, lfK, reMaxTorque, reK, leMaxTorque, leK,
                                wREccMaxTorque, wREccK, wLEccMaxTorque, wLEccK,
                                ssEccMaxTorque, ssEccK, user_id
                            )

                            cursor.execute(sql_update_query, update_data)
                            conn.commit()

                            # Check if any rows were affected
                            if cursor.rowcount > 0:
                                response_dict = {
                                    "action": "pt_params_set_response",
                                    "status": "success",
                                    "message": f"Parameters updated for user {user_id}"
                                }
                            else:
                                response_dict = {
                                    "action": "pt_params_set_response",
                                    "status": "error",
                                    "message": f"No user found with ID {user_id}"
                                }

                        except sqlite3.Error as e:
                            response_dict = {
                                "action": "pt_params_set_response",
                                "status": "error",
                                "message": f"Database error: {str(e)}"
                            }
                        finally:
                            if conn:
                                conn.close()

                    elif data.get("action") == "reset_pt_params":
                        # user_id = data.get("user_id")
                        thighLen = 0.45
                        shankLen = 0.54
                        assit_weight = 70.0
                        lfAngLim = -60.0
                        rfAngLim = 60.0
                        leAngLim = -10.0
                        reAngLim = 10.0
                        rfMinAllowAng = 10.0
                        lfMinAllowAng = -10.0
                        rfMaxTorque =  7.5
                        rfK =  0.5
                        lfMaxTorque = 7.5
                        lfK = 0.5
                        reMaxTorque =  3.5
                        reK = 0.5
                        leMaxTorque =  3.5
                        leK = 0.5
                        wREccMaxTorque = 4.0
                        wREccK =  0.2
                        wLEccMaxTorque = 4.0
                        wLEccK = 0.2
                        ssEccMaxTorque =  8.0
                        ssEccK = 0.25
                        self.thighLen = thighLen
                        self.shankLen = shankLen
                        self.assit_weight = assit_weight
                        self.lfAngLim = lfAngLim
                        self.rfAngLim = rfAngLim
                        self.leAngLim = leAngLim
                        self.reAngLim = reAngLim
                        self.rfMinAllowAng = rfMinAllowAng
                        self.lfMinAllowAng = lfMinAllowAng
                        self.rfMaxTorque = rfMaxTorque
                        self.rfK = rfK
                        self.lfMaxTorque = lfMaxTorque
                        self.lfK = lfK
                        self.reMaxTorque = reMaxTorque
                        self.reK = reK
                        self.leMaxTorque = leMaxTorque
                        self.leK = leK
                        self.wREccMaxTorque = wREccMaxTorque
                        self.wREccK = wREccK
                        self.wLEccMaxTorque = wLEccMaxTorque
                        self.wLEccK = wLEccK
                        self.ssEccMaxTorque = ssEccMaxTorque
                        self.ssEccK = ssEccK
                        self.websocket_control_pub()
                        # conn = None
                        # try:
                        #     conn = sqlite3.connect(DB_PATH)
                        #     cursor = conn.cursor()

                        #     # SQL UPDATE query to modify only specific columns
                        #     sql_update_query = """
                        #     UPDATE patients
                        #     SET thighLen = ?, shankLen = ?, assit_weight = ?,
                        #         lfAngLim = ?, rfAngLim = ?, leAngLim = ?, reAngLim = ?,
                        #         rfMinAllowAng = ?, lfMinAllowAng = ?, rfMaxTorque = ?,
                        #         rfK = ?, lfMaxTorque = ?, lfK = ?, reMaxTorque = ?,
                        #         reK = ?, leMaxTorque = ?, leK = ?, wREccMaxTorque = ?,
                        #         wREccK = ?, wLEccMaxTorque = ?, wLEccK = ?,
                        #         ssEccMaxTorque = ?, ssEccK = ?
                        #     WHERE user_id = ?
                        #     """

                        #     # Parameters in the same order as the SET clause, with user_id last for WHERE
                        #     update_data = (
                        #         thighLen, shankLen, assit_weight, lfAngLim, rfAngLim,
                        #         leAngLim, reAngLim, rfMinAllowAng, lfMinAllowAng, rfMaxTorque,
                        #         rfK, lfMaxTorque, lfK, reMaxTorque, reK, leMaxTorque, leK,
                        #         wREccMaxTorque, wREccK, wLEccMaxTorque, wLEccK,
                        #         ssEccMaxTorque, ssEccK, user_id
                        #     )

                        #     cursor.execute(sql_update_query, update_data)
                        #     conn.commit()

                            # Check if any rows were affected
                            # if cursor.rowcount > 0:
                        response_dict = {
                            "action": "reset_pt_params",
                            "pt_params":{
                            "thighLen": thighLen,
                            "shankLen": shankLen,
                            "assit_weight": assit_weight,
                            "lfAngLim": lfAngLim * -1,
                            "rfAngLim": rfAngLim,
                            "leAngLim": leAngLim * -1,
                            "reAngLim": reAngLim,
                            "rfMinAllowAng": rfMinAllowAng,
                            "lfMinAllowAng": lfMinAllowAng * -1,
                            "rfMaxTorque": rfMaxTorque,
                            "rfK": rfK,
                            "lfMaxTorque": lfMaxTorque,
                            "lfK": lfK,
                            "reMaxTorque": reMaxTorque,
                            "reK": reK,
                            "leMaxTorque": leMaxTorque,
                            "leK": leK,
                            "wREccMaxTorque": wREccMaxTorque,
                            "wREccK": wREccK,
                            "wLEccMaxTorque": wLEccMaxTorque,
                            "wLEccK": wLEccK,
                            "ssEccMaxTorque": ssEccMaxTorque,
                            "ssEccK": ssEccK
                        },
                            "status": "success",
                            "message": f"Parameters updated for user"
                        }
                        #     else:
                        #         response_dict = {
                        #             "action": "pt_params_set_response",
                        #             "status": "error",
                        #             "message": f"No user found with ID {user_id}"
                        #         }

                        # except sqlite3.Error as e:
                        #     response_dict = {
                        #         "action": "pt_params_set_response",
                        #         "status": "error",
                        #         "message": f"Database error: {str(e)}"
                        #     }
                        # finally:
                        #     if conn:
                        #         conn.close()
                    elif data.get("action") == "save_advance_params":
                        user_id = data.get("user_id")
                        params = data.get("Advance Params")

                        wStopHipTh = float(params[0])
                        wStopKneeAngTh = float(params[1])
                        wStopCounterLim = int(params[2])
                        wStartHipTh = float(params[3])
                        wStartTimuXTh = float(params[4])
                        rlsTimuTh = float(params[5])
                        rhsHipTh = float(params[6])
                        hsWS = int(params[7])
                        lhoTimuTh = float(params[8])
                        lf2etKneeVelTh = float(params[9])
                        llsTimuTh = float(params[10])
                        lhsHipTh = float(params[11])
                        rhoTimuTh = float(params[12])
                        rf2etKneeVelTh = float(params[13])
                        sdStopHTh = float(params[14])
                        sdStopWS = int(params[15])
                        sdStopKneeAngTh = float(params[16])
                        sdStartTimuXTh = float(params[17]) * -1
                        sdStartKneeAngTh = float(params[18])
                        sdStartKneeVelTh = float(params[19])
                        sdStartHipTh = float(params[20])
                        stand2sitWS = int(params[21])
                        sdStartBimuTh = float(params[22]) * -1
                        sdMiddleKneeAngTh = float(params[23])
                        sdFinalKneeAngTh = float(params[24])
                        seatedWS = int(params[25])
                        seatedTimuTh = float(params[26])
                        seatedAddedKneeAng = float(params[27])
                        seated2suMinAllowKneeAng = float(params[28])
                        seated2suWS = int(params[29])
                        seated2suBimuTh = float(params[30]) * -1
                        timeRisePeak = float(params[31])
                        su2ssKneeAngTh = float(params[32])
                        su2ssWS = int(params[33])
                        su2ssKneeVelTh = float(params[34])
                        tStartTimuTh = float(params[35])
                        tStartBimuTh = float(params[36])
                        tMiddleTimuTh = float(params[37])
                        tMiddleBimuTh = float(params[38])
                        tFinalTimuTh = float(params[39])
                        tStopTimuTh = float(params[40])
                        tStopBimuTh = float(params[41])
                        tWS = int(params[42])
                        self.wStopKneeAngTh= wStopKneeAngTh
                        self.wStopHipTh= wStopHipTh
                        # self.wStopKneeAngTh= wStopKneeAngTh
                        self.wStopCounterLim= wStopCounterLim
                        self.wStartHipTh= wStartHipTh
                        self.wStartTimuXTh= wStartTimuXTh
                        self.rlsTimuTh= rlsTimuTh
                        self.rhsHipTh= rhsHipTh
                        self.hsWS= hsWS
                        self.lhoTimuTh= lhoTimuTh
                        self.lf2etKneeVelTh= lf2etKneeVelTh
                        self.llsTimuTh= llsTimuTh
                        self.lhsHipTh= lhsHipTh
                        self.rhoTimuTh= rhoTimuTh
                        self.rf2etKneeVelTh= rf2etKneeVelTh
                        self.sdStopHTh= sdStopHTh
                        self.sdStopWS= sdStopWS
                        self.sdStopKneeAngTh= sdStopKneeAngTh
                        self.sdStartTimuXTh= sdStartTimuXTh
                        self.sdStartKneeAngTh= sdStartKneeAngTh
                        self.sdStartKneeVelTh= sdStartKneeVelTh
                        self.sdStartHipTh= sdStartHipTh
                        self.stand2sitWS= stand2sitWS
                        self.sdStartBimuTh= sdStartBimuTh
                        self.sdMiddleKneeAngTh= sdMiddleKneeAngTh
                        self.sdFinalKneeAngTh= sdFinalKneeAngTh
                        self.seatedWS= seatedWS
                        self.seatedTimuTh= seatedTimuTh
                        self.seatedAddedKneeAng= seatedAddedKneeAng
                        self.seated2suMinAllowKneeAng= seated2suMinAllowKneeAng
                        self.seated2suWS= seated2suWS
                        self.seated2suBimuTh= seated2suBimuTh
                        self.timeRisePeak= timeRisePeak
                        self.su2ssKneeAngTh= su2ssKneeAngTh
                        self.su2ssWS= su2ssWS
                        self.su2ssKneeVelTh= su2ssKneeVelTh
                        self.tStartTimuTh= tStartTimuTh
                        self.tStartBimuTh= tStartBimuTh
                        self.tMiddleTimuTh= tMiddleTimuTh
                        self.tMiddleBimuTh= tMiddleBimuTh
                        self.tFinalTimuTh= tFinalTimuTh
                        self.tStopTimuTh= tStopTimuTh
                        self.tStopBimuTh= tStopBimuTh
                        self.tWS= tWS
                        self.websocket_lmr_pub()

                        conn = None
                        try:
                            conn = sqlite3.connect(DB_PATH)
                            cursor = conn.cursor()

                            # SQL UPDATE query to modify only specific columns
                            sql_update_query = """
                            UPDATE patients
                            SET wStopKneeAngTh = ?,wStartHipTh = ?,wStopHipTh = ?,wStartTimuXTh = ?,rlsTimuTh = ?,rhsHipTh = ?,rhoTimuTh = ?,rf2etKneeVelTh = ?,llsTimuTh = ?,lhsHipTh = ?,lhoTimuTh = ?,lf2etKneeVelTh = ?,tStartTimuTh = ?,tStartBimuTh = ?,tMiddleTimuTh = ?,tMiddleBimuTh = ?,tFinalTimuTh = ?,tStopTimuTh = ?,tStopBimuTh = ?,sdStartTimuXTh = ?,sdStartKneeAngTh = ?,sdStartKneeVelTh = ?,sdStartHipTh = ?,sdStartBimuTh = ?,sdMiddleKneeAngTh = ?,sdFinalKneeAngTh = ?,seatedTimuTh = ?,seatedAddedKneeAng = ?,seated2suMinAllowKneeAng = ?,seated2suBimuTh = ?,timeRisePeak = ?,su2ssKneeAngTh = ?,su2ssKneeVelTh = ?,sdStopKneeAngTh = ?,sdStopHTh = ?,hsWS = ?,wStopCounterLim = ?,tWS = ?,stand2sitWS = ?,seatedWS = ?,seated2suWS = ?,su2ssWS = ?,sdStopWS = ?
                            WHERE user_id = ?
                            """

                            # Parameters in the same order as the SET clause, with user_id last for WHERE
                            update_data = (
                                wStopKneeAngTh,wStartHipTh,wStopHipTh,wStartTimuXTh,rlsTimuTh,rhsHipTh,rhoTimuTh,rf2etKneeVelTh,llsTimuTh,lhsHipTh,lhoTimuTh,lf2etKneeVelTh,tStartTimuTh,tStartBimuTh,tMiddleTimuTh,tMiddleBimuTh,tFinalTimuTh,tStopTimuTh,tStopBimuTh,sdStartTimuXTh,sdStartKneeAngTh,sdStartKneeVelTh,sdStartHipTh,sdStartBimuTh,sdMiddleKneeAngTh,sdFinalKneeAngTh,seatedTimuTh,seatedAddedKneeAng,seated2suMinAllowKneeAng,seated2suBimuTh,timeRisePeak,su2ssKneeAngTh,su2ssKneeVelTh,sdStopKneeAngTh,sdStopHTh,hsWS,wStopCounterLim,tWS,stand2sitWS,seatedWS,seated2suWS,su2ssWS,sdStopWS,user_id
                            )

                            cursor.execute(sql_update_query, update_data)
                            conn.commit()

                            # Check if any rows were affected
                            if cursor.rowcount > 0:
                                response_dict = {
                                    "action": "save_advance_params",
                                    "status": "success",
                                    "message": f"Parameters updated for user {user_id}"
                                }
                            else:
                                response_dict = {
                                    "action": "save_advance_params",
                                    "status": "error",
                                    "message": f"No user found with ID {user_id}"
                                }

                        except sqlite3.Error as e:
                            response_dict = {
                                "action": "save_advance_params",
                                "status": "error",
                                "message": f"Database error: {str(e)}"
                            }
                        finally:
                            if conn:
                                conn.close()
                    elif data.get("action") == "reset_advance_params":
                        # user_id = data.get("user_id")
                        wStopKneeAngTh = 7.5
                        wStartHipTh = 7.5
                        wStopHipTh = 10.0
                        wStartTimuXTh = 10.0
                        rlsTimuTh = 0.0
                        rhsHipTh = 0.0
                        rhoTimuTh = 0.0
                        rf2etKneeVelTh = 0.0
                        llsTimuTh = 0.0
                        lhsHipTh = 0.0
                        lhoTimuTh = 0.0
                        lf2etKneeVelTh = 0.0
                        tStartTimuTh = 80.0
                        tStartBimuTh = 40.0
                        tMiddleTimuTh = 135.0
                        tMiddleBimuTh = 70.0
                        tFinalTimuTh = 120.0
                        tStopTimuTh = 10.0
                        tStopBimuTh = 10.0
                        sdStartTimuXTh = -10.0
                        sdStartKneeAngTh = 5.0
                        sdStartKneeVelTh = 0.0
                        sdStartHipTh = 22.0
                        sdStartBimuTh = -5.0
                        sdMiddleKneeAngTh = 5.0
                        sdFinalKneeAngTh = 65.0
                        seatedTimuTh = 10.0
                        seatedAddedKneeAng = 15.0
                        seated2suMinAllowKneeAng = 65.0
                        seated2suBimuTh = -30.0
                        timeRisePeak = 0.15
                        su2ssKneeAngTh = 15.0
                        su2ssKneeVelTh = 10.0
                        sdStopKneeAngTh = 10.0
                        sdStopHTh = 5.0
                        hsWS = 5
                        wStopCounterLim = 200
                        tWS = 100
                        stand2sitWS = 11
                        seatedWS = 50
                        seated2suWS = 11
                        su2ssWS = 20
                        sdStopWS = 100
                        self.wStopKneeAngTh = wStopKneeAngTh
                        self.wStopHipTh = wStopHipTh
                        self.wStopKneeAngTh = wStopKneeAngTh
                        self.wStopCounterLim = wStopCounterLim
                        self.wStartHipTh = wStartHipTh
                        self.wStartTimuXTh = wStartTimuXTh
                        self.rlsTimuTh = rlsTimuTh
                        self.rhsHipTh = rhsHipTh
                        self.hsWS = hsWS
                        self.lhoTimuTh = lhoTimuTh
                        self.lf2etKneeVelTh = lf2etKneeVelTh
                        self.llsTimuTh = llsTimuTh
                        self.lhsHipTh = lhsHipTh
                        self.rhoTimuTh = rhoTimuTh
                        self.rf2etKneeVelTh = rf2etKneeVelTh
                        self.sdStopHTh = sdStopHTh
                        self.sdStopWS = sdStopWS
                        self.sdStopKneeAngTh = sdStopKneeAngTh
                        self.sdStartTimuXTh = sdStartTimuXTh
                        self.sdStartKneeAngTh = sdStartKneeAngTh
                        self.sdStartKneeVelTh = sdStartKneeVelTh
                        self.sdStartHipTh = sdStartHipTh
                        self.stand2sitWS = stand2sitWS
                        self.sdStartBimuTh = sdStartBimuTh
                        self.sdMiddleKneeAngTh = sdMiddleKneeAngTh
                        self.sdFinalKneeAngTh = sdFinalKneeAngTh
                        self.seatedWS = seatedWS
                        self.seatedTimuTh = seatedTimuTh
                        self.seatedAddedKneeAng = seatedAddedKneeAng
                        self.seated2suMinAllowKneeAng = seated2suMinAllowKneeAng
                        self.seated2suWS = seated2suWS
                        self.seated2suBimuTh = seated2suBimuTh
                        self.timeRisePeak = timeRisePeak
                        self.su2ssKneeAngTh = su2ssKneeAngTh
                        self.su2ssWS = su2ssWS
                        self.su2ssKneeVelTh = su2ssKneeVelTh
                        self.tStartTimuTh = tStartTimuTh
                        self.tStartBimuTh = tStartBimuTh
                        self.tMiddleTimuTh = tMiddleTimuTh
                        self.tMiddleBimuTh = tMiddleBimuTh
                        self.tFinalTimuTh = tFinalTimuTh
                        self.tStopTimuTh = tStopTimuTh
                        self.tStopBimuTh = tStopBimuTh
                        self.tWS = tWS
                        self.websocket_lmr_pub()
                        # conn = None
                        # try:
                        #     conn = sqlite3.connect(DB_PATH)
                        #     cursor = conn.cursor()

                        #     # SQL UPDATE query to modify only specific columns
                        #     sql_update_query = """
                        #     UPDATE patients
                        #     SET wStopKneeAngTh = ?, wStartHipTh = ?, wStopHipTh = ?, wStartTimuXTh = ?, rlsTimuTh = ?, rhsHipTh = ?, rhoTimuTh = ?, rf2etKneeVelTh = ?, llsTimuTh = ?, lhsHipTh = ?, lhoTimuTh = ?, lf2etKneeVelTh = ?, tStartTimuTh = ?, tStartBimuTh = ?, tMiddleTimuTh = ?, tMiddleBimuTh = ?, tFinalTimuTh = ?, tStopTimuTh = ?, tStopBimuTh = ?, sdStartTimuXTh = ?, sdStartKneeAngTh = ?, sdStartKneeVelTh = ?, sdStartHipTh = ?, sdStartBimuTh = ?, sdMiddleKneeAngTh = ?, sdFinalKneeAngTh = ?, seatedTimuTh = ?, seatedAddedKneeAng = ?, seated2suMinAllowKneeAng = ?, seated2suBimuTh = ?, timeRisePeak = ?, su2ssKneeAngTh = ?, su2ssKneeVelTh = ?, sdStopKneeAngTh = ?, sdStopHTh = ?, hsWS = ?, wStopCounterLim = ?, tWS = ?, stand2sitWS = ?, seatedWS = ?, seated2suWS = ?, su2ssWS = ?, sdStopWS = ?
                        #     WHERE user_id = ?
                        #     """

                        #     # Parameters in the same order as the SET clause, with user_id last for WHERE
                        #     update_data = (
                        #         wStopKneeAngTh, wStartHipTh, wStopHipTh, wStartTimuXTh, rlsTimuTh, rhsHipTh, rhoTimuTh, rf2etKneeVelTh, llsTimuTh, lhsHipTh, lhoTimuTh, lf2etKneeVelTh, tStartTimuTh, tStartBimuTh, tMiddleTimuTh, tMiddleBimuTh, tFinalTimuTh, tStopTimuTh, tStopBimuTh, sdStartTimuXTh, sdStartKneeAngTh, sdStartKneeVelTh, sdStartHipTh, sdStartBimuTh, sdMiddleKneeAngTh, sdFinalKneeAngTh, seatedTimuTh, seatedAddedKneeAng, seated2suMinAllowKneeAng, seated2suBimuTh, timeRisePeak, su2ssKneeAngTh, su2ssKneeVelTh, sdStopKneeAngTh, sdStopHTh, hsWS, wStopCounterLim, tWS, stand2sitWS, seatedWS, seated2suWS, su2ssWS, sdStopWS, user_id
                        #     )

                        #     cursor.execute(sql_update_query, update_data)
                        #     conn.commit()
                        params = [-100] * 43
                        params[1] = wStopKneeAngTh
                        params[0] = wStopHipTh
                        params[1] = wStopKneeAngTh
                        params[2] = wStopCounterLim
                        params[3] = wStartHipTh
                        params[4] = wStartTimuXTh
                        params[5] = rlsTimuTh
                        params[6] = rhsHipTh
                        params[7] = hsWS
                        params[8] = lhoTimuTh
                        params[9] = lf2etKneeVelTh
                        params[10] = llsTimuTh
                        params[11] = lhsHipTh
                        params[12] = rhoTimuTh
                        params[13] = rf2etKneeVelTh
                        params[14] = sdStopHTh
                        params[15] = sdStopWS
                        params[16] = sdStopKneeAngTh
                        params[17] = sdStartTimuXTh * -1
                        params[18] = sdStartKneeAngTh
                        params[19] = sdStartKneeVelTh
                        params[20] = sdStartHipTh
                        params[21] = stand2sitWS
                        params[22] = sdStartBimuTh * -1
                        params[23] = sdMiddleKneeAngTh
                        params[24] = sdFinalKneeAngTh
                        params[25] = seatedWS
                        params[26] = seatedTimuTh
                        params[27] = seatedAddedKneeAng
                        params[28] = seated2suMinAllowKneeAng
                        params[29] = seated2suWS
                        params[30] = seated2suBimuTh * -1
                        params[31] = timeRisePeak
                        params[32] = su2ssKneeAngTh
                        params[33] = su2ssWS
                        params[34] = su2ssKneeVelTh
                        params[35] = tStartTimuTh
                        params[36] = tStartBimuTh
                        params[37] = tMiddleTimuTh
                        params[38] = tMiddleBimuTh
                        params[39] = tFinalTimuTh
                        params[40] = tStopTimuTh
                        params[41] = tStopBimuTh
                        params[42] = tWS
                            # Check if any rows were affected
                        # if cursor.rowcount > 0:
                        response_dict = {"status": "success", "action": "reset_advance_params","params": params}
                        # else:
                        #     response_dict = {
                        #         "action": "reset_advance_params",
                        #         "status": "error",
                        #         "message": f"No user found with ID {user_id}"
                        #     }

                        # except sqlite3.Error as e:
                        #     response_dict = {
                        #         "action": "reset_advance_params",
                        #         "status": "error",
                        #         "message": f"Database error: {str(e)}"
                        #     }
                        # finally:
                        #     if conn:
                        #     conn.close()
                    elif data.get("action") == "sersors_feedback":
                        sen_ids = self.get_can_ids()
                        self.check_get_can_ids(sen_ids)
                        response_dict = {"status": "success", "action": "sersors_feedback", "fsr1_flag": self.fsr1_flag, "fsr2_flag": self.fsr2_flag, "enc_right": self.enc_right_flag, "enc_left": self.enc_left_flag, "Imu_thigh_right": self.Imu_thigh_right_flag, "Imu_thigh_left": self.Imu_thigh_left_flag, "Imu_back": self.Imu_back_flag, "motor_right": self.motor_right_flag, "motor_left": self.motor_left_flag}
                    else:
                        logging.warning(f"Unknown action received: {action}")
                        response_dict = {"status": "error", "action": f"Unknown action: {action}"}

                    await websocket.send(json.dumps(response_dict))
                    logging.info(f"Sent response: {json.dumps(response_dict)}")

                except json.JSONDecodeError as e:
                    logging.error(f"Invalid JSON received from client: {message} - Error: {e}")
                    await websocket.send(json.dumps({"status": "error", "message": "Invalid JSON received."}))
                except Exception as e:
                    logging.error(f"An unexpected error occurred in handle_client: {e}")
                    await websocket.send(json.dumps({"status": "error", "message": f"Server error: {e}"}))

        except websockets.exceptions.ConnectionClosed as e:
            self.disable()
            logging.info(f"Client disconnected: {e}")
        except Exception as e:
            logging.critical(f"Critical error in WebSocket server connection: {e}")


async def start_websocket_server(node):

    try:
        server = await websockets.serve(node.handle_client, WS_HOST, 1383)
        logging.info("WebSocket server started on ws://%s:1383", WS_HOST)
        await server.wait_closed()
    except Exception as e:
        logging.critical(f"Failed to start WebSocket server: {e}")

def main(args=None):

    rclpy.init(args=args)
    node = Websocket_server_node()

    init_db()

    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    loop = asyncio.get_event_loop()
    try:
        loop.run_until_complete(start_websocket_server(node))
    except KeyboardInterrupt:
        logging.info("Server interrupted by user (Ctrl+C).")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        ros_thread.join()
        logging.info("Application shut down cleanly.")

if __name__ == "__main__":
    main()
