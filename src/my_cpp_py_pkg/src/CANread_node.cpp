#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#include <chrono>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "tutorial_interfaces/msg/ca_nrespond.hpp"

using namespace std::chrono_literals;
using namespace std;
// Mutex to protect concurrent access to shared resources
std::mutex mutex;

std::string canInterface = "can0";  // Adjust the interface name as needed

int motor_ids[2] = {0x0, 0x2};
int CAN_Socket;

long long nanoseconds_time = 0;
long long elapsed_time = 0;
long long start_time = 0;

long long time_drevative = 100;
long long last_time = 0;

std::ofstream csv_file_;

int Gyro_flag[3] = {0, 0, 0};
int Acc_flag[3] = {0, 0, 0};
int enc_flag[2] = {0, 0};
int motor_flag[2] = {0, 0};
int fsr_flag[4] = {0, 0, 0, 0};
///////////////imu var
float back_ax = 0, back_ay = 0, back_az = 0, back_gx = 0, back_gy = 0, back_gz = 0;
float right_ax = 0, right_ay = 0, right_az = 0, right_gx = 0, right_gy = 0, right_gz = 0;
float left_ax = 0, left_ay = 0, left_az = 0, left_gx = 0, left_gy = 0, left_gz = 0;
///////////////encoder var
float right_enc = 0, Left_enc = 0;
///////////////motor var
float motor_position_right = 0, motor_velocity_right = 0, motor_Torque_right = 0, motor_position_Left = 0, motor_velocity_Left = 0, motor_Torque_Left = 0;
///////////////fsr var
int fsr[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
///////////////sum bias remove var
float sum_back_gx = 0, sum_back_gy = 0, sum_back_gz = 0, sum_back_ax = 0, sum_back_ay = 0,sum_back_az = 0;
float sum_right_ax = 0, sum_right_ay = 0, sum_right_az = 0, sum_right_gx = 0, sum_right_gy = 0, sum_right_gz = 0;
float sum_Left_ax = 0, sum_Left_ay = 0, sum_Left_az = 0, sum_Left_gx = 0, sum_Left_gy = 0, sum_Left_gz = 0;

float sum_motor_right_pos = 0, sum_motor_right_vel = 0;
float sum_motor_Left_pos = 0, sum_motor_Left_vel = 0;

float sum_right_enc = 0;
float sum_Left_enc = 0;
/////////////////////////////////////////////////////////////// Function to get
/// current real-time in nanoseconds
long long getCurrentTimeNanoseconds() {
  struct timespec currentTime;
  clock_gettime(CLOCK_REALTIME, &currentTime);
  return currentTime.tv_sec * 1000000000LL + currentTime.tv_nsec;
}
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
float uint_to_float(int x_int, float x_min, float x_max, int bits) {
  /// converts unsigned int to float, given range and number of bits ///
  float span = x_max - x_min;
  float offset = x_min;
  return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/// @brief /////////////////////////////////////////////////////////////////////
/// @param CAN_reply_msg
/// @param motor_response /
void decodeMotorFrame(const unsigned char* CAN_reply_msg, float* response) {
  // Unpack ints from CAN buffer
  int id = CAN_reply_msg[0];
  int p_int = (CAN_reply_msg[1] << 8) | CAN_reply_msg[2];
  int v_int = (CAN_reply_msg[3] << 4) | (CAN_reply_msg[4] >> 4);
  int i_int = ((CAN_reply_msg[4] & 0xF) << 8) | CAN_reply_msg[5];
  // Convert unsigned ints to floats
  float P = uint_to_float(p_int, -12.5f, 12.5f, 16);
  float V = uint_to_float(v_int, -50.0f, 50.0f, 12);
  float T = uint_to_float(i_int, -65.0f, 65.0f, 12);
  // Assign the results to the motor_response array
  response[0] = id;
  response[1] = P;
  response[2] = V;
  response[3] = T;
  response[4] = 0;
  response[5] = 1;  // flag
}

#define ACCEL_LEFT_CAN_ID 0x404
#define ACCEL_RIGHT_CAN_ID 0x403
#define ACCEL_BACK_CAN_ID 0x601
#define GYRO_LEFT_CAN_ID 0x402
#define GYRO_RIGHT_CAN_ID 0x401
#define GYRO_BACK_CAN_ID 0x600
#define MOTOR_RIGHT_CAN_ID 0x0
#define MOTOR_LEFT_CAN_ID 0x2
#define ENCODER_RIGHT_CAN_ID 0x501
#define ENCODER_LEFT_CAN_ID 0x502
#define FSR_1_RIGHT_CAN_ID 0x300
#define FSR_2_RIGHT_CAN_ID 0x301
#define FSR_1_LEFT_CAN_ID 0x302
#define FSR_2_LEFT_CAN_ID 0x303

//////////////////////////////////////////////////////////////////////////////////
// Function to decode the sensor data using a specific method
void decodeSensorData(const can_frame& frame) {
float decoded_response[6];
//////////////////////////////////////////////////////////////////////////////////encoder right
  if (frame.can_id == ENCODER_RIGHT_CAN_ID) {
    uint16_t raw_encoder =
    ((uint16_t)(frame.data[1] & 0x0F) << 8) |
    (uint16_t)frame.data[0];
    right_enc = ((float)raw_encoder * 360.0f) / 4096.0f;
    enc_flag[0] = 1;}
//////////////////////////////////////////////////////////////////////////////////encoder right
  if (frame.can_id == ENCODER_LEFT_CAN_ID) {
    uint16_t raw_encoder =
    ((uint16_t)(frame.data[1] & 0x0F) << 8) |
    (uint16_t)frame.data[0];
    Left_enc = ((float)raw_encoder * 360.0f) / 4096.0f;
    enc_flag[1] = 1;}
//////////////////////////////////////////////////////////////////////////////////Motor right & Left
  if ((frame.can_id == MOTOR_LEFT_CAN_ID ||
    frame.can_id == MOTOR_RIGHT_CAN_ID) &&
    frame.data[0] != 0x3) {
    decodeMotorFrame(frame.data, decoded_response);
    if (frame.can_id == MOTOR_RIGHT_CAN_ID) {
      motor_position_right = decoded_response[1];
      motor_velocity_right = decoded_response[2];
      motor_Torque_right = decoded_response[3];
      motor_flag[0] = 1;}
    else if (frame.can_id == MOTOR_LEFT_CAN_ID) {
      motor_position_Left = decoded_response[1];
      motor_velocity_Left = decoded_response[2];
      motor_Torque_Left = decoded_response[3];
      motor_flag[1] = 1;
    }
  }
//////////////////////////////////////////////////////////////////////////////////IMU right
////////////////////////////////////////////gyro_IMU right

if (frame.can_id == GYRO_RIGHT_CAN_ID) {  /// DLC7-------> GX GY GZ
    int right_gx_temp = (float)((frame.data[0] * 256) + frame.data[1]);
    int right_gy_temp = (float)((frame.data[2] * 256) + frame.data[3]);
    int right_gz_temp = (float)((frame.data[4] * 256) + frame.data[5]);
    int right_sign_temp_gyro = (int)(frame.data[6]);
    if (right_sign_temp_gyro == 1) {
      right_gx = -right_gx_temp / 131.0;
      right_gy = right_gy_temp / 131.0;
      right_gz = right_gz_temp / 131.0;}
    else if (right_sign_temp_gyro == 2) {
      right_gx = right_gx_temp / 131.0;
      right_gy = -right_gy_temp / 131.0;
      right_gz = right_gz_temp / 131.0;}
    else if (right_sign_temp_gyro == 3) {
      right_gx = -right_gx_temp / 131.0;
      right_gy = -right_gy_temp / 131.0;
      right_gz = right_gz_temp / 131.0;}
    else if (right_sign_temp_gyro == 4) {
      right_gx = right_gx_temp / 131.0;
      right_gy = right_gy_temp / 131.0;
      right_gz = -right_gz_temp / 131.0;}
    else if (right_sign_temp_gyro == 5) {
      right_gx = -right_gx_temp / 131.0;
      right_gy = right_gy_temp / 131.0;
      right_gz = -right_gz_temp / 131.0;}
    else if (right_sign_temp_gyro == 6) {
      right_gx = right_gx_temp / 131.0;
      right_gy = -right_gy_temp / 131.0;
      right_gz = -right_gz_temp / 131.0;}
    else if (right_sign_temp_gyro == 7) {
      right_gx = -right_gx_temp / 131.0;
      right_gy = -right_gy_temp / 131.0;
      right_gz = -right_gz_temp / 131.0;}
    else if (right_sign_temp_gyro == 0) {
      right_gx = right_gx_temp / 131.0;
      right_gy = right_gy_temp / 131.0;
      right_gz = right_gz_temp / 131.0;
    }Gyro_flag[0] = 1;
  }
////////////////////////////////////////////ACC_IMU right
  else if (frame.can_id ==ACCEL_RIGHT_CAN_ID) {  /// DLC=8---------->   ACC X   &    ACC Y
    int right_ax_temp = (float)((frame.data[0] << 8) | frame.data[1]);
    int right_ay_temp = (float)((frame.data[2] << 8) | frame.data[3]);
    int right_az_temp = (float)((frame.data[4] << 8) | frame.data[5]);
    int right_sign_temp_ACC = (int)(frame.data[6]);
    if (right_sign_temp_ACC == 1) {
      right_ax = -right_ax_temp / 16384.0;
      right_ay = right_ay_temp / 16384.0;
      right_az = right_az_temp / 16384.0;}
    else if (right_sign_temp_ACC == 2) {
      right_ax = right_ax_temp / 16384.0;
      right_ay = -right_ay_temp / 16384.0;
      right_az = right_az_temp / 16384.0;}
    else if (right_sign_temp_ACC == 3) {
      right_ax = -right_ax_temp / 16384.0;
      right_ay = -right_ay_temp / 16384.0;
      right_az = right_az_temp / 16384.0;}
    else if (right_sign_temp_ACC == 4) {
      right_ax = right_ax_temp / 16384.0;
      right_ay = right_ay_temp / 16384.0;
      right_az = -right_az_temp / 16384.0;}
    else if (right_sign_temp_ACC == 5) {
      right_ax = -right_ax_temp / 16384.0;
      right_ay = right_ay_temp / 16384.0;
      right_az = -right_az_temp / 16384.0;}
    else if (right_sign_temp_ACC == 6) {
      right_ax = right_ax_temp / 16384.0;
      right_ay = -right_ay_temp / 16384.0;
      right_az = -right_az_temp / 16384.0;}
    else if (right_sign_temp_ACC == 7) {
      right_ax = -right_ax_temp / 16384.0;
      right_ay = -right_ay_temp / 16384.0;
      right_az = -right_az_temp / 16384.0;}
    else if (right_sign_temp_ACC == 0) {
      right_ax = right_ax_temp / 16384.0;
      right_ay = right_ay_temp / 16384.0;
      right_az = right_az_temp / 16384.0;
    }
    Acc_flag[0] = 1;
  }
///////////////////////////////////////////////////////////////////////////////// imu left leg
////////////////////////////////////////////gyro_IMU Left
  if (frame.can_id == GYRO_LEFT_CAN_ID) {  /// DLC7-------> GX GY GZ
    int Left_gx_temp = (float)((frame.data[0] * 256) + frame.data[1]);
    int Left_gy_temp = (float)((frame.data[2] * 256) + frame.data[3]);
    int Left_gz_temp = (float)((frame.data[4] * 256) + frame.data[5]);
    int Left_sign_temp_gyro= (int)(frame.data[6]);
    if (Left_sign_temp_gyro== 1) {
      left_gx = -Left_gx_temp / 131.0;
      left_gy = Left_gy_temp / 131.0;
      left_gz = Left_gz_temp / 131.0;}
    else if (Left_sign_temp_gyro== 2) {
      left_gx = Left_gx_temp / 131.0;
      left_gy = -Left_gy_temp / 131.0;
      left_gz = Left_gz_temp / 131.0;}
    else if (Left_sign_temp_gyro== 3) {
      left_gx = -Left_gx_temp / 131.0;
      left_gy = -Left_gy_temp / 131.0;
      left_gz = Left_gz_temp / 131.0;}
    else if (Left_sign_temp_gyro== 4) {
      left_gx = Left_gx_temp / 131.0;
      left_gy = Left_gy_temp / 131.0;
      left_gz = -Left_gz_temp / 131.0; }
    else if (Left_sign_temp_gyro== 5) {
      left_gx = -Left_gx_temp / 131.0;
      left_gy = Left_gy_temp / 131.0;
      left_gz = -Left_gz_temp / 131.0; }
    else if (Left_sign_temp_gyro== 6) {
      left_gx = Left_gx_temp / 131.0;
      left_gy = -Left_gy_temp / 131.0;
      left_gz = -Left_gz_temp / 131.0;}
    else if (Left_sign_temp_gyro== 7) {
      left_gx = -Left_gx_temp / 131.0;
      left_gy = -Left_gy_temp / 131.0;
      left_gz = -Left_gz_temp / 131.0;}
    else if (Left_sign_temp_gyro== 0) {
      left_gx = Left_gx_temp / 131.0;
      left_gy = Left_gy_temp / 131.0;
      left_gz = Left_gz_temp / 131.0;}
    Gyro_flag[1] = 1;
  }
  ////////////////////////////////////////////ACC_IMU left
  else if (frame.can_id ==ACCEL_LEFT_CAN_ID) {  /// DLC=8---------->   ACC X   &    ACC Y
    int Left_ax_temp = (float)((frame.data[0] << 8) | frame.data[1]);
    int Left_ay_temp = (float)((frame.data[2] << 8) | frame.data[3]);
    int Left_az_temp = (float)((frame.data[4] << 8) | frame.data[5]);
    int Left_sign_temp_ACC = (int)(frame.data[6]);
    if (Left_sign_temp_ACC == 1) {
      left_ax = -Left_ax_temp / 16384.0;
      left_ay = Left_ay_temp / 16384.0;
      left_az = Left_az_temp / 16384.0;}
    else if (Left_sign_temp_ACC == 2) {
      left_ax = Left_ax_temp / 16384.0;
      left_ay = -Left_ay_temp / 16384.0;
      left_az = Left_az_temp / 16384.0;}
    else if (Left_sign_temp_ACC == 3) {
      left_ax = -Left_ax_temp / 16384.0;
      left_ay = -Left_ay_temp / 16384.0;
      left_az = Left_az_temp / 16384.0;}
    else if (Left_sign_temp_ACC == 4) {
      left_ax = Left_ax_temp / 16384.0;
      left_ay = Left_ay_temp / 16384.0;
      left_az = -Left_az_temp / 16384.0;}
    else if (Left_sign_temp_ACC == 5) {
      left_ax = -Left_ax_temp / 16384.0;
      left_ay = Left_ay_temp / 16384.0;
      left_az = -Left_az_temp / 16384.0;}
    else if (Left_sign_temp_ACC == 6) {
      left_ax = Left_ax_temp / 16384.0;
      left_ay = -Left_ay_temp / 16384.0;
      left_az = -Left_az_temp / 16384.0;}
    else if (Left_sign_temp_ACC == 7) {
      left_ax = -Left_ax_temp / 16384.0;
      left_ay = -Left_ay_temp / 16384.0;
      left_az = -Left_az_temp / 16384.0;}
    else if (Left_sign_temp_ACC == 0) {
      left_ax = Left_ax_temp / 16384.0;
      left_ay = Left_ay_temp / 16384.0;
      left_az = Left_az_temp / 16384.0;
    }
    Acc_flag[1] = 1;
  }

///////////////////////////////////////////////////////////////////////////////// imu back
////////////////////////////////////////////gyro_IMU back
  if (frame.can_id == GYRO_BACK_CAN_ID) {  /// DLC7-------> GX GY GZ
    int back_gx_temp = (float)((frame.data[0] * 256) + frame.data[1]);
    int back_gy_temp = (float)((frame.data[2] * 256) + frame.data[3]);
    int back_gz_temp = (float)((frame.data[4] * 256) + frame.data[5]);
    int back_sign_temp_gyro = (int)(frame.data[6]);
    if (back_sign_temp_gyro == 1) {
      back_gx = -back_gx_temp / 131.0;
      back_gy = back_gy_temp / 131.0;
      back_gz = back_gz_temp  / 131.0;}
    else if (back_sign_temp_gyro == 2) {
      back_gx = back_gx_temp / 131.0;
      back_gy = -back_gy_temp / 131.0;
      back_gz = back_gz_temp  / 131.0;}
    else if (back_sign_temp_gyro == 3) {
      back_gx = -back_gx_temp / 131.0;
      back_gy = -back_gy_temp / 131.0;
      back_gz = back_gz_temp  / 131.0;}
    else if (back_sign_temp_gyro == 4) {
      back_gx = back_gx_temp / 131.0;
      back_gy = back_gy_temp / 131.0;
      back_gz = -back_gz_temp  / 131.0;}
    else if (back_sign_temp_gyro == 5) {
      back_gx = -back_gx_temp / 131.0;
      back_gy = back_gy_temp / 131.0;
      back_gz = -back_gz_temp  / 131.0;}
    else if (back_sign_temp_gyro == 6) {
      back_gx = back_gx_temp / 131.0;
      back_gy = -back_gy_temp / 131.0;
      back_gz = -back_gz_temp  / 131.0;}
    else if (back_sign_temp_gyro == 7) {
      back_gx = -back_gx_temp / 131.0;
      back_gy = -back_gy_temp / 131.0;
      back_gz = -back_gz_temp  / 131.0;}
    else if (back_sign_temp_gyro == 0) {
      back_gx = back_gx_temp / 131.0;
      back_gy = back_gy_temp / 131.0;
      back_gz = back_gz_temp  / 131.0;}
    Gyro_flag[2] = 1;
  }
////////////////////////////////////////////ACC_IMU back
  else if (frame.can_id == ACCEL_BACK_CAN_ID) {  /// DLC=8---------->   ACC X   &    ACC Y
    int back_ax_temp = (float)((frame.data[0] << 8) | frame.data[1]);
    int back_ay_temp = (float)((frame.data[2] << 8) | frame.data[3]);
    int back_az_temp = (float)((frame.data[4] << 8) | frame.data[5]);
    int back_sign_temp_ACC = (int)(frame.data[6]);
    if (back_sign_temp_ACC == 1) {
      back_ax = -back_ax_temp / 16384.0;
      back_ay = back_ay_temp / 16384.0;
      back_az = back_az_temp / 16384.0;}
    else if (back_sign_temp_ACC == 2) {
      back_ax = back_ax_temp / 16384.0;
      back_ay = -back_ay_temp / 16384.0;
      back_az = back_az_temp / 16384.0;}
    else if (back_sign_temp_ACC == 3) {
      back_ax = -back_ax_temp / 16384.0;
      back_ay = -back_ay_temp / 16384.0;
      back_az = back_az_temp / 16384.0;}
    else if (back_sign_temp_ACC == 4) {
      back_ax = back_ax_temp / 16384.0;
      back_ay = back_ay_temp / 16384.0;
      back_az = -back_az_temp / 16384.0;}
    else if (back_sign_temp_ACC == 5) {
      back_ax = -back_ax_temp / 16384.0;
      back_ay = back_ay_temp / 16384.0;
      back_az = -back_az_temp / 16384.0;}
    else if (back_sign_temp_ACC == 6) {
      back_ax = back_ax_temp / 16384.0;
      back_ay = -back_ay_temp / 16384.0;
      back_az = -back_az_temp / 16384.0;}
    else if (back_sign_temp_ACC == 7) {
      back_ax = -back_ax_temp / 16384.0;
      back_ay = -back_ay_temp / 16384.0;
      back_az = -back_az_temp / 16384.0;}
    else if (back_sign_temp_ACC == 0) {
      back_ax = back_ax_temp / 16384.0;
      back_ay = back_ay_temp / 16384.0;
      back_az = back_az_temp / 16384.0;}
    Acc_flag[2] = 1;
  }
///////////////////////////////////////////////////////////////////////////////// left fsr
  else if (frame.can_id == FSR_1_LEFT_CAN_ID) {
    fsr[0] = (int16_t)((frame.data[1] << 8) | frame.data[0]);
    fsr[1] = (int16_t)((frame.data[3] << 8) | frame.data[2]);
    fsr[2] = (int16_t)((frame.data[5] << 8) | frame.data[4]);
    fsr[3] = (int16_t)((frame.data[7] << 8) | frame.data[6]);
    fsr_flag[0] = 1;
  }
  else if (frame.can_id == FSR_2_LEFT_CAN_ID) {
    fsr[4] = (int16_t)((frame.data[1] << 8) | frame.data[0]);
    fsr[5] = (int16_t)((frame.data[3] << 8) | frame.data[2]);
    fsr[6] = (int16_t)((frame.data[5] << 8) | frame.data[4]);
    fsr[7] = (int16_t)((frame.data[7] << 8) | frame.data[6]);
    fsr_flag[1] = 1;
  }
///////////////////////////////////////////////////////////////////////////////// right fsr
  else if (frame.can_id == FSR_1_RIGHT_CAN_ID) {
    fsr[8]  = (int16_t)((frame.data[1] << 8) | frame.data[0]);
    fsr[9]  = (int16_t)((frame.data[3] << 8) | frame.data[2]);
    fsr[10] = (int16_t)((frame.data[5] << 8) | frame.data[4]);
    fsr[11] = (int16_t)((frame.data[7] << 8) | frame.data[6]);
    fsr_flag[2] = 1;
  }
  else if (frame.can_id == FSR_2_RIGHT_CAN_ID) {
    fsr[12] = (int16_t)((frame.data[1] << 8) | frame.data[0]);
    fsr[13] = (int16_t)((frame.data[3] << 8) | frame.data[2]);
    fsr[14] = (int16_t)((frame.data[5] << 8) | frame.data[4]);
    fsr[15] = (int16_t)((frame.data[7] << 8) | frame.data[6]);
    fsr_flag[3] = 1;
  }
}
///////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Define a function to read CAN data for a specific CAN ID in a separate thread
void ReadCANData(const std::string& interfaceName) {
  float decodedValue[6];
  // Create a buffer for reading CAN frames
  struct can_frame frame;
  Gyro_flag[0] = 0;
  Gyro_flag[1] = 0;
  Gyro_flag[2] = 0;
  Acc_flag[0] = 0;
  Acc_flag[1] = 0;
  Acc_flag[2] = 0;
  enc_flag[0] = 0;
  enc_flag[1] = 0;
  motor_flag[0] = 0;
  motor_flag[1] = 0;
  fsr_flag[0] = 0;
  fsr_flag[1] = 0;
  fsr_flag[2] = 0;
  fsr_flag[3] = 0;
  int flags = 0;

  while (flags < 8) {  // 8 for sina control_____10 for data gather with fsr
    int nbytes = read(CAN_Socket, &frame, sizeof(struct can_frame));
    if (nbytes < 0) {
      perror("Read error");
      break;
    } else {
      std::lock_guard<std::mutex> lock(std::mutex);
      decodeSensorData(frame);
      flags = Gyro_flag[0] + Gyro_flag[1] + Gyro_flag[2] + Acc_flag[0] +
              Acc_flag[1] + Acc_flag[2] + enc_flag[0] + enc_flag[1] +
              motor_flag[0] + motor_flag[1] + fsr_flag[0] + fsr_flag[1] +
              fsr_flag[2] + fsr_flag[3];
      // cout<<flags<<endl;
    }
  }
  // auto currentTime = std::chrono::system_clock::now();
  // // // Convert time point to a duration since the epoch in milliseconds
  // auto durationSinceEpoch = currentTime.time_since_epoch();
  elapsed_time = getCurrentTimeNanoseconds() - start_time;
  nanoseconds_time = getCurrentTimeNanoseconds();
  time_drevative = (nanoseconds_time - last_time);
  last_time = nanoseconds_time;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////publishing
/// code///////////////////////////////////////////////////
class MinimalPublisher : public rclcpp::Node {
  int message_count_;
  std::atomic<bool> stop_{false};

 public:
  MinimalPublisher() : Node("minimal_publisher"), message_count_(0) {
    publisher_ = this->create_publisher<tutorial_interfaces::msg::CANrespond>(
        "CANdata", 1);
    receive_thread_ = std::thread(&MinimalPublisher::timer_callback, this);

    // Open the CSV file
    // csv_file_.open("frequency_data.csv", std::ios::out | std::ios::app);
    // if (csv_file_.is_open())
    // {
    //   // Write the header to the CSV file
    //   csv_file_ <<
    //   "Timestamp,MessageCount,RightIMUFrequency,LeftIMUFrequency,RightHipFrequency,LeftHipFrequency,RightMotorFrequency,LeftMotorFrequency\n";
    // }
    // else
    // {
    //   cout << "Failed to open CSV file!" << endl;
    // }
  }

  ~MinimalPublisher() {
    stop_ = true;
    receive_thread_.join();
    // if (csv_file_.is_open())
    // {
    //   csv_file_.close();
    //   cout << "CSV file closed successfully." << endl;
    // }
  }

 private:
  void timer_callback() {
    while (rclcpp::ok() && !stop_.load()) {
      double time_can = this->get_clock()->now().seconds();
      auto data = tutorial_interfaces::msg::CANrespond();  // CHANGE
      ReadCANData(canInterface);
      data.back_ax = (back_ax - sum_back_ax);
      data.back_ay = (back_ay - sum_back_ay);
      data.back_az = (back_az - sum_back_az);

      data.back_gx = (back_gx - sum_back_gx);
      data.back_gy = (back_gy - sum_back_gy);
      data.back_gz = (back_gz - sum_back_gz);

      data.thigh_axl = (left_ax - sum_Left_ax);
      data.thigh_ayl = (left_ay - sum_Left_ay);
      data.thigh_azl = (left_az - sum_Left_az);

      data.thigh_gxl = (left_gx - sum_Left_gx);
      data.thigh_gyl = (left_gy - sum_Left_gy);
      data.thigh_gzl = (left_gz - sum_Left_gz);

      data.thigh_axr = (right_ax - sum_right_ax);
      data.thigh_ayr = (right_ay - sum_right_ay);
      data.thigh_azr = (right_az - sum_right_az);

      data.thigh_gxr = (right_gx - sum_right_gx);
      data.thigh_gyr = (right_gy - sum_right_gy);
      data.thigh_gzr = (right_gz - sum_right_gz);

      data.ax = back_ax;
      data.ay = back_ay;
      data.az = back_az;
      data.gx = back_gx;
      data.gy = back_gy;
      data.gz = back_gz;

      data.mr_pos = (((motor_position_right - sum_motor_right_pos) * 180) / 3.14159265358979323846);
      data.mr_vel = (((motor_velocity_right - sum_motor_right_vel) * 180) / 3.14159265358979323846);
      data.mr_trq = motor_Torque_right;
      data.ml_pos = (((motor_position_Left - sum_motor_Left_pos) * 180) / 3.14159265358979323846);
      data.ml_vel = (((motor_velocity_Left - sum_motor_Left_vel) * 180) / 3.14159265358979323846);
      data.ml_trq = motor_Torque_Left;
      // # print('enc_l: ', 0.0912*data.enc_l-192.766, 'enc_r: ',
      // -0.0861*data.enc_r+182.586)
      data.enc_r = (right_enc - sum_right_enc) * -0.0861;  //*-0.0861 *0.229739752120222
      data.enc_l = (Left_enc - sum_Left_enc) * 0.0912;   //*0.0912 *0.229739752120222
      data.fsr0 = fsr[0];
      data.fsr1 = fsr[1];
      data.fsr2 = fsr[2];
      data.fsr3 = fsr[3];
      data.fsr4 = fsr[4];
      data.fsr5 = fsr[5];
      data.fsr6 = fsr[6];
      data.fsr7 = fsr[7];
      data.fsr8 = fsr[8];
      data.fsr9 = fsr[9];
      data.fsr10 = fsr[10];
      data.fsr11 = fsr[11];
      data.fsr12 = fsr[12];
      data.fsr13 = fsr[13];
      data.fsr14 = fsr[14];
      data.fsr15 = fsr[15];
      data.time_can = float(time_can);
      data.timestep = float(time_drevative);
      data.timestamp = float(elapsed_time);
      // cout << "\033[31m heel_l_i: " << data.fsr1 << "\033[0m\t"<<endl;
      // cout << "\033[32m heel_l_o : " << data.fsr3 << "\033[0m"<< endl;
      // cout << "\033[31m toe_l : " << data.fsr6 << "\033[0m\t"<<endl;
      // cout << "\033[32m heel_r_i : " << data.fsr9 << "\033[0m"<< endl;
      // cout << "\033[31m heel_r_o : " << data.fsr11 << "\033[0m\t"<<endl;
      // cout << "\033[32m toe_r : " << data.fsr14 << "\033[0m"<< endl;
      publisher_->publish(data);
      // std::cout<<fsr[6]<<endl;
      // cout << "hi";
      message_count_++;
    }
  }

  rclcpp::Publisher<tutorial_interfaces::msg::CANrespond>::SharedPtr
      publisher_;  // CHANGE
  std::thread receive_thread_;
};
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////main//////////////////////////////////////////////////////////////////////
int main(int argc, char* argv[]) {
  //////////////////////////////////////////////CAN Bus setup
  /// initialization/////////////////////////////////////////////
  CAN_Socket = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (CAN_Socket == -1) {
    perror("Socket creation error");
  }
  // Specify the CAN interface name (e.g., can0)
  struct ifreq ifr;
  std::strcpy(ifr.ifr_name, "can0");
  ioctl(CAN_Socket, SIOCGIFINDEX, &ifr);

  // Bind the socket to the CAN interface
  struct sockaddr_can addr;
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (bind(CAN_Socket, (struct sockaddr*)&addr, sizeof(addr)) == -1) {
    perror("Bind error");
    close(CAN_Socket);
  }
  // bias calculation and remove it
  for (int i = 1; i <= 1500; ++i) {
    ReadCANData(canInterface);
    std::cout << elapsed_time << endl;
    sum_back_ax = sum_back_ax + back_ax;
    sum_back_ay = sum_back_ay + back_ay;
    sum_back_az = sum_back_az + back_az;
    sum_back_gx = sum_back_gx + back_gx;
    sum_back_gy = sum_back_gy + back_gy;
    sum_back_gz = sum_back_gz + back_gz;

    sum_right_ax = sum_right_ax + right_ax;
    sum_right_ay = sum_right_ay + right_ay;
    sum_right_az = sum_right_az + right_az;
    sum_right_gx = sum_right_gx + right_gx;
    sum_right_gy = sum_right_gy + right_gy;
    sum_right_gz = sum_right_gz + right_gz;

    sum_Left_ax = sum_Left_ax + left_ax;
    sum_Left_ay = sum_Left_ay + left_ay;
    sum_Left_az = sum_Left_az + left_az;
    sum_Left_gx = sum_Left_gx + left_gx;
    sum_Left_gy = sum_Left_gy + left_gy;
    sum_Left_gz = sum_Left_gz + left_gz;

    sum_motor_right_pos = sum_motor_right_pos + motor_position_right;
    sum_motor_right_vel = sum_motor_right_vel + motor_velocity_right;

    sum_motor_Left_pos = sum_motor_Left_pos + motor_position_Left;
    sum_motor_Left_vel = sum_motor_Left_vel + motor_velocity_Left;

    sum_right_enc = sum_right_enc + right_enc;
    sum_Left_enc = sum_Left_enc + Left_enc;
  }

  sum_back_ax = sum_back_ax / 1500;
  sum_back_ay = sum_back_ay / 1500;
  sum_back_az = sum_back_az / 1500;
  sum_back_gx = sum_back_gx / 1500;
  sum_back_gy = sum_back_gy / 1500;
  sum_back_gz = sum_back_gz / 1500;

  sum_right_ax = sum_right_ax / 1500;
  sum_right_ay = sum_right_ay / 1500;
  sum_right_az = sum_right_az / 1500;
  sum_right_gx = sum_right_gx / 1500;
  sum_right_gy = sum_right_gy / 1500;
  sum_right_gz = sum_right_gz / 1500;
  sum_Left_ax = sum_Left_ax / 1500;
  sum_Left_ay = sum_Left_ay / 1500;
  sum_Left_az = sum_Left_az / 1500;
  sum_Left_gx = sum_Left_gx / 1500;
  sum_Left_gy = sum_Left_gy / 1500;
  sum_Left_gz = sum_Left_gz / 1500;

  sum_motor_right_pos = sum_motor_right_pos / 1500;
  sum_motor_right_vel = sum_motor_right_vel / 1500;

  sum_motor_Left_pos = sum_motor_Left_pos / 1500;
  sum_motor_Left_vel = sum_motor_Left_vel / 1500;

  sum_right_enc = sum_right_enc / 1500;
  sum_Left_enc = sum_Left_enc / 1500;

  start_time = getCurrentTimeNanoseconds();
  std::cout << "Sensors Bias Value Removed from Measurements Compeletely."
            << endl;
  std::this_thread::sleep_for(
      std::chrono::milliseconds(3500));  // Sleep set 3 second

  // auto currentTime = std::chrono::system_clock::now();
  // auto durationSinceEpoch = currentTime.time_since_epoch();
  // last_time =
  // std::chrono::duration_cast<std::chrono::nanoseconds_time>(durationSinceEpoch).count();
  last_time = getCurrentTimeNanoseconds();
  /////////////////////////////////////////////////////////////////////////

  /////////////////////////////////////////////////////
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MinimalPublisher>());
  /////////////////////////////////////////////////////

  // Wait for the CAN threads to finish (optional)
  rclcpp::shutdown();
  return 0;
}
