#include <chrono>
#include <memory>
#include <iostream>
#include <fstream>
#include <thread>
#include <mutex>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <cstring>
#include <cerrno>
#include <unistd.h>
#include <vector>
#include <sys/time.h>
#include <ctime>
#include <fstream>

#include <fcntl.h>
#include <unistd.h>
#include <linux/i2c-dev.h>

#include "rclcpp/rclcpp.hpp"
#include "tutorial_interfaces/msg/ca_nrespond.hpp"

using namespace std::chrono_literals;
using namespace std;
// Mutex to protect concurrent access to shared resources
std::mutex mutex;

// MPU9250 register addresses
#define MPU9250_ADDRESS 0x68
#define WHO_AM_I 0x75

std::string canInterface = "can0"; // Adjust the interface name as needed

const int ACCEL_XOUT_H = 0x3B;
const int gyro_XOUT_H = 0x43;
int motor_ids[2] = {0x1, 0x2};
int CAN_Socket;

int enc1_counter = 0;
int enc2_counter = 0;
int mot1_counter = 0;
int mot2_counter = 0;

int imu3_counter = 0;
int imu4_counter = 0;
int imu5_counter = 0;

long long nanoseconds_time = 0;
long long elapsed_time = 0;
long long start_time = 0;

long long time_drevative = 100;
long long last_time = 0;

int right_imu_frequency = 0;
int left_imu_frequency = 0;
int right_hip_frequency = 0;
int left_hip_frequency = 0;
int right_motor_frequency = 0;
int left_motor_frequency = 0;

std::ofstream csv_file_;

int Gyro_flag[3] = {0, 0, 0};
int Acc_flag[3] = {0, 0, 0};
int enc_flag[2] = {0, 0};
int motor_flag[2] = {0, 0};
int fsr_flag[4] = {0, 0, 0, 0};

float b_ax = 0, b_ay = 0, b_az = 0, b_gx = 0, b_gy = 0, b_gz = 0;
float ax3 = 0, ay3 = 0, az3 = 0, gx3 = 0, gy3 = 0, gz3 = 0, ax4 = 0, ay4 = 0, az4 = 0, gx4 = 0, gy4 = 0, gz4 = 0, ax5 = 0, ay5 = 0, az5 = 0, gx5 = 0, gy5 = 0, gz5 = 0, enc1 = 0, enc2 = 0, mp1 = 0, mv1 = 0, mt1 = 0, mp2 = 0, mv2 = 0, mt2 = 0;
int fsr[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

float sum_bgx = 0, sum_bgy = 0, sum_bgz = 0, sum_bax = 0, sum_bay = 0, sum_baz = 0, sum_taxr = 0, sum_tayr = 0, sum_tazr = 0, sum_tgxr = 0, sum_tgyr = 0, sum_tgzr = 0, sum_taxl = 0, sum_tayl = 0, sum_tazl = 0, sum_tgxl = 0, sum_tgyl = 0, sum_tgzl = 0, sum_mrp = 0, sum_mrv = 0, sum_mlp = 0, sum_mlv = 0, sum_encr = 0, sum_encl = 0;
// float gathered_data[49]={0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0}; //33+16(fsr)
/////////////////////////////////////////////////////////////// Function to get current real-time in nanoseconds
long long getCurrentTimeNanoseconds()
{
  struct timespec currentTime;
  clock_gettime(CLOCK_REALTIME, &currentTime);
  return currentTime.tv_sec * 1000000000LL + currentTime.tv_nsec;
}
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
  /// converts unsigned int to float, given range and number of bits ///
  float span = x_max - x_min;
  float offset = x_min;
  return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/// @brief /////////////////////////////////////////////////////////////////////
/// @param CAN_reply_msg
/// @param motor_response /
void decodeMotorFrame(const unsigned char *CAN_reply_msg, float *response)
{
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
  response[5] = 1; // flag
}
//////////////////////////////////////////////////////////////////////////////////
// Function to decode the sensor data using a specific method
void decodeSensorData(const can_frame &frame)
{
  float decoded_response[5];
  ///////////encoder1 decode////////////////////////////////////////////////////////
  if (frame.can_id == 1092)
  {
    enc1 = (float)((frame.data[1] * 256) + frame.data[0]);
    ;
    enc_flag[0] = 1; // flag
    right_hip_frequency = right_hip_frequency + 1;
  }
  ///////////encoder2 decode
  if (frame.can_id == 1093)
  {
    enc2 = (float)((frame.data[1] * 256) + frame.data[0]);
    ;
    enc_flag[1] = 1; // flag
    left_hip_frequency = left_hip_frequency + 1;
  }


  // cout << "enc1: " << enc1 * -0.0861  << "enc2: " << enc2 * 0.0912 << endl;
  /////////////////motor decode////////////////////////////////////////////////////
  // Motor feedback: an older-firmware motor answers on CAN id 0x000, while a
  // newer-firmware motor answers on its OWN id (0x001 / 0x002). data[0] always
  // carries the true motor id, so it disambiguates the reply -- and rejects our
  // own command frames looped back on ids 1/2 (whose data[0] is a packed
  // position byte, never 1 or 2 while commanding p_des = 0).
  if (frame.can_id == 0 || frame.can_id == 1 || frame.can_id == 2)
  {
    decodeMotorFrame(frame.data, decoded_response);
    if (decoded_response[0] == 1 && (frame.can_id == 0 || frame.can_id == 1))
    {
      mp1 = decoded_response[1];
      mv1 = decoded_response[2];
      mt1 = decoded_response[3];
      motor_flag[0] = 1;
      right_motor_frequency = right_motor_frequency + 1;
    }
    else if (decoded_response[0] == 2 && (frame.can_id == 0 || frame.can_id == 2))
    {
      mp2 = decoded_response[1];
      mv2 = decoded_response[2];
      mt2 = decoded_response[3];
      motor_flag[1] = 1;
      left_motor_frequency = left_motor_frequency + 1;
    }
  }
  // //////////////imu decode///////////////////////////////////////////////////////
  if (frame.can_id == 5)
  {

    if (frame.can_dlc == 7)
    { /// DLC7-------> GX GY GZ
      int gx = (float)((frame.data[0] * 256) + frame.data[1]);
      int gy = (float)((frame.data[2] * 256) + frame.data[3]);
      int gz = (float)((frame.data[4] * 256) + frame.data[5]);
      int sign = (int)(frame.data[6]);

      if (sign == 1)
      {
        gx5 = -gx / 131.0;
        gy5 = gy / 131.0;
        gz5 = gz / 131.0;
      }
      else if (sign == 2)
      {
        gx5 = gx / 131.0;
        gy5 = -gy / 131.0;
        gz5 = gz / 131.0;
      }
      else if (sign == 3)
      {
        gx5 = -gx / 131.0;
        gy5 = -gy / 131.0;
        gz5 = gz / 131.0;
      }
      else if (sign == 4)
      {
        gx5 = gx / 131.0;
        gy5 = gy / 131.0;
        gz5 = -gz / 131.0;
      }
      else if (sign == 5)
      {
        gx5 = -gx / 131.0;
        gy5 = gy / 131.0;
        gz5 = -gz / 131.0;
      }
      else if (sign == 6)
      {
        gx5 = gx / 131.0;
        gy5 = -gy / 131.0;
        gz5 = -gz / 131.0;
      }
      else if (sign == 7)
      {
        gx5 = -gx / 131.0;
        gy5 = -gy / 131.0;
        gz5 = -gz / 131.0;
      }
      else if (sign == 0)
      {
        gx5 = gx / 131.0;
        gy5 = gy / 131.0;
        gz5 = gz / 131.0;
      }
      Gyro_flag[0] = 1;
      right_imu_frequency = right_imu_frequency + 1;
    }
    else if (frame.can_dlc == 8)
    { /// DLC=8---------->   ACC X   &    ACC Y
      int ax = (float)((frame.data[0] << 8) | frame.data[1]);
      int ay = (float)((frame.data[2] << 8) | frame.data[3]);
      int az = (float)((frame.data[4] << 8) | frame.data[5]);
      int sign = (int)(frame.data[6]);
      ;

      if (sign == 1)
      {
        ax5 = -ax / 16384.0;
        ay5 = ay / 16384.0;
        az5 = az / 16384.0;
      }
      else if (sign == 2)
      {
        ax5 = ax / 16384.0;
        ay5 = -ay / 16384.0;
        az5 = az / 16384.0;
      }
      else if (sign == 3)
      {
        ax5 = -ax / 16384.0;
        ay5 = -ay / 16384.0;
        az5 = az / 16384.0;
      }
      else if (sign == 4)
      {
        ax5 = ax / 16384.0;
        ay5 = ay / 16384.0;
        az5 = -az / 16384.0;
      }
      else if (sign == 5)
      {
        ax5 = -ax / 16384.0;
        ay5 = ay / 16384.0;
        az5 = -az / 16384.0;
      }
      else if (sign == 6)
      {
        ax5 = ax / 16384.0;
        ay5 = -ay / 16384.0;
        az5 = -az / 16384.0;
      }
      else if (sign == 7)
      {
        ax5 = -ax / 16384.0;
        ay5 = -ay / 16384.0;
        az5 = -az / 16384.0;
      }
      else if (sign == 0)
      {
        ax5 = ax / 16384.0;
        ay5 = ay / 16384.0;
        az5 = az / 16384.0;
      }
      Acc_flag[0] = 1;
    }
  }
  /////////////////////////////////////////////////////////////////////////////////
  if (frame.can_id == 4)
  {
    if (frame.can_dlc == 7)
    { /// DLC7-------> GX GY GZ
      int gx = (float)((frame.data[0] * 256) + frame.data[1]);
      int gy = (float)((frame.data[2] * 256) + frame.data[3]);
      int gz = (float)((frame.data[4] * 256) + frame.data[5]);
      int sign = (int)(frame.data[6]);

      if (sign == 1)
      {
        gx4 = -gx / 131.0;
        gy4 = gy / 131.0;
        gz4 = gz / 131.0;
      }
      else if (sign == 2)
      {
        gx4 = gx / 131.0;
        gy4 = -gy / 131.0;
        gz4 = gz / 131.0;
      }
      else if (sign == 3)
      {
        gx4 = -gx / 131.0;
        gy4 = -gy / 131.0;
        gz4 = gz / 131.0;
      }
      else if (sign == 4)
      {
        gx4 = gx / 131.0;
        gy4 = gy / 131.0;
        gz4 = -gz / 131.0;
      }
      else if (sign == 5)
      {
        gx4 = -gx / 131.0;
        gy4 = gy / 131.0;
        gz4 = -gz / 131.0;
      }
      else if (sign == 6)
      {
        gx4 = gx / 131.0;
        gy4 = -gy / 131.0;
        gz4 = -gz / 131.0;
      }
      else if (sign == 7)
      {
        gx4 = -gx / 131.0;
        gy4 = -gy / 131.0;
        gz4 = -gz / 131.0;
      }
      else if (sign == 0)
      {
        gx4 = gx / 131.0;
        gy4 = gy / 131.0;
        gz4 = gz / 131.0;
      }
      Gyro_flag[1] = 1;
      left_imu_frequency = left_imu_frequency + 1;
    }
    else if (frame.can_dlc == 8)
    { /// DLC=8---------->   ACC X   &    ACC Y
      int ax = (float)((frame.data[0] << 8) | frame.data[1]);
      int ay = (float)((frame.data[2] << 8) | frame.data[3]);
      int az = (float)((frame.data[4] << 8) | frame.data[5]);
      int sign = (int)(frame.data[6]);
      ;

      if (sign == 1)
      {
        ax4 = -ax / 16384.0;
        ay4 = ay / 16384.0;
        az4 = az / 16384.0;
      }
      else if (sign == 2)
      {
        ax4 = ax / 16384.0;
        ay4 = -ay / 16384.0;
        az4 = az / 16384.0;
      }
      else if (sign == 3)
      {
        ax4 = -ax / 16384.0;
        ay4 = -ay / 16384.0;
        az4 = az / 16384.0;
      }
      else if (sign == 4)
      {
        ax4 = ax / 16384.0;
        ay4 = ay / 16384.0;
        az4 = -az / 16384.0;
      }
      else if (sign == 5)
      {
        ax4 = -ax / 16384.0;
        ay4 = ay / 16384.0;
        az4 = -az / 16384.0;
      }
      else if (sign == 6)
      {
        ax4 = ax / 16384.0;
        ay4 = -ay / 16384.0;
        az4 = -az / 16384.0;
      }
      else if (sign == 7)
      {
        ax4 = -ax / 16384.0;
        ay4 = -ay / 16384.0;
        az4 = -az / 16384.0;
      }
      else if (sign == 0)
      {
        ax4 = ax / 16384.0;
        ay4 = ay / 16384.0;
        az4 = az / 16384.0;
      }
      Acc_flag[1] = 1;
    }
  }
  /////////////////////////////////////////////////////////////////////////////////
  if (frame.can_id == 0x448)
  {
    if (frame.can_dlc == 7)
    { /// DLC7-------> GX GY GZ
      int gx = (float)((frame.data[0] * 256) + frame.data[1]);
      int gy = (float)((frame.data[2] * 256) + frame.data[3]);
      int gz = (float)((frame.data[4] * 256) + frame.data[5]);
      int sign = (int)(frame.data[6]);

      if (sign == 1)
      {
        b_gx = -gx / 131.0;
        b_gy = gy / 131.0;
        b_gz = gz / 131.0;
      }
      else if (sign == 2)
      {
        b_gx = gx / 131.0;
        b_gy = -gy / 131.0;
        b_gz = gz / 131.0;
      }
      else if (sign == 3)
      {
        b_gx = -gx / 131.0;
        b_gy = -gy / 131.0;
        b_gz = gz / 131.0;
      }
      else if (sign == 4)
      {
        b_gx = gx / 131.0;
        b_gy = gy / 131.0;
        b_gz = -gz / 131.0;
      }
      else if (sign == 5)
      {
        b_gx = -gx / 131.0;
        b_gy = gy / 131.0;
        b_gz = -gz / 131.0;
      }
      else if (sign == 6)
      {
        b_gx = gx / 131.0;
        b_gy = -gy / 131.0;
        b_gz = -gz / 131.0;
      }
      else if (sign == 7)
      {
        b_gx = -gx / 131.0;
        b_gy = -gy / 131.0;
        b_gz = -gz / 131.0;
      }
      else if (sign == 0)
      {
        b_gx = gx / 131.0;
        b_gy = gy / 131.0;
        b_gz = gz / 131.0;
      }
      Gyro_flag[2] = 1;
    }
    else if (frame.can_dlc == 8)
    { /// DLC=8---------->   ACC X   &    ACC Y
      int ax = (float)((frame.data[0] << 8) | frame.data[1]);
      int ay = (float)((frame.data[2] << 8) | frame.data[3]);
      int az = (float)((frame.data[4] << 8) | frame.data[5]);
      int sign = (int)(frame.data[6]);
      ;

      if (sign == 1)
      {
        b_ax = -ax / 16384.0;
        b_ay = ay / 16384.0;
        b_az = az / 16384.0;
      }
      else if (sign == 2)
      {
        b_ax = ax / 16384.0;
        b_ay = -ay / 16384.0;
        b_az = az / 16384.0;
      }
      else if (sign == 3)
      {
        b_ax = -ax / 16384.0;
        b_ay = -ay / 16384.0;
        b_az = az / 16384.0;
      }
      else if (sign == 4)
      {
        b_ax = ax / 16384.0;
        b_ay = ay / 16384.0;
        b_az = -az / 16384.0;
      }
      else if (sign == 5)
      {
        b_ax = -ax / 16384.0;
        b_ay = ay / 16384.0;
        b_az = -az / 16384.0;
      }
      else if (sign == 6)
      {
        b_ax = ax / 16384.0;
        b_ay = -ay / 16384.0;
        b_az = -az / 16384.0;
      }
      else if (sign == 7)
      {
        b_ax = -ax / 16384.0;
        b_ay = -ay / 16384.0;
        b_az = -az / 16384.0;
      }
      else if (sign == 0)
      {
        b_ax = ax / 16384.0;
        b_ay = ay / 16384.0;
        b_az = az / 16384.0;
      }
      Acc_flag[2] = 1;
    }
  }
  /////////////////FSR decoder/////////////////////////////////////////////////////////
  if (frame.can_id == 644)
  { // FSR first packet
    if (frame.can_dlc == 6)
    {
      fsr[1] = (float)((frame.data[1] * 256) + frame.data[0]);
      fsr[3] = (float)((frame.data[3] * 256) + frame.data[2]);
      fsr[6] = (float)((frame.data[5] * 256) + frame.data[4]);
      fsr_flag[0] = 1;
    }
    else if (frame.can_dlc == 8)
    {
      fsr[8] = (float)((frame.data[1] * 256) + frame.data[0]);
      fsr[9] = (float)((frame.data[3] * 256) + frame.data[2]);
      fsr[11] = (float)((frame.data[5] * 256) + frame.data[4]);
      fsr[14] = (float)((frame.data[7] * 256) + frame.data[6]);
      ;
      fsr_flag[1] = 1;
    }
  }
}
///////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Define a function to read CAN data for a specific CAN ID in a separate thread
void ReadCANData(const std::string &interfaceName)
{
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
  int flags = 0;

  while (flags < 10 && rclcpp::ok())
  { // 8 for sina control_____10 for data gather with fsr
    int nbytes = read(CAN_Socket, &frame, sizeof(struct can_frame));
    if (nbytes < 0)
    {
      // read() returned without a frame: SO_RCVTIMEO expired, the call was
      // interrupted, or the interface is momentarily down. Stop collecting and
      // hand control back to the ROS executor (next timer cycle / Ctrl-C
      // shutdown) instead of blocking here. The rclcpp::ok() loop guard also
      // breaks us out when only some sensors are still streaming during
      // shutdown (e.g. motor feedback has stopped but the IMUs keep sending).
      break;
    }
    else
    {
      std::lock_guard<std::mutex> lock(std::mutex);
      decodeSensorData(frame);
      flags = Gyro_flag[0] + Gyro_flag[1] + Gyro_flag[2] + Acc_flag[0] + Acc_flag[1] + Acc_flag[2] + enc_flag[0] + enc_flag[1] + motor_flag[0] + motor_flag[1] + fsr_flag[0] + fsr_flag[1] + fsr_flag[2] + fsr_flag[3];
      cout<<flags<<endl;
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
//////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////
// void Readi2cData(void)
// {
  // /////////////////////////////////////////i2c configuration////////////////////////////////////////////////////
  // const char *device = "/dev/i2c-1"; // I2C device file
  // int file;
  // // Open the I2C device file
  // if ((file = open(device, O_RDWR)) < 0)
  // {
  //   perror("Failed to open the I2C device");
  // }
  // // Set the I2C slave address for MPU9250
  // int addr = 0x68;
  // if (ioctl(file, I2C_SLAVE, addr) < 0)
  // {
  //   perror("Failed to set I2C address");
  // }

  // while (true)
  // {
  //   char buffer[14]; // 14 bytes for accelerometer and gyroscope data
  //                    //////////////////////////i2c write/read accel//////////////////////////////////////////////////////////////////////
  //   if (write(file, &ACCEL_XOUT_H, 1) != 1)
  //   {
  //     perror("Failed to select accelerometer data register");
  //   }
  //   if (read(file, buffer, sizeof(buffer)) != sizeof(buffer))
  //   {
  //     perror("Failed to read from the I2C device");
  //   }

  //   // Process on the accel received data
  //   int acx = (buffer[0] << 8) | buffer[1];
  //   if (acx & (1 << 16 - 1))
  //   {
  //     acx -= (1 << 16);
  //   }
  //   int acy = (buffer[2] << 8) | buffer[3];
  //   if (acy & (1 << 16 - 1))
  //   {
  //     acy -= (1 << 16);
  //   }
  //   int acz = (buffer[4] << 8) | buffer[5];
  //   if (acz & (1 << 16 - 1))
  //   {
  //     acz -= (1 << 16);
  //   }

  //   //////////////////////////i2c write/read gyro//////////////////////////////////////////////////////////////////////
  //   if (write(file, &gyro_XOUT_H, 1) != 1)
  //   {
  //     perror("Failed to select accelerometer data register");
  //   }
  //   if (read(file, buffer, sizeof(buffer)) != sizeof(buffer))
  //   {
  //     perror("Failed to read from the I2C device");
  //   }
  //   // Process on the gyro received data
  //   int gyx = (buffer[0] << 8) | buffer[1];
  //   if (gyx & (1 << 16 - 1))
  //   {
  //     gyx -= (1 << 16);
  //   }
  //   int gyy = (buffer[2] << 8) | buffer[3];
  //   if (gyy & (1 << 16 - 1))
  //   {
  //     gyy -= (1 << 16);
  //   }
  //   int gyz = (buffer[4] << 8) | buffer[5];
  //   if (gyz & (1 << 16 - 1))
  //   {
  //     gyz -= (1 << 16);
  //   }

  //   b_ax = acx / 16384.0;
  //   b_ay = acy / 16384.0;
  //   b_az = acz / 16384.0;
  //   b_gx = gyx / 131.0;
  //   b_gy = gyy / 131.0;
  //   b_gz = gyz / 131.0;
  // }
  // close(file);
// }
//////////////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////publishing code///////////////////////////////////////////////////
class MinimalPublisher : public rclcpp::Node
{
  int message_count_;

public:
  MinimalPublisher()
      : Node("minimal_publisher"), message_count_(0)
  {
    publisher_ = this->create_publisher<tutorial_interfaces::msg::CANrespond>("CANdata", 1);
    timer_ = this->create_wall_timer(5ms, std::bind(&MinimalPublisher::timer_callback, this));
    rate_timer_ = this->create_wall_timer(1s, std::bind(&MinimalPublisher::rate_timer_callback, this));
    // Open the CSV file
    // csv_file_.open("frequency_data.csv", std::ios::out | std::ios::app);
    // if (csv_file_.is_open())
    // {
    //   // Write the header to the CSV file
    //   csv_file_ << "Timestamp,MessageCount,RightIMUFrequency,LeftIMUFrequency,RightHipFrequency,LeftHipFrequency,RightMotorFrequency,LeftMotorFrequency\n";
    // }
    // else
    // {
    //   cout << "Failed to open CSV file!" << endl;
    // }
  }

  ~MinimalPublisher()
  {
    // if (csv_file_.is_open())
    // {
    //   csv_file_.close();
    //   cout << "CSV file closed successfully." << endl;
    // }
  }

private:
  void timer_callback()
  {
    double time_can = this->get_clock()->now().seconds();
    auto data = tutorial_interfaces::msg::CANrespond(); // CHANGE
    ReadCANData(canInterface);
    data.back_ax = (b_ax - sum_bax);
    data.back_ay = (b_ay - sum_bay);
    data.back_az = (b_az - sum_baz);
    data.back_gx = (b_gx - sum_bgx);
    data.back_gy = (b_gy - sum_bgy);
    data.back_gz = (b_gz - sum_bgz);

    data.thigh_axl = (ax4 - sum_taxl);
    ;
    data.thigh_ayl = (ay4 - sum_tayl);
    ;
    data.thigh_azl = (az4 - sum_tazl);
    ;
    data.thigh_gxl = (gx4 - sum_tgxl);
    data.thigh_gyl = (gy4 - sum_tgyl);
    data.thigh_gzl = (gz4 - sum_tgzl);

    data.thigh_axr = (ax5 - sum_taxr);
    data.thigh_ayr = (ay5 - sum_tayr);
    data.thigh_azr = (az5 - sum_tazr);
    data.thigh_gxr = (gx5 - sum_tgxr);
    data.thigh_gyr = (gy5 - sum_tgyr);
    data.thigh_gzr = (gz5 - sum_tgzr);

    data.ax = ax3;
    data.ay = ay3;
    data.az = az3;
    data.gx = gx3;
    data.gy = gy3;
    data.gz = gz3;

    data.mr_pos = (((mp1 - sum_mrp) * 180) / 3.14159265358979323846);
    data.mr_vel = (((mv1 - sum_mrv) * 180) / 3.14159265358979323846);
    data.mr_trq = mt1;
    data.ml_pos = (((mp2 - sum_mlp) * 180) / 3.14159265358979323846);
    data.ml_vel = (((mv2 - sum_mlv) * 180) / 3.14159265358979323846);
    data.ml_trq = mt2;
    // # print('enc_l: ', 0.0912*data.enc_l-192.766, 'enc_r: ', -0.0861*data.enc_r+182.586)
    data.enc_r = (enc1 - sum_encr) * -0.0861; //*-0.0861               *0.229739752120222
    data.enc_l = (enc2 - sum_encl) * 0.0912;  //*0.0912                *0.229739752120222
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

  void rate_timer_callback()
  {
    // cout << "Publishing rate: " << message_count_ << endl;
    auto now = this->get_clock()->now();
    double timestamp = now.seconds();

    // Write frequency data to the CSV file
    // if (csv_file_.is_open())
    // {
    //   csv_file_ << timestamp << ","
    //             << message_count_ << ","
    //             << right_imu_frequency << ","
    //             << left_imu_frequency << ","
    //             << right_hip_frequency << ","
    //             << left_hip_frequency << ","
    //             << right_motor_frequency << ","
    //             << left_motor_frequency << "\n";
    // }
    // else
    // {
    //   cout << "CSV file is not open!" << endl;
    // }

    // Reset counters
    message_count_ = 0;
    right_imu_frequency = 0;
    left_imu_frequency = 0;
    right_hip_frequency = 0;
    left_hip_frequency = 0;
    right_motor_frequency = 0;
    left_motor_frequency = 0;
  }
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr rate_timer_;
  rclcpp::Publisher<tutorial_interfaces::msg::CANrespond>::SharedPtr publisher_; // CHANGE
};
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////main//////////////////////////////////////////////////////////////////////
int main(int argc, char *argv[])
{
  //////////////////////////////////////////////CAN Bus setup initialization/////////////////////////////////////////////
  CAN_Socket = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (CAN_Socket == -1)
  {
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
  if (bind(CAN_Socket, (struct sockaddr *)&addr, sizeof(addr)) == -1)
  {
    perror("Bind error");
    close(CAN_Socket);
  }
  // 100 ms read timeout + early rclcpp::init so the node stays responsive to
  // Ctrl-C: rclcpp masks SIGINT in this worker thread, so a blocking read() (or a
  // read loop that never collects all flags once motor feedback stops) would
  // otherwise never let the executor process shutdown.
  struct timeval rcv_timeout;
  rcv_timeout.tv_sec = 0;
  rcv_timeout.tv_usec = 100000;
  setsockopt(CAN_Socket, SOL_SOCKET, SO_RCVTIMEO, &rcv_timeout, sizeof(rcv_timeout));
  rclcpp::init(argc, argv);

  // bias calculation and remove it
  for (int i = 1; i <= 1500 && rclcpp::ok(); ++i)
  {
    ReadCANData(canInterface);
    std::cout << elapsed_time << endl;
    sum_bax = sum_bax + b_ax;
    sum_bay = sum_bay + b_ay;
    sum_baz = sum_baz + b_az;
    sum_bgx = sum_bgx + b_gx;
    sum_bgy = sum_bgy + b_gy;
    sum_bgz = sum_bgz + b_gz;

    sum_taxr = sum_taxr + ax5;
    sum_tayr = sum_tayr + ay5;
    sum_tazr = sum_tazr + az5;
    sum_tgxr = sum_tgxr + gx5;
    sum_tgyr = sum_tgyr + gy5;
    sum_tgzr = sum_tgzr + gz5;

    sum_taxl = sum_taxl + ax4;
    sum_tayl = sum_tayl + ay4;
    sum_tazl = sum_tazl + az4;
    sum_tgxl = sum_tgxl + gx4;
    sum_tgyl = sum_tgyl + gy4;
    sum_tgzl = sum_tgzl + gz4;

    sum_mrp = sum_mrp + mp1;
    sum_mrv = sum_mrv + mv1;

    sum_mlp = sum_mlp + mp2;
    sum_mlv = sum_mlv + mv2;

    sum_encr = sum_encr + enc1;
    sum_encl = sum_encl + enc2;
  }

  sum_bax = sum_bax / 1500;
  sum_bay = sum_bay / 1500;
  sum_baz = sum_baz / 1500;
  sum_bgx = sum_bgx / 1500;
  sum_bgy = sum_bgy / 1500;
  sum_bgz = sum_bgz / 1500;

  sum_taxr = sum_taxr / 1500;
  sum_tayr = sum_tayr / 1500;
  sum_tazr = sum_tazr / 1500;
  sum_tgxr = sum_tgxr / 1500;
  sum_tgyr = sum_tgyr / 1500;
  sum_tgzr = sum_tgzr / 1500;
  sum_taxl = sum_taxl / 1500;
  sum_tayl = sum_tayl / 1500;
  sum_tazl = sum_tazl / 1500;
  sum_tgxl = sum_tgxl / 1500;
  sum_tgyl = sum_tgyl / 1500;
  sum_tgzl = sum_tgzl / 1500;

  sum_mrp = sum_mrp / 1500;
  sum_mrv = sum_mrv / 1500;

  sum_mlp = sum_mlp / 1500;
  sum_mlv = sum_mlv / 1500;

  sum_encr = sum_encr / 1500;
  sum_encl = sum_encl / 1500;

  start_time = getCurrentTimeNanoseconds();
  std::cout << "Sensors Bias Value Removed from Measurements Compeletely." << endl;
  // Interruptible 3.5 s settle: checked in 100 ms slices so Ctrl-C during
  // startup doesn't have to wait out the whole sleep before shutting down.
  for (int t = 0; t < 35 && rclcpp::ok(); ++t)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // auto currentTime = std::chrono::system_clock::now();
  // auto durationSinceEpoch = currentTime.time_since_epoch();
  // last_time = std::chrono::duration_cast<std::chrono::nanoseconds_time>(durationSinceEpoch).count();
  last_time = getCurrentTimeNanoseconds();
  /////////////////////////////////////////////////////////////////////////
  // std::thread i2cThread(Readi2cData);
  /////////////////////////////////////////////////////
  if (rclcpp::ok())
    rclcpp::spin(std::make_shared<MinimalPublisher>());
  /////////////////////////////////////////////////////
  // i2cThread.join();
  // Wait for the CAN threads to finish (optional)
  rclcpp::shutdown();
  return 0;
}
