#include <memory>
#include <iostream>
#include <cstring>
#include <cerrno>
#include <cmath>
#include <unistd.h>
#include <net/if.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <typeinfo>
#include <thread> // Include the <thread> header for sleep_for
#include <chrono> // Include the <chrono> header for time durations
#include <cstdlib>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tutorial_interfaces/msg/mcmd.hpp" // CHANGE
#include "rclcpp/subscription.hpp"          // Add this line

using std::placeholders::_1;
using namespace std;
int CAN_Socket;
int motor_ids[2] = {0x1, 0x2};

/// @brief //////////////////////////////////////////////////////////////////////
/// @param
void CAN_initialization(void)
{
    // can0 is normally brought up at boot (1 Mbps). Only (re)configure it if it
    // is actually DOWN -- never take a healthy interface down. The previous code
    // ran `ip link set can0 down` then `up` on every start, which flapped the
    // bus: it raced canread_node (spurious "Network is down") and, if the
    // process was interrupted between the two commands, left can0 down entirely.
    struct ifreq probe_ifr;
    std::strcpy(probe_ifr.ifr_name, "can0");
    int probe_sock = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    bool can_up = false;
    if (probe_sock != -1)
    {
        if (ioctl(probe_sock, SIOCGIFFLAGS, &probe_ifr) == 0)
            can_up = (probe_ifr.ifr_flags & IFF_UP) != 0;
        close(probe_sock);
    }

    if (can_up)
    {
        std::cout << "can0 already up -- leaving it as is." << std::endl;
    }
    else
    {
        std::cout << "can0 is down -- bringing it up at 1 Mbps..." << std::endl;
        int exitCode = std::system("sudo ip link set can0 up type can bitrate 1000000");
        if (exitCode == 0)
            std::cout << "can0 brought up." << std::endl;
        else
            std::cerr << "Failed to bring can0 up (exit code " << exitCode << ")" << std::endl;
    }
    ///////////////////////////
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
    // 100 ms read timeout so the enable/zero/disable reply loops stay responsive
    // to Ctrl-C (rclcpp masks SIGINT in this thread; without a timeout a read()
    // waiting for a motor reply that never comes would block forever).
    struct timeval rcv_timeout;
    rcv_timeout.tv_sec = 0;
    rcv_timeout.tv_usec = 100000;
    setsockopt(CAN_Socket, SOL_SOCKET, SO_RCVTIMEO, &rcv_timeout, sizeof(rcv_timeout));
    std::cout << "CAN Bus Initiallized..." << endl;
}

/// @brief //////////////////////////////////////////////////////////////////////
/// @param x
/// @param x_min
/// @param x_max
/// @param bits
/// @return //
int float_to_uint(float x, float x_min, float x_max, int bits)
{
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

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
void decodeCANFrame(const unsigned char *CAN_reply_msg, float *motor_response)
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

    motor_response[0] = id;
    motor_response[1] = P;
    motor_response[2] = V;
    motor_response[3] = T;
}
/// @brief ///////////////////////////////////////////////////////////////////////
/// @param motor_id
/// @return ////
void enable_motor(int motor_id)
{
    //
    struct can_frame frame;
    frame.can_id = motor_id;
    frame.can_dlc = 8;
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFC;
    // cout << "enabling ...."<<endl;
    if (write(CAN_Socket, &frame, sizeof(struct can_frame)) == -1)
    {
        perror("Write error");
    }
    while (rclcpp::ok())
    {
        struct can_frame received_frame;
        int bytes_read = read(CAN_Socket, &received_frame, sizeof(struct can_frame));
        if (bytes_read < 0)
        {
            // SO_RCVTIMEO expiry (EAGAIN) lands here: re-check rclcpp::ok() so the
            // loop exits on Ctrl-C instead of waiting forever for a motor reply.
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
                perror("Read error");
            continue;
        }
        if (bytes_read > 0)
        {
            // Older-fw motor answers on CAN id 0x000; newer-fw motor answers on its
            // own id. data[0] carries the true motor id and confirms the reply.
            if (received_frame.can_id == 0 ||
                (received_frame.can_id == (canid_t)motor_id && received_frame.data[0] == motor_id))
            { // if is motor CAN responce
                std::cout << "Motor  " << motor_id << "  is enabled" << endl;
                std::cout << "Motor CAN message ID: " << received_frame.can_id << endl;
                float motor_response[3];
                decodeCANFrame(received_frame.data, motor_response);
                std::cout << "P: " << motor_response[0] << "     V: " << motor_response[1] << "     T: " << motor_response[2] << std::endl;
                break;
            }
        }
    }
}
/// @brief ///////////////////////////////////////////////////////////////////////////////
/// @param motor_id
/// @return /
void motor_zeropose(int motor_id)
{
    struct can_frame frame;
    frame.can_id = motor_id;
    frame.can_dlc = 8;
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFE;
    cout << "zero positioning..." << endl;
    if (write(CAN_Socket, &frame, sizeof(struct can_frame)) == -1)
    {
        perror("Write error");
    }
    while (rclcpp::ok())
    {
        struct can_frame received_frame;
        int bytes_read = read(CAN_Socket, &received_frame, sizeof(struct can_frame));
        if (bytes_read < 0)
        {
            // SO_RCVTIMEO expiry (EAGAIN) lands here: re-check rclcpp::ok() so the
            // loop exits on Ctrl-C instead of waiting forever for a motor reply.
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
                perror("Read error");
            continue;
        }
        if (bytes_read > 0)
        {
            // Older-fw motor answers on CAN id 0x000; newer-fw motor answers on its
            // own id. data[0] carries the true motor id and confirms the reply.
            if (received_frame.can_id == 0 ||
                (received_frame.can_id == (canid_t)motor_id && received_frame.data[0] == motor_id))
            { // if is motor CAN responce
                std::cout << "Motor CAN message ID: " << received_frame.can_id << " Data: ";
                for (int i = 0; i < received_frame.can_dlc; i++)
                {
                    std::cout << std::hex << static_cast<int>(received_frame.data[i]) << " ";
                }
                std::cout << "Motor    " << motor_id << "Zero positioned..." << std::endl;
                break;
            }
        }
    }
}
/// @brief //////////////////////////////////////////////////////////////////////////////
/// @param motor_id
/// @return
void motor_disable(int motor_id)
{
    struct can_frame frame;
    frame.can_id = motor_id;
    frame.can_dlc = 8;
    frame.data[0] = 0xFF;
    frame.data[1] = 0xFF;
    frame.data[2] = 0xFF;
    frame.data[3] = 0xFF;
    frame.data[4] = 0xFF;
    frame.data[5] = 0xFF;
    frame.data[6] = 0xFF;
    frame.data[7] = 0xFD;
    if (write(CAN_Socket, &frame, sizeof(struct can_frame)) == -1)
    {
        perror("Write error");
    }
    while (rclcpp::ok())
    {
        struct can_frame received_frame;
        int bytes_read = read(CAN_Socket, &received_frame, sizeof(struct can_frame));
        if (bytes_read < 0)
        {
            // SO_RCVTIMEO expiry (EAGAIN) lands here: re-check rclcpp::ok() so the
            // loop exits on Ctrl-C instead of waiting forever for a motor reply.
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
                perror("Read error");
            continue;
        }
        if (bytes_read > 0)
        {
            // Older-fw motor answers on CAN id 0x000; newer-fw motor answers on its
            // own id. data[0] carries the true motor id and confirms the reply.
            if (received_frame.can_id == 0 ||
                (received_frame.can_id == (canid_t)motor_id && received_frame.data[0] == motor_id))
            { // if is motor CAN responce
                std::cout << "Motor CAN message ID: " << received_frame.can_id << " Data: ";
                for (int i = 0; i < received_frame.can_dlc; i++)
                {
                    std::cout << std::hex << static_cast<int>(received_frame.data[i]) << " ";
                }
                std::cout << "Motor  " << motor_id << "  is disabled" << std::endl;
                break;
            }
        }
    }
}

/// @brief //////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void motor_command(int motor_id, float p_des_in, float v_des_in, float tau_ff_in, float kp_in, float kd_in)
{
    // Apply Saturation based on the limits
    float p_des = fminf(fmaxf(-12.5f, p_des_in), 12.5f);
    float v_des = fminf(fmaxf(-50.0f, v_des_in), 50.0f);
    float tau_ff = fminf(fmaxf(-16.0f, tau_ff_in), 16.0f);
    float kp = fminf(fmaxf(0.0f, kp_in), 500.0f);
    float kd = fminf(fmaxf(0.0f, kd_in), 5.0f);

    // Convert floats to unsigned ints
    int p_int = float_to_uint(p_des, -12.5f, 12.5f, 16);
    int v_int = float_to_uint(v_des, -50.0f, 50.0f, 12);
    int kp_int = float_to_uint(kp, 0.0f, 500.0f, 12);
    int kd_int = float_to_uint(kd, 0.0f, 5.0f, 12);
    int t_int = float_to_uint(tau_ff, -65.0f, 65.0f, 12);

    // Pack ints into the CAN message
    struct can_frame frame;
    frame.can_id = motor_id;
    frame.can_dlc = 8;
    frame.data[0] = static_cast<unsigned char>(p_int >> 8);
    frame.data[1] = static_cast<unsigned char>(p_int & 0xFF);
    frame.data[2] = static_cast<unsigned char>(v_int >> 4);
    frame.data[3] = static_cast<unsigned char>(((v_int & 0xF) << 4) | (kp_int >> 8));
    frame.data[4] = static_cast<unsigned char>(kp_int & 0xFF);
    frame.data[5] = static_cast<unsigned char>(kd_int >> 4);
    frame.data[6] = static_cast<unsigned char>(((kd_int & 0xF) << 4) | (t_int >> 8));
    frame.data[7] = static_cast<unsigned char>(t_int & 0xFF);
    if (write(CAN_Socket, &frame, sizeof(struct can_frame)) == -1)
    {
        perror("Write error");
    }
}
/////////////////////////////////////////////////////////////ROS2//////////////////////////////////////////////////////////

class MinimalSubscriber : public rclcpp::Node
{
public:
    MinimalSubscriber()
        : Node("minimal_subscriber")
    {
        subscription_ = this->create_subscription<tutorial_interfaces::msg::Mcmd>("Torque", 1, std::bind(&MinimalSubscriber::topic_callback, this, _1));
    }

private:
    void topic_callback(const tutorial_interfaces::msg::Mcmd::SharedPtr msg) const // CHANGE
    {
        // float m_right_torque = float(msg->torque1 * 1.0 * 0.0);
        // float m_left_torque = float(msg->torque2 * 1.0 * 0.0);
        float m_right_torque = float(msg->torque1);
        float m_left_torque = float(msg->torque2);
        // float m1_torque = float(0.0);
        // float m2_torque = float(0.0);
        motor_command(motor_ids[0], 0, 0, m_right_torque, 0, 0);
        // cout << "\033[31mRIGHT MOTOR : " << m_right_torque << "\033[0m\t";
        // cout << "\033[32mLEFT MOTOR : " << m_left_torque << "\033[0m"<< endl;
        std::this_thread::sleep_for(std::chrono::microseconds(900)); // Sleep set 900us  for with fsr logging >>>> rate=240        Sleep set 1350us  for without fsr logging >>>> rate=240
        motor_command(motor_ids[1], 0, 0, m_left_torque, 0, 0);
        // cout<<"m2: "<<m2_torque<<endl;
        std::this_thread::sleep_for(std::chrono::microseconds(900)); // Sleep set 900us  for with fsr logging >>>> rate=240        Sleep set 1350us  for without fsr logging >>>> rate=240
    }
    rclcpp::Subscription<tutorial_interfaces::msg::Mcmd>::SharedPtr subscription_; // CHANGE
};
///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);   // init first so the CAN handshake loops below can
                                // observe rclcpp::ok() and bail out on Ctrl-C.
    CAN_initialization();
    ////////////////////////////////////////////////////////////////////////////////
    enable_motor(motor_ids[0]);
    enable_motor(motor_ids[1]);

    motor_zeropose(motor_ids[0]);
    motor_zeropose(motor_ids[1]);
    ///////////////////////////////////ROS run/////////////////////////////////////////
    if (rclcpp::ok())
        rclcpp::spin(std::make_shared<MinimalSubscriber>());
    //////////////////////////////////////////////////////////////////////////////////
    motor_command(motor_ids[0], 0, 0, 0.0, 0, 0);
    motor_command(motor_ids[1], 0, 0, 0.0, 0, 0);
    motor_disable(motor_ids[1]);
    motor_disable(motor_ids[0]);
    close(CAN_Socket);
    rclcpp::shutdown();
    return 0;
}
