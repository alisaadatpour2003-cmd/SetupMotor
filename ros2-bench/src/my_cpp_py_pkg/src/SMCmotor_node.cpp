#include <memory>
#include <iostream>
#include <cstring>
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
#include "tutorial_interfaces/msg/mcmd.hpp"     // CHANGE
#include "rclcpp/subscription.hpp"  // Add this line

using std::placeholders::_1;
using namespace std;
int CAN_Socket;
int motor_ids[2] = {0x141, 0x142};

float m1_p=0,m1_temp=0,m1_v=0,m1_tq=0,m2_p=0,m2_temp=0,m2_v=0,m2_tq=0,m1_flag=0,m2_flag=0;
////////////////////////////////////////////////////////////////////////
void CAN_initialization(void){
    const char* command ="sudo ip link set can0 up type can bitrate 1000000";
    int exitCode = std::system(command);

    if (exitCode == 0) {
        std::cout << "Command executed successfully." << std::endl;
    } else {
        std::cerr << "Command failed with exit code " << exitCode << std::endl;
    }
///////////////////////////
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
    if (bind(CAN_Socket, (struct sockaddr *)&addr, sizeof(addr)) == -1) {
        perror("Bind error");
        close(CAN_Socket);
    }
    std::cout << "CAN Bus Initiallized..." << endl;
}

/////////////////////////////////////////////////////////////////////////////////
int torque_float_to_uint(float x, int bits){
    float val = 0;
    if(x >= 0){
        val = x;
    }else{
        val=((float)((1 << bits) - 1)) + x;
    }
  return (int)((val));
}
////////////////////////////////////////////////////////////////////////////////
void enable_motor(int motor_id){
    //
    struct can_frame frame;
        frame.can_id = motor_id;
        frame.can_dlc = 8;
        frame.data[0] = 0x88;
        frame.data[1] = 0x00;
        frame.data[2] = 0x00;
        frame.data[3] = 0x00;
        frame.data[4] = 0x00;
        frame.data[5] = 0x00;
        frame.data[6] = 0x00;
        frame.data[7] = 0x00;
        //cout << "enabling ...."<<endl;
        if (write(CAN_Socket, &frame, sizeof(struct can_frame)) == -1) {
            perror("Write error");
        }
}
/// @brief ///////////////////////////////////////////////////////////////////////////////
/// @param motor_id
/// @return /
void motor_zeropose(int motor_id){
    struct can_frame frame;
        frame.can_id = motor_id;
        frame.can_dlc = 8;
        frame.data[0] = 0x95;
        frame.data[1] = 0x00;
        frame.data[2] = 0x00;
        frame.data[3] = 0x00;
        frame.data[4] = 0x00;
        frame.data[5] = 0x00;
        frame.data[6] = 0x00;
        frame.data[7] = 0x00;
        cout<<"zero positioning..."<<endl;
        if (write(CAN_Socket, &frame, sizeof(struct can_frame)) == -1) {
            perror("Write error");
        }
        while(true){
        struct can_frame received_frame;
        int bytes_read = read(CAN_Socket, &received_frame, sizeof(struct can_frame));
        if (bytes_read == -1) {
            perror("Read error");
        }
        if (bytes_read > 0) {
            if(received_frame.can_id == motor_id){                //if is motor CAN responce
            std::cout << "Motor CAN message ID: " << received_frame.can_id << " Data: ";
            for (int i = 0; i < received_frame.can_dlc; i++) {
                std::cout << std::hex << static_cast<int>(received_frame.data[i]) << " ";
            }
            std::cout << "Motor    " <<motor_id<< "Zero positioned..."<< std::endl;
            break;
            }
        }
        }
}
/// @brief //////////////////////////////////////////////////////////////////////////////
/// @param motor_id
/// @return
void motor_disable(int motor_id){
    struct can_frame frame;
        frame.can_id = motor_id;
        frame.can_dlc = 8;
        frame.data[0] = 0x80;
        frame.data[1] = 0x00;
        frame.data[2] = 0x00;
        frame.data[3] = 0x00;
        frame.data[4] = 0x00;
        frame.data[5] = 0x00;
        frame.data[6] = 0x00;
        frame.data[7] = 0x00;
        cout<<"disabling motor..."<<endl;
        if (write(CAN_Socket, &frame, sizeof(struct can_frame)) == -1) {
            perror("Write error");
        }
        while(true){
        struct can_frame received_frame;
        int bytes_read = read(CAN_Socket, &received_frame, sizeof(struct can_frame));
        if (bytes_read == -1) {
            perror("Read error");
        }
        if (bytes_read > 0) {
            if(received_frame.can_id==motor_id){                //if is motor CAN responce
            std::cout << "Motor CAN message ID: " << received_frame.can_id << " Data: ";
            for (int i = 0; i < received_frame.can_dlc; i++) {
                std::cout << std::hex << static_cast<int>(received_frame.data[i]) << " ";
            }
            std::cout << "Motor  " <<motor_id<<"  is disabled"<< std::endl;
            break;
            }
        }
        }
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void motor_command(int motor_id, int p_des_in, float v_des_in, float tau_ff_in, int pos_direction,  int run_mode) {
    // convert torque data
    float tau_ff = fminf(fmaxf(-2048.0f, tau_ff_in), 2048.0f);
    int t_int = torque_float_to_uint(tau_ff, 16);
    // convert position data
    int p_int = fminf(fmaxf(0, p_des_in*100), 35999);
    int direction = fminf(pos_direction, 1);
    // Pack ints into the CAN message
    struct can_frame frame;
    frame.can_id = motor_id;
    frame.can_dlc = 8;

    if(run_mode == 0){                        //COMMAND IN TORQUE MODE
        frame.data[0] = 0xA1;
        frame.data[1] = 0x00;
        frame.data[2] = 0x00;
        frame.data[3] = 0x00;
        frame.data[4] = static_cast<unsigned char>(((t_int & 0xFF)));
        frame.data[5] = static_cast<unsigned char>((t_int >> 8)& 0xFF);
        frame.data[6] = 0x00;
        frame.data[7] = 0x00;
    }
    else if(run_mode==1){                 //COMMAND IN POSITION MODE
        frame.data[0] = 0xA5;
        frame.data[1] = direction;
        frame.data[2] = 0x00;
        frame.data[3] = 0x00;
        frame.data[4] = static_cast<unsigned char>(((p_int & 0xFF)));
        frame.data[5] = static_cast<unsigned char>((p_int >> 8)& 0xFF);
        frame.data[6] = 0x00;
        frame.data[7] = 0x00;
    }
    else if(run_mode==2){                //COMMAND TO READ MOTOR FEEDBACKS
        frame.data[0] = 0x9C;
        frame.data[1] = 0x00;
        frame.data[2] = 0x00;
        frame.data[3] = 0x00;
        frame.data[4] = 0x00;
        frame.data[5] = 0x00;
        frame.data[6] = 0x00;
        frame.data[7] = 0x00;
    }

    if (write(CAN_Socket, &frame, sizeof(struct can_frame)) == -1) {
            perror("Write error");
        }
}
///////////////////////////////////////////////////////////////////////////////////////////////////
void decodeSMCData(const can_frame& frame) {

    if(frame.can_id==321){
        if((frame.data[0] == 0xA1 or frame.data[0] == 0xA5 or frame.data[0] == 0x9C) & frame.data[1]>10){
            m1_p = (((frame.data[7] << 8) | frame.data[6])/20.2246);        //degree
            m1_v = (frame.data[5] << 8) | frame.data[4];                   //dps
            if(m1_v>60000){m1_v=0;}
            m1_tq = (frame.data[3]<< 8) | frame.data[2];                   //none_unit
            m1_temp = frame.data[1];
            m1_flag=1;
            cout<<m1_v<<endl;
        }
    }

    if(frame.can_id==322){
        if((frame.data[0] == 0xA11 or frame.data[0] == 0xA5 or frame.data[0] == 0x9C) & frame.data[1]>10){
            m2_p = (((frame.data[7] << 8) | frame.data[6])/20.2246);
            m2_v = (frame.data[5] << 8) | frame.data[4];
            if(m2_v>60000){m1_v=0;}
            m2_tq = (frame.data[3]<< 8) | frame.data[2];
            m2_temp = frame.data[1];
            m2_flag=1;
        }
    }

}
////////////////////////////////////////////////////////////////////////////////////////////////////
class MinimalSubscriber : public rclcpp::Node
{
public:
  MinimalSubscriber()
  : Node("minimal_subscriber")
  {
    subscription_ = this->create_subscription<tutorial_interfaces::msg::Mcmd>("topic", 1, std::bind(&MinimalSubscriber::topic_callback, this, _1));
  }

private:
  void topic_callback(const tutorial_interfaces::msg::Mcmd::SharedPtr msg) const       // CHANGE
  {
    float m1_torque = float(msg->smctorque);
    //loat m2_torque = float(msg->torque2);
    motor_command(motor_ids[0],0 ,0 ,m1_torque ,0 , 0);
    std::this_thread::sleep_for(std::chrono::microseconds(450)); // Sleep set 900us  for with fsr logging >>>> rate=240        Sleep set 1350us  for without fsr logging >>>> rate=240
    //motor_command(motor_ids[1],0 ,0 ,m2_torque ,0 , 0);
    //std::this_thread::sleep_for(std::chrono::microseconds(1350)); // Sleep set 900us  for with fsr logging >>>> rate=240
  }
  rclcpp::Subscription<tutorial_interfaces::msg::Mcmd>::SharedPtr subscription_;       // CHANGE
};

////////////////////////////////////////////////////////////////////////////////////////////////////
int main(int argc, char * argv[])
{
    CAN_initialization();
    ////////////////////////////////////////////////////////////////////////////////
    enable_motor(motor_ids[0]);
    //enable_motor(motor_ids[1]);

    motor_zeropose(motor_ids[0]);
    //motor_zeropose(motor_ids[1]);
  ///////////////////////////////////ROS run/////////////////////////////////////////
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MinimalSubscriber>());
  //////////////////////////////////////////////////////////////////////////////////
    motor_disable(motor_ids[0]);
    //motor_disable(motor_ids[1]);
    close(CAN_Socket);
    rclcpp::shutdown();
    return 0;
}
