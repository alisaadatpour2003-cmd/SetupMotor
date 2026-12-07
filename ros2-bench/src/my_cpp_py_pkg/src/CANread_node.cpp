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
#include <unistd.h>
#include <vector>
#include <csignal>
#include <cstdlib>
#include <iomanip>

#include "rclcpp/rclcpp.hpp"
#include "tutorial_interfaces/msg/ca_nrespond.hpp"

extern "C" {
#include "my_cpp_py_pkg/Definitions.h"
}

using namespace std::chrono_literals;

// --- Global flag for shutdown signal ---
volatile sig_atomic_t g_running = 1;
unsigned int ulErrorCode = 0;
void* g_pKeyHandle = nullptr;

// --- Signal Handler Function ---
void signalHandler(int signum) {
    std::cout << "\nInterrupt signal (" << signum << ") received. Stopping logger and saving data..." << std::endl;
    g_running = 0;
}

namespace MotorCAN{
    const int Command_Address = 0;
    const int Stream_List_Address = 4;
    const int Stream1_Data_Address = 72;
    const int Stream2_Data_Address = 73;
    const int Remote_Request1_Address = 12;
    const int Remote_Respond1_Address = 20;
    const uint8_t Start_Stream_Command = 5;
    const uint8_t Stop_Stream_Command = 6;
    const uint8_t AIN2_STREAM_ID = 23;
}

std::mutex data_mutex;
std::string canInterface = "can1";
const unsigned short NODE_ID = 31;
const std::string DEVICE_NAME = "EPOS4";
const std::string PROTOCOL_STACK_NAME = "CANopen";
const std::string INTERFACE_NAME = "CAN_mcp251x 0";
const std::string PORT_NAME = "CAN0";
const int BAUDRATE = 1000000;

int CAN_Socket;
const int g_target_node_id = 6;

int tmotor_flag[2] = {0, 0};
int smc_flag[2] = {0, 0};
int maxon_flag[1] = {0};
int fum_flag = 0;

float mp1 = 0, mv1 = 0, mt1 = 0;
float mp2 = 0, mv2 = 0, mt2 = 0;
float smc1_p = 0, smc1_v = 0, smc1_tq = 0, smc1_temp = 0;
float smc2_p = 0, smc2_v = 0, smc2_tq = 0, smc2_temp = 0;
float maxon_p = 0.0f, maxon_v = 0.0f , maxon_tq=0.0f;
float fum_torque = 0.0f, fum_speed = 0.0f, fum_position = 0.0f, fum_ain2 = 0.0f;


float uint_to_float(int x_int, float x_min, float x_max, int bits) {
    float span = x_max - x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + x_min;
}

void decode_SMC_MotorFrame(const unsigned char* CAN_reply_msg, float* response) {
    int id = CAN_reply_msg[0];
    int p_int = (CAN_reply_msg[1] << 8) | CAN_reply_msg[2];
    int v_int = (CAN_reply_msg[3] << 4) | (CAN_reply_msg[4] >> 4);
    int i_int = ((CAN_reply_msg[4] & 0xF) << 8) | CAN_reply_msg[5];
    response[0] = id;
    response[1] = uint_to_float(p_int, -12.5f, 12.5f, 16);
    response[2] = uint_to_float(v_int, -50.0f, 50.0f, 12);
    response[3] = uint_to_float(i_int, -65.0f, 65.0f, 12);
    response[4] = 0;
    response[5] = 1;
}

void decodeSMCData(const unsigned char* CAN_reply_msg, float* response) {
    response[0] = 321;
    response[1] = (((CAN_reply_msg[7] << 8) | CAN_reply_msg[6]) / 20.2246);
    float m1_v = (CAN_reply_msg[5] << 8) | CAN_reply_msg[4];
    if (m1_v > 60000) m1_v = 0;
    response[2] = m1_v;
    response[3] = (CAN_reply_msg[3] << 8) | CAN_reply_msg[2];
    response[4] = CAN_reply_msg[1];
    response[5] = 1;
    std::cout<<response[1]<<std::endl;
}

void decodeFUMFrame(const can_frame& frame) {
    if (((frame.can_id >> 7) & 0x0F) != g_target_node_id) return;
    int app_id = frame.can_id & 0x7F;

    std::lock_guard<std::mutex> lock(data_mutex);
    if (app_id == MotorCAN::Stream1_Data_Address && frame.can_dlc == 8) {
        memcpy(&fum_torque, &frame.data[0], sizeof(float));
        memcpy(&fum_speed,  &frame.data[4], sizeof(float));
    } else if (app_id == MotorCAN::Stream2_Data_Address && frame.can_dlc == 8) {
        memcpy(&fum_position, &frame.data[4], sizeof(float));
    } else if (app_id == MotorCAN::Remote_Respond1_Address && frame.can_dlc >= 4) {
        memcpy(&fum_ain2, &frame.data[0], sizeof(float));
    }
    fum_flag = 1;
}

void sendCanFrame(uint32_t can_id, const std::vector<uint8_t>& data) {
    struct can_frame frame;
    frame.can_id = can_id;
    frame.can_dlc = data.size();
    std::copy(data.begin(), data.end(), frame.data);
    write(CAN_Socket, &frame, sizeof(frame));
}

void sendByteCommand(int node_id, uint8_t command_val) {
    uint32_t id = (static_cast<uint32_t>(node_id) << 7) | MotorCAN::Command_Address;
    sendCanFrame(id, {command_val});
}

void decodeSensorData(const can_frame& frame) {
    float decoded_response[6];
    std::lock_guard<std::mutex> lock(data_mutex);

    if (frame.can_id == 321 && frame.data[0] == 0xA1 && frame.data[1] > 10) {
        decodeSMCData(frame.data, decoded_response);
        smc1_p = decoded_response[1];
        smc1_v = decoded_response[2];
        smc1_tq = decoded_response[3];
        smc1_temp = decoded_response[4];
        smc_flag[0] = 1;
    } else if (frame.can_id == 322 && frame.data[0] == 0xA1 && frame.data[1] > 10) {
        decodeSMCData(frame.data, decoded_response);
        smc2_p = decoded_response[1];
        smc2_v = decoded_response[2];
        smc2_tq = decoded_response[3];
        smc2_temp = decoded_response[4];
        smc_flag[1] = 1;
    } else if (frame.can_id == 0) {
        decode_SMC_MotorFrame(frame.data, decoded_response);
        if (decoded_response[0] == 1) {
            mp1 = decoded_response[1];
            mv1 = decoded_response[2];
            mt1 = decoded_response[3];
            tmotor_flag[0] = 1;
        } else if (decoded_response[0] == 2) {
            mp2 = decoded_response[1];
            mv2 = decoded_response[2];
            mt2 = decoded_response[3];
            tmotor_flag[1] = 1;
        }
    }
}
//////////////////////////////////////////////////////////////////////////////////////
void ReadCANData(const std::string& interfaceName) {
    struct can_frame frame;
    tmotor_flag[0] = tmotor_flag[1] = 0;
    smc_flag[0] = smc_flag[1] = 0;

    int flags = 0;

    while (smc_flag[0]==0) {
        int nbytes = read(CAN_Socket, &frame, sizeof(struct can_frame));
        if (nbytes > 0) {
            decodeSensorData(frame);
        }
        flags = smc_flag[0] + tmotor_flag[0] ;
    }
}

void maxon_thread() {
    struct can_frame frame;
    uint8_t* data;
    while (true) {
        int nbytes = read(CAN_Socket, &frame, sizeof(frame));
        if (nbytes <= 0) continue;

        data = frame.data;

        uint16_t status = 0;
        int32_t position = 0;
        int16_t torque = 0;
        int32_t velocity = 0;

        // ---- TPDO3: 0x39F (Status + Position + Torque)
        if (frame.can_id == 0x39F && frame.can_dlc >= 8) {
            std::memcpy(&status,  &data[0], 2);
            std::memcpy(&position,&data[2], 4);
            std::memcpy(&torque,  &data[6], 2);
        }

        // ---- TPDO4: 0x49F (Velocity)
        if (frame.can_id == 0x49F && frame.can_dlc >= 4) {
            std::memcpy(&velocity, &data[0], 4);
        }

        // ---- Update shared variables safely
        {
            std::lock_guard<std::mutex> lock(data_mutex);
            maxon_p = static_cast<float>(position) / 16384.0f;
            maxon_tq = static_cast<float>(torque);
            maxon_v = static_cast<float>(velocity);
            maxon_flag[0] = 1;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}



void fum_thread() {
    struct timeval tv = {0, 10000};
    setsockopt(CAN_Socket, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    struct can_frame frame;
    sendByteCommand(g_target_node_id, MotorCAN::Stop_Stream_Command);
    std::vector<uint8_t> stream_ids = {MotorCAN::AIN2_STREAM_ID};
    uint32_t config_id = (g_target_node_id << 7) | MotorCAN::Stream_List_Address;
    sendCanFrame(config_id, stream_ids);
    usleep(100);
    sendByteCommand(g_target_node_id, MotorCAN::Start_Stream_Command);
    while (rclcpp::ok()) {
        int nbytes = read(CAN_Socket, &frame, sizeof(frame));
        if (nbytes == sizeof(frame)) {
            decodeFUMFrame(frame);
            fum_flag=1;
        }
    }

}

class MinimalPublisher : public rclcpp::Node {
public:
    MinimalPublisher() : Node("minimal_publisher") {
        publisher_ = this->create_publisher<tutorial_interfaces::msg::CANrespond>("CANdata", 10);
        timer_ = this->create_wall_timer(std::chrono::milliseconds(1), std::bind(&MinimalPublisher::timer_callback, this));
    }

private:
    void timer_callback() {
        auto msg = tutorial_interfaces::msg::CANrespond();
        ReadCANData(canInterface);
        std::cout<<smc_flag[0]<<",,"<<fum_flag<<",,"<< maxon_flag[0]<<std::endl;
        std::lock_guard<std::mutex> lock(data_mutex);
        if(smc_flag[0]==1 ){
            msg.smcr_pos = smc1_p;
            msg.smcr_vel = smc1_v;
            msg.smcr_trq = smc1_tq;
            msg.maxon_pos = maxon_p;
            msg.maxon_vel = maxon_v;
            msg.maxon_torque = maxon_tq;
            msg.fum_torque = fum_torque;
            msg.fum_speed = fum_speed;
            msg.fum_position = fum_position;
            msg.fum_ain2 = fum_ain2;
            maxon_flag[0]= fum_flag= smc_flag[0]=0;
            publisher_->publish(msg);
        }

    }

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<tutorial_interfaces::msg::CANrespond>::SharedPtr publisher_;
};




int main(int argc, char* argv[]) {

    CAN_Socket = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (CAN_Socket < 0) { perror("Socket"); return 1; }


    struct ifreq ifr;
    std::strcpy(ifr.ifr_name, canInterface.c_str());
    ioctl(CAN_Socket, SIOCGIFINDEX, &ifr);

    struct sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(CAN_Socket, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        perror("Bind"); close(CAN_Socket); return 1;
    }


    signal(SIGINT, signalHandler);


    // --- Open the device ---
    std::cout << "INFO: Opening device for passive logging..." << std::endl;
    g_pKeyHandle = VCS_OpenDevice((char*)DEVICE_NAME.c_str(), (char*)PROTOCOL_STACK_NAME.c_str(), (char*)INTERFACE_NAME.c_str(), (char*)PORT_NAME.c_str(), &ulErrorCode);
    if (!g_pKeyHandle) {
        std::cerr << "ERROR: VCS_OpenDevice failed." << std::endl;
        return 1;
    }
    if (VCS_SetProtocolStackSettings(g_pKeyHandle, BAUDRATE, 500, &ulErrorCode) == 0) {
        std::cerr << "ERROR: VCS_SetProtocolStackSettings failed." << std::endl;
        VCS_CloseDevice(g_pKeyHandle, &ulErrorCode);
        return 1;
    }
    VCS_SendNMTService(g_pKeyHandle, NODE_ID, 0x01, &ulErrorCode);

    std::thread fumCANThread(fum_thread);
    std::thread maxonCANThread(maxon_thread);  // <--- Add this
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MinimalPublisher>());

    if (fumCANThread.joinable()) fumCANThread.join();
    if (maxonCANThread.joinable()) maxonCANThread.join();  // <--- Add this
    rclcpp::shutdown();

    if (g_pKeyHandle) {
        VCS_CloseDevice(g_pKeyHandle, &ulErrorCode);
    }
    close(CAN_Socket);
    return 0;
}
