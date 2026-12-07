#include <vector>
#include <csignal>    // For signal handling
#include <limits>     // For numeric_limits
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
// Using std namespace for cleaner code
using namespace std;

// --- Constants for Motor Control via CAN ---
namespace MotorCAN {
    // Application Layer Addresses
    const int Command_Address      = 0;
    const int EXE_SetPoint_Address = 64;
    const int EXE_Mode_Address     = 69;

    // Command values (sent to Command_Address)
    const uint8_t Start_Control_Command = 7;
    const uint8_t Stop_Control_Command  = 8;

    // Mechanical Control Modes (sent to EXE_Mode_Address as int32_t)
    const int32_t Torque_Control_Mode = 1;
} // namespace MotorCAN

// --- Global variables ---
int g_CAN_Socket = -1;
int g_target_node_id = 6; // The 3-bit node ID (0-7) of the target motor

// --- Core CAN Communication Functions ---

/**
 * @brief Initializes the CAN interface (e.g., can1).
 * * This function brings up the specified CAN interface and binds a raw socket to it.
 * It will exit the program on failure.
 */
void CAN_initialization(void) {
    // Command to bring the CAN interface up with a specific bitrate
    const char* command = "sudo ip link set can0 up type can bitrate 1000000";
    cout << "Attempting to configure can0: " << command << endl;

    // Execute the system command
    if (std::system(command) != 0) {
        cerr << "Warning: Command to set up 'can0' failed. This might require sudo privileges "
             << "or for the interface to be already configured." << endl;
    }

    // Create a raw CAN socket
    g_CAN_Socket = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (g_CAN_Socket == -1) {
        perror("Error creating CAN socket");
        exit(EXIT_FAILURE);
    }

    // Get the interface index for "can1"
    struct ifreq ifr;
    std::strcpy(ifr.ifr_name, "can0");
    if (ioctl(g_CAN_Socket, SIOCGIFINDEX, &ifr) == -1) {
        perror("Error getting interface index for can0");
        close(g_CAN_Socket);
        exit(EXIT_FAILURE);
    }

    // Bind the socket to the CAN interface
    struct sockaddr_can addr;
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(g_CAN_Socket, (struct sockaddr *)&addr, sizeof(addr)) == -1) {
        perror("Error binding CAN socket");
        close(g_CAN_Socket);
        exit(EXIT_FAILURE);
    }
    cout << "CAN Bus Initialized on can0." << endl;
}

/**
 * @brief Sends a float value over the CAN bus.
 * @param node_id The target motor's node ID (0-7).
 * @param app_address The specific parameter address to write to.
 * @param value The float value to send.
 */
void sendFloatToMotor(int node_id, int app_address, float value) {
    if (g_CAN_Socket < 0) return;
    struct can_frame frame;
    // The CAN ID is constructed from the 3-bit node ID and the 7-bit application address
    frame.can_id = (static_cast<uint32_t>(node_id) << 7) | app_address;
    frame.can_dlc = sizeof(float);
    memcpy(frame.data, &value, sizeof(float));

    if (write(g_CAN_Socket, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame)) {
        perror("Write error - sendFloatToMotor");
    }
}

/**
 * @brief Sends a 32-bit integer value over the CAN bus.
 * @param node_id The target motor's node ID (0-7).
 * @param app_address The specific parameter address to write to.
 * @param value The int32_t value to send (used for setting the mode).
 */
void sendInt32ToMotor(int node_id, int app_address, int32_t value) {
    if (g_CAN_Socket < 0) return;
    struct can_frame frame;
    frame.can_id = (static_cast<uint32_t>(node_id) << 7) | app_address;
    frame.can_dlc = sizeof(int32_t);
    memcpy(frame.data, &value, sizeof(int32_t));

    if (write(g_CAN_Socket, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame)) {
        perror("Write error - sendInt32ToMotor");
    }
}

/**
 * @brief Sends a single-byte command (like start/stop) over the CAN bus.
 * @param node_id The target motor's node ID (0-7).
 * @param command_val The byte command to send.
 */
void sendByteCommandToMotor(int node_id, uint8_t command_val) {
    if (g_CAN_Socket < 0) return;
    struct can_frame frame;
    frame.can_id = (static_cast<uint32_t>(node_id) << 7) | MotorCAN::Command_Address;
    frame.can_dlc = 1;
    frame.data[0] = command_val;
    // Zero out the rest of the data payload
    for (int i = 1; i < CAN_MAX_DLEN; ++i) frame.data[i] = 0x00;

    if (write(g_CAN_Socket, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame)) {
        perror("Write error - sendByteCommandToMotor");
    }
}

// --- New Function for Torque Mode ---

/**
 * @brief Sets the motor to torque control mode with a specific torque setpoint.
 * * This function sends the necessary sequence of CAN frames to command the motor
 * into torque mode.
 * * @param node_id The target motor's node ID (0-7).
 * @param torque The desired torque value (in your controller's units, e.g., N-m or Amps).
 */
void enterTorqueMode(int node_id, float torque) {
    cout << "\n--- Entering Torque Control Mode ---" << endl;


    // 2. Set the torque setpoint.
    cout << "2. Sending torque setpoint: " << torque << "..." << endl;
    sendFloatToMotor(node_id, MotorCAN::EXE_SetPoint_Address, torque);
    usleep(20000); // 20ms delay.

    // 3. Send the command to start the control loop.
    cout << "3. Sending Start Control command..." << endl;
    sendByteCommandToMotor(node_id, MotorCAN::Start_Control_Command);
    usleep(20000);

    cout << "--- Motor should now be in torque control mode. ---" << endl;
}


// --- Signal Handler & Main ---

/**
 * @brief Handles Ctrl+C (SIGINT) to stop the motor and clean up.
 */
void signalHandler(int signum) {
    cout << "\nCtrl+C detected. Stopping motor and exiting." << endl;
    if (g_CAN_Socket >= 0 && g_target_node_id >= 0) {
        sendByteCommandToMotor(g_target_node_id, MotorCAN::Stop_Control_Command);
        cout << "Stop command sent to motor node " << g_target_node_id << "." << endl;
        usleep(100000); // Give a moment for the command to be sent
    }
    if (g_CAN_Socket >= 0) {
        close(g_CAN_Socket);
        g_CAN_Socket = -1;
    }
    exit(signum);
}

/**
 * @brief Helper to get validated user input for a float.
 */
float getFloatInput(const string& prompt) {
    float value;
    while (true) {
        cout << prompt;
        cin >> value;
        if (cin.good()) {
            break;
        } else {
            cout << "Invalid input. Please enter a numeric value." << endl;
            cin.clear();
            cin.ignore(numeric_limits<streamsize>::max(), '\n');
        }
    }
    return value;
}
///////////////////////////////////////////////////////////////////////////////////////////////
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
    g_target_node_id = 6;
    float desired_torque_ = static_cast<float>(msg->fumtorque);
    RCLCPP_INFO(this->get_logger(), "Received torque: %f", desired_torque_);
    enterTorqueMode(g_target_node_id, desired_torque_);
    //std::this_thread::sleep_for(std::chrono::microseconds(1350)); // Sleep set 900us  for with fsr logging >>>> rate=240        Sleep set 1350us  for without fsr logging >>>> rate=240
  }
  rclcpp::Subscription<tutorial_interfaces::msg::Mcmd>::SharedPtr subscription_;       // CHANGE
};
//////////////////////////////////////////////////////////////////////////////////////////////////////////
int main(int argc, char *argv[]) {
    // Register signal handler for clean exit
    signal(SIGINT, signalHandler);

    // Initialize the CAN bus
    CAN_initialization();
    int node_id = 6;
    // 1. Set the control mode to Torque Control.
    cout << "1. Setting mode to Torque Control (" << MotorCAN::Torque_Control_Mode << ")..." << endl;
    sendInt32ToMotor(node_id, MotorCAN::EXE_Mode_Address, MotorCAN::Torque_Control_Mode);
      ///////////////////////////////////ROS run/////////////////////////////////////////
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MinimalSubscriber>());
  //////////////////////////////////////////////////////////////////////////////////
    // Wait indefinitely for a signal (like Ctrl+C)
    while (true) {
        pause();
    }
    rclcpp::shutdown();
    return 0;
}
