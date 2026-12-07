#include <iostream>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <unistd.h>
#include <csignal>
#include <chrono>
#include <thread>
#include <iomanip>
#include <cmath> // For M_PI
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tutorial_interfaces/msg/mcmd.hpp"     // CHANGE
#include "rclcpp/subscription.hpp"  // Add this line
#include <functional>



extern "C" {
#include "my_cpp_py_pkg/Definitions.h"
}

// --- Add missing type definition ---
typedef int BOOL;
#ifndef TRUE
#define TRUE 1
#endif
#ifndef FALSE
#define FALSE 0
#endif
// -----------------------------------

// --- Global flag for shutdown signal ---
volatile sig_atomic_t g_running = 1;

// --- Signal Handler Function ---
void signalHandler(int signum) {
    std::cout << "\nInterrupt signal (" << signum << ") received. Shutting down..." << std::endl;
    g_running = 0;
}

// --- Simplified struct for CSP mode trajectory ---
struct TrajectoryPoint {
    long position;
};

namespace EposController {

// --- HARDWARE & CONTROL CONFIGURATION ---
const unsigned short NODE_ID = 31;
const std::string DEVICE_NAME = "EPOS4";
const std::string PROTOCOL_STACK_NAME = "CANopen";
const std::string INTERFACE_NAME = "CAN_mcp251x 0";
const std::string PORT_NAME = "CAN0";
const int BAUDRATE = 1000000;
const int CYCLE_PERIOD_MS = 4; // Cycle time in milliseconds (1ms = 1000 Hz)
const int ENCODER_RESOLUTION_QC = 16384;
// -----------------------------

void* g_pKeyHandle = nullptr;
unsigned int g_ulErrorCode = 0;

// --- Utility Functions ---
void LogError(const std::string& functionName, unsigned int errorCode) {
    char errorInfo[256];
    VCS_GetErrorInfo(errorCode, errorInfo, 256);
    std::cerr << "ERROR: " << functionName << " failed. Code: 0x" << std::hex << errorCode << " (" << errorInfo << ")" << std::endl;
}

void LogInfo(const std::string& message) {
    std::cout << "INFO: " << message << std::endl;
}

// --- File Reading Function for CSP Trajectory with Unit Conversion ---
bool LoadTrajectoryFromFile(const std::string& filename, std::vector<TrajectoryPoint>& trajectory) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "ERROR: Could not open trajectory file: " << filename << std::endl;
        return false;
    }
    std::string line;
    std::getline(file, line); // Skip header

    while (std::getline(file, line)) {
        if (line.empty()) continue;
        try {
            std::stringstream ss(line);
            std::string value;
            std::getline(ss, value, ','); // Read the first value (position in radians)

            double position_in_radians = std::stod(value);
            long position_in_qc = static_cast<long>((position_in_radians / (2.0 * M_PI)) * ENCODER_RESOLUTION_QC * 51);

            trajectory.push_back({position_in_qc});
        } catch (const std::exception& e) {
            std::cerr << "ERROR: Invalid data in '" << filename << "'. Line: " << line << std::endl;
            file.close();
            return false;
        }
    }
    file.close();
    LogInfo("Successfully loaded and converted " + std::to_string(trajectory.size()) + " points into memory from " + filename);
    return true;
}

// --- Core Functions ---
bool OpenDevice() {
    LogInfo("Opening device...");
    g_pKeyHandle = VCS_OpenDevice((char*)DEVICE_NAME.c_str(), (char*)PROTOCOL_STACK_NAME.c_str(), (char*)INTERFACE_NAME.c_str(), (char*)PORT_NAME.c_str(), &g_ulErrorCode);
    if (!g_pKeyHandle) { LogError("VCS_OpenDevice", g_ulErrorCode); return false; }
    if (VCS_SetProtocolStackSettings(g_pKeyHandle, BAUDRATE, 500, &g_ulErrorCode) == 0) { LogError("VCS_SetProtocolStackSettings", g_ulErrorCode); return false; }
    return true;
}

void CloseDevice() {
    if (g_pKeyHandle) {
        LogInfo("Closing device...");
        VCS_SetDisableState(g_pKeyHandle, NODE_ID, &g_ulErrorCode);
        VCS_CloseDevice(g_pKeyHandle, &g_ulErrorCode);
    }
}

// --- Main prepration mode ---
void PrepareMotorCSPMode() {
    LogInfo("--- Preparing Motor for CSP Mode ---");
    unsigned int bytesWritten = 0;

    // 1. Clear any existing faults
    BOOL isFault = FALSE;
    if (VCS_GetFaultState(g_pKeyHandle, NODE_ID, &isFault, &g_ulErrorCode) != 0 && isFault) {
        LogInfo("Faults found, clearing...");
        if (VCS_ClearFault(g_pKeyHandle, NODE_ID, &g_ulErrorCode) == 0) {
            LogError("VCS_ClearFault", g_ulErrorCode);
            return;
        }
    }

    // 2. Set Operation Mode to CSP
    char operationMode = 8;
    LogInfo("Activating CSP Mode...");
    if (VCS_SetObject(g_pKeyHandle, NODE_ID, 0x6060, 0, &operationMode, 1, &bytesWritten, &g_ulErrorCode) == 0) {
        LogError("VCS_SetObject (Set Operation Mode to CSP)", g_ulErrorCode);
        return;
    }

    // 3. Set the Interpolation Time Period
    unsigned char cycleTimeMs = CYCLE_PERIOD_MS;
    LogInfo("Setting Interpolation Time Period to " + std::to_string(CYCLE_PERIOD_MS) + "ms...");
    if (VCS_SetObject(g_pKeyHandle, NODE_ID, 0x60C2, 1, &cycleTimeMs, 1, &bytesWritten, &g_ulErrorCode) == 0) {
        LogError("VCS_SetObject (Set Interpolation Time)", g_ulErrorCode);
        return;
    }

    // 4. Enable the Motor
    LogInfo("Enabling drive...");
    if (VCS_SetEnableState(g_pKeyHandle, NODE_ID, &g_ulErrorCode) == 0) {
        LogError("VCS_SetEnableState", g_ulErrorCode);
        return;
    }

    LogInfo("Motor is ready for CSP commands.");
}


bool ResetPositionToZero() {
    LogInfo("--- Starting Encoder Reset Procedure ---");
    if (VCS_SetEnableState(g_pKeyHandle, NODE_ID, &g_ulErrorCode) == 0) { LogError("VCS_SetEnableState (pre-homing)", g_ulErrorCode); return false; }
    usleep(50000);

    int currentPosition = 0;
    const int homePositionValue = 0;
    const short homingMethod = 35; // Homing on Current Position (no movement)

    VCS_HaltPositionMovement(g_pKeyHandle, NODE_ID, &g_ulErrorCode);
    VCS_GetPositionIs(g_pKeyHandle, NODE_ID, &currentPosition, &g_ulErrorCode);
    LogInfo("Position BEFORE reset = " + std::to_string(currentPosition));

    if (VCS_ActivateHomingMode(g_pKeyHandle, NODE_ID, &g_ulErrorCode) == 0) { LogError("VCS_ActivateHomingMode", g_ulErrorCode); return false; }
    if (VCS_SetHomingParameter(g_pKeyHandle, NODE_ID, 1000, 100, 100, 0, 0, homePositionValue, &g_ulErrorCode) == 0) { LogError("VCS_SetHomingParameter", g_ulErrorCode); return false; }
    LogInfo("Executing homing on current position (Method 35)...");
    if (VCS_FindHome(g_pKeyHandle, NODE_ID, homingMethod, &g_ulErrorCode) == 0) { LogError("VCS_FindHome", g_ulErrorCode); return false; }
    if (VCS_WaitForHomingAttained(g_pKeyHandle, NODE_ID, 5000, &g_ulErrorCode) == 0) { LogError("VCS_WaitForHomingAttained", g_ulErrorCode); return false; }

    usleep(50000);
    VCS_GetPositionIs(g_pKeyHandle, NODE_ID, &currentPosition, &g_ulErrorCode);
    LogInfo("Homing complete. Final position reported as: " + std::to_string(currentPosition));

    return true;
}


} // namespace EposController


//////////////////////////////////////////////////////////////////////////////////////////
class MinimalSubscriber : public rclcpp::Node
{
public:
  MinimalSubscriber()
  : Node("minimal_subscriber")
  {
    subscription_ = this->create_subscription<tutorial_interfaces::msg::Mcmd>(
      "topic", 10,
      std::bind(&MinimalSubscriber::topic_callback, this, std::placeholders::_1)
    );
  }

private:
  void topic_callback(const tutorial_interfaces::msg::Mcmd::SharedPtr msg) const
  {
    float maxon_pose_rad = msg->maxonposition; // in radians
    long targetPosition = static_cast<long>((maxon_pose_rad / (2.0 * M_PI)) * EposController::ENCODER_RESOLUTION_QC * 51);

    unsigned int bytesWritten = 0;
    if (VCS_SetObject(EposController::g_pKeyHandle, EposController::NODE_ID, 0x607A, 0, &targetPosition, 4, &bytesWritten, &EposController::g_ulErrorCode) == 0) {
        EposController::LogError("VCS_SetObject (Set Target Position)", EposController::g_ulErrorCode);
    } else {
        std::cout << "Target position (QC): " << targetPosition << std::endl;
    }

    //std::this_thread::sleep_for(std::chrono::microseconds(500));
  }

  rclcpp::Subscription<tutorial_interfaces::msg::Mcmd>::SharedPtr subscription_;
};

/////////////////////////////////////////////////////////////////////////////////////////////////

int main(int argc, char * argv[])
{
    signal(SIGINT, signalHandler);
    using namespace EposController;

    // 1. Load CSV trajectory file (optional - not needed anymore for execution)
    std::vector<TrajectoryPoint> trajectory;
    LoadTrajectoryFromFile("DegreeTorque_Knee.csv", trajectory); // Optional, maybe used for logging/debug

    // 2. Open device and prepare motor in CSP mode
    if (!OpenDevice()) {
        CloseDevice();
        return 1;
    }
    ResetPositionToZero();

    PrepareMotorCSPMode();

    // 3. Run ROS node to receive positions via topic
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MinimalSubscriber>());

    // 4. Cleanup
    CloseDevice();
    LogInfo("Program finished.");
    rclcpp::shutdown();
    return 0;
}
