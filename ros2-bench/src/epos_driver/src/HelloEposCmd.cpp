//============================================================================
// Name        : Epos4_CSP_from_CSV.cpp
// Author      : Gemini
// Description : A robust program to run a Maxon EPOS4 controller in Cyclic
//               Synchronous Position (CSP) mode by executing a trajectory
//               loaded from a CSV file.
//============================================================================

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

extern "C" {
#include "Definitions.h"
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
const int CYCLE_PERIOD_MS = 1; // Cycle time in milliseconds (1ms = 1000 Hz)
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

// --- UPDATED: File Reading Function for CSP Trajectory with Unit Conversion ---
bool LoadTrajectoryFromFile(const std::string& filename, std::vector<TrajectoryPoint>& trajectory) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "ERROR: Could not open trajectory file: " << filename << std::endl;
        return false;
    }
    std::string line;
    // Assuming the CSV has a header, skip the first line
    std::getline(file, line);

    while (std::getline(file, line)) {
        if (line.empty()) continue;
        try {
            // For CSP, we only need the first column (position)
            std::stringstream ss(line);
            std::string value;
            std::getline(ss, value, ','); // Read the first value before the comma

            // --- Convert value from radians to quadcounts ---
            double position_in_radians = std::stod(value);
            long position_in_qc = static_cast<long>((position_in_radians / (2.0 * M_PI)) * ENCODER_RESOLUTION_QC*51);
            // ----------------------------------------------------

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

// --- Main Execution Logic ---
void ExecuteCspTrajectory(const std::vector<TrajectoryPoint>& trajectory) {
    LogInfo("--- Starting CSP Trajectory Execution ---");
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

    // 2. Set Operation Mode to CSP (must be done while disabled)
    char operationMode = 8;
    LogInfo("Activating CSP Mode...");
    if (VCS_SetObject(g_pKeyHandle, NODE_ID, 0x6060, 0, &operationMode, 1, &bytesWritten, &g_ulErrorCode) == 0) {
        LogError("VCS_SetObject (Set Operation Mode to CSP)", g_ulErrorCode);
        return;
    }

    // 3. Set the Interpolation Time Period (Cycle Time)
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
    LogInfo("Motor is ready.");

    // 5. The Real-Time Control Loop
    LogInfo("Starting real-time control loop. Press Ctrl+C to stop.");

    for (size_t i = 0; i < trajectory.size() && g_running; ++i) {
        auto cycleStartTime = std::chrono::high_resolution_clock::now();

        long targetPosition = trajectory[i].position;

        if (VCS_SetObject(g_pKeyHandle, NODE_ID, 0x607A, 0, &targetPosition, 4, &bytesWritten, &g_ulErrorCode) == 0) {
            LogError("VCS_SetObject (Set Target Position)", g_ulErrorCode);
            break;
        }

        // --- Integrated Data Logging ---
        int actualPosition = 0;
        int actualVelocity = 0;
        VCS_GetPositionIs(g_pKeyHandle, NODE_ID, &actualPosition, &g_ulErrorCode);
        VCS_GetVelocityIsAveraged(g_pKeyHandle, NODE_ID, &actualVelocity, &g_ulErrorCode);

        std::cout << "\r"
                  << "Target: " << std::setw(8) << targetPosition
                  << " | Actual: " << std::setw(8) << actualPosition << " qc"
                  << " | Velocity: " << std::setw(5) << actualVelocity << " rpm   "
                  << std::flush;
        // -----------------------------

        auto cycleEndTime = std::chrono::high_resolution_clock::now();
        auto cycleDuration = std::chrono::duration_cast<std::chrono::microseconds>(cycleEndTime - cycleStartTime);
        if (cycleDuration.count() < CYCLE_PERIOD_MS * 1000) {
            usleep((CYCLE_PERIOD_MS * 1000) - cycleDuration.count());
        }
    }

    VCS_HaltPositionMovement(g_pKeyHandle, NODE_ID, &g_ulErrorCode);
    LogInfo("\nMotion complete.");
}

} // namespace EposController


int main() {
    signal(SIGINT, signalHandler);

    using namespace EposController;

    // 1. Load the trajectory from the specified CSV file
    std::vector<TrajectoryPoint> trajectory;
    if (!LoadTrajectoryFromFile("DegreeTorque_Knee.csv", trajectory) || trajectory.empty()) {
        return 1;
    }

    // 2. Connect to the device
    if (!OpenDevice()) {
        CloseDevice();
        return 1;
    }

    // 3. Execute the trajectory
    ExecuteCspTrajectory(trajectory);

    // 4. Clean up
    CloseDevice();
    LogInfo("Program finished.");
    return 0;
}
