//============================================================================
// Name        : MinimalDataLogger.cpp
// Author      : Gemini
// Description : A minimal, PASSIVE program to continuously log data from an
//               EPOS4 controller, including target position from shared memory,
//               and save the results to a CSV file on exit.
//============================================================================

#include <iostream>
#include <string>
#include <vector>
#include <fstream>
#include <unistd.h>
#include <stdio.h>
#include <sys/select.h>
#include <iomanip>
#include <chrono>

// Headers for Shared Memory
#include <sys/mman.h>
#include <fcntl.h>

extern "C" {
#include "Definitions.h"
}

// --- Type definition ---
typedef int BOOL;
#ifndef TRUE
#define TRUE 1
#endif
#ifndef FALSE
#define FALSE 0
#endif
// -----------------------

// --- This structure must be IDENTICAL in the main control program ---
struct SharedData {
    long targetPosition;
};
// -----------------------------------------------------------------

// --- NEW: Structure for logging data points ---
struct LogEntry {
    double timestamp_ms;
    long targetPosition;
    int actualPosition;
    int actualVelocity;
};
// --------------------------------------------

// --- Name for the shared memory block ---
const char* SHM_NAME = "/epos_target_data";
// ----------------------------------------

// --- Hardware Configuration ---
const unsigned short NODE_ID = 31;
const std::string DEVICE_NAME = "EPOS4";
const std::string PROTOCOL_STACK_NAME = "CANopen";
const std::string INTERFACE_NAME = "CAN_mcp251x 0";
const std::string PORT_NAME = "CAN0";
const int BAUDRATE = 1000000;
// -----------------------------

// --- NEW: Function to save the collected data to a CSV file ---
void SaveDatalogToFile(const std::vector<LogEntry>& datalog) {
    std::cout << "\nINFO: Saving " << datalog.size() << " data points to datalog.csv..." << std::endl;
    std::ofstream outputFile("datalog.csv");
    if (!outputFile.is_open()) {
        std::cerr << "ERROR: Could not open datalog.csv for writing." << std::endl;
        return;
    }

    // Write header
    outputFile << "timestamp_ms,target_position_qc,actual_position_qc,actual_velocity_rpm\n";

    // Write data
    for (const auto& entry : datalog) {
        outputFile << std::fixed << std::setprecision(3) << entry.timestamp_ms << ","
                   << entry.targetPosition << ","
                   << entry.actualPosition << ","
                   << entry.actualVelocity << "\n";
    }

    outputFile.close();
    std::cout << "INFO: Data successfully saved to datalog.csv" << std::endl;
}


int main() {
    unsigned int ulErrorCode = 0;
    void* g_pKeyHandle = nullptr;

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

    // --- Open the existing shared memory ---
    int shm_fd = shm_open(SHM_NAME, O_RDONLY, 0666);
    if (shm_fd == -1) {
        perror("shm_open (logger)");
        std::cerr << "ERROR: Make sure the main motor control program is running first!" << std::endl;
        return 1;
    }
    void* ptr = mmap(0, sizeof(SharedData), PROT_READ, MAP_SHARED, shm_fd, 0);
    if (ptr == MAP_FAILED) { perror("mmap (logger)"); return 1; }
    SharedData* shared_data = static_cast<SharedData*>(ptr);
    std::cout << "INFO: Connected to shared memory." << std::endl;
    // ---------------------------------------

    // --- Data Logging Loop ---
    std::cout << "INFO: Passively logging data. Press 'Enter' to stop and save to file." << std::endl;

    // --- NEW: Create a vector in memory to store the log data ---
    std::vector<LogEntry> datalog;
    datalog.reserve(100000); // Pre-allocate memory for efficiency
    auto trajectoryStartTime = std::chrono::high_resolution_clock::now();
    // ---------------------------------------------------------

    while (true) {
        // Check for keyboard input to stop the program
        fd_set fds;
        struct timeval tv;
        FD_ZERO(&fds);
        FD_SET(STDIN_FILENO, &fds);
        tv.tv_sec = 0;
        tv.tv_usec = 0;
        if (select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv) > 0) {
            break; // Exit loop if user presses a key
        }

        // Read the actual position and velocity
        int position = 0;
        int velocity = 0;
        VCS_GetPositionIs(g_pKeyHandle, NODE_ID, &position, &ulErrorCode);
        VCS_GetVelocityIsAveraged(g_pKeyHandle, NODE_ID, &velocity, &ulErrorCode);

        // --- Read the target position from shared memory ---
        long target_pos = shared_data->targetPosition;
        // -------------------------------------------------------

        // --- NEW: Store data in memory ---
        double timestamp = std::chrono::duration_cast<std::chrono::duration<double>>(std::chrono::high_resolution_clock::now() - trajectoryStartTime).count() * 1000.0;
        datalog.push_back({timestamp, target_pos, position, velocity});
        // ---------------------------------

        // Print to console with '\r' to update the line in place
        std::cout << "\r"
                  << "Target: " << std::setw(8) << target_pos
                  << " | Actual: " << std::setw(8) << position << " qc"
                  << " | Velocity: " << std::setw(5) << velocity << " rpm   "
                  << std::flush;

        usleep(2); // Poll at a high rate
    }

    // --- Cleanup ---
    std::cout << std::endl << "INFO: Stopping logger and closing device." << std::endl;
    munmap(ptr, sizeof(SharedData));
    close(shm_fd);
    VCS_CloseDevice(g_pKeyHandle, &ulErrorCode);

    // --- NEW: Save the collected data to the file ---
    SaveDatalogToFile(datalog);

    return 0;
}
