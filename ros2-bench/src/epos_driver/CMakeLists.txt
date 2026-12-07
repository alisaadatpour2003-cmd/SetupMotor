#============================================================================
# CMakeLists.txt for a ROS 2 package building standalone executables
# that use the Maxon EPOS4 C-library.
#============================================================================
cmake_minimum_required(VERSION 3.10)
project(epos_driver CXX) # Project name should match the package name

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- Find ROS 2 build system ---
find_package(ament_cmake REQUIRED)

# --- Path to your EPOS Library ---
set(EPOS_LIB_PATH "${CMAKE_CURRENT_SOURCE_DIR}/Epos_Library" CACHE PATH "Path to the EPOS library folder")
message(STATUS "Using EPOS Library Path: ${EPOS_LIB_PATH}")

# --- Find required system libraries ---
find_package(Threads REQUIRED)
find_library(EPOS_LIBRARY EposCmd HINTS "${EPOS_LIB_PATH}/lib")
find_library(RT_LIBRARY rt)

if(NOT EPOS_LIBRARY)
    message(FATAL_ERROR "EposCmd library not found! Check EPOS_LIB_PATH: ${EPOS_LIB_PATH}")
endif()

# --- Set up include directories ---
include_directories(
    "include"
    ${EPOS_LIB_PATH}/include
)

# ===================================================================
# Target 1: The main motor control program
# ===================================================================
add_executable(motor_node src/HelloEposCmd.cpp)

# Link the external EPOS, real-time, and pthreads libraries
target_link_libraries(motor_node
    ${EPOS_LIBRARY}
    ${RT_LIBRARY}
    Threads::Threads
)

# ===================================================================
# Target 2: The data gathering utility
# ===================================================================
add_executable(data_gathering src/data_gathering.cpp)

# Link the external EPOS, real-time, and pthreads libraries
target_link_libraries(data_gathering
    ${EPOS_LIBRARY}
    ${RT_LIBRARY}
    Threads::Threads
)

# ===================================================================
# INSTALL RULES: This is crucial for ROS 2
# It tells colcon where to put the executables so `ros2 run` can find them.
# ===================================================================
install(TARGETS
    motor_node
    data_gathering
    DESTINATION lib/${PROJECT_NAME}
)

# Final command required for all ament_cmake packages
ament_package()
