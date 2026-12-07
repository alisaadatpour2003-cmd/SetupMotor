cmake_minimum_required(VERSION 3.5)
project(my_cpp_py_pkg)

# C++ standard
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# Compiler warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(tutorial_interfaces REQUIRED)
find_package(Threads REQUIRED)

# EPOS configuration
set(EPOS_LIB_PATH "${CMAKE_SOURCE_DIR}/Epos_Library" CACHE PATH "Unpacked Maxon EPOS vendor SDK")
message(STATUS "Using EPOS Library Path: ${EPOS_LIB_PATH}")

include_directories(
  include
  ${EPOS_LIB_PATH}/include
)

find_library(EPOS_LIBRARY EposCmd HINTS "${EPOS_LIB_PATH}/lib")
find_library(RT_LIBRARY rt)

if(NOT EPOS_LIBRARY)
  message(FATAL_ERROR "EposCmd library not found in ${EPOS_LIB_PATH}/lib")
endif()
if(NOT RT_LIBRARY)
  message(FATAL_ERROR "Real-time library (rt) not found.")
endif()

# ================================
# CPP Executables
# ================================

add_executable(FUMmotor_executable src/FUMmotor_node.cpp)
ament_target_dependencies(FUMmotor_executable rclcpp tutorial_interfaces)

add_executable(Tmotor_executable src/motor_node.cpp)
ament_target_dependencies(Tmotor_executable rclcpp tutorial_interfaces)

add_executable(SMCmotor_executable src/SMCmotor_node.cpp)
ament_target_dependencies(SMCmotor_executable rclcpp tutorial_interfaces)

add_executable(canread_executable src/CANread_node.cpp)
target_link_libraries(canread_executable
  ${EPOS_LIBRARY}
  ${RT_LIBRARY}
  Threads::Threads
)
ament_target_dependencies(canread_executable rclcpp tutorial_interfaces)

add_executable(motor_control_node src/HelloEposCmd.cpp)
target_link_libraries(motor_control_node
  ${EPOS_LIBRARY}
  ${RT_LIBRARY}
  Threads::Threads
)
ament_target_dependencies(motor_control_node rclcpp tutorial_interfaces)

add_executable(data_gathering_node src/data_gathering.cpp)
target_link_libraries(data_gathering_node
  ${EPOS_LIBRARY}
  ${RT_LIBRARY}
  Threads::Threads
)
ament_target_dependencies(data_gathering_node rclcpp tutorial_interfaces)

# ================================
# Install targets
# ================================



install(TARGETS
  FUMmotor_executable
  SMCmotor_executable
  Tmotor_executable
  canread_executable
  motor_control_node
  data_gathering_node
  DESTINATION lib/${PROJECT_NAME}
)

# Python package and scripts
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/TorqGen_node.py
  scripts/DataGather_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
