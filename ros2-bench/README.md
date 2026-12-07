# ROS 2 bench prototypes

The Linux bench workspace brings together SocketCAN FUM and SMC nodes, a T-Motor adapter, CAN feedback, Maxon EPOS experiments, and Python nodes for replaying a torque trajectory and writing feedback to CSV. The ROS message definitions live in `src/tutorial_interfaces`. This is the bench development workspace from August 2025.

Build prerequisites include Linux, ROS 2 with ament/colcon, the Maxon EPOS Command Library SDK for the matching platform, and the Linux CAN interfaces used by the bench. Set `EPOS_LIB_PATH` to the unpacked SDK when configuring the packages. Provide a locally reviewed reference CSV for the trajectory examples. The vendor SDK, raw captures and built binaries are acquired separately.

The source is provided as an engineering reference. It retains hardware initialization and control behavior and requires the documented bench to run.
