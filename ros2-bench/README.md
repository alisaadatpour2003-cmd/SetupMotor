# ROS 2 | Knee motion and load replay

This is the ROS 2 implementation of the knee-motion algorithm used in the [Simulink model](../simulink) on the [SetupMotor test bench](../README.md). Each point in a gait cycle specifies a knee angle, an assistive torque and a load torque. The three drives share a mechanical shaft, so the bench can reproduce movement under load.

## From a gait sample to the drives

The [Python publisher](src/my_cpp_py_pkg/scripts/TorqGen_node.py) reads `DegreeTorque_Knee.csv` in order. Each timer tick publishes one [Mcmd](src/tutorial_interfaces/msg/Mcmd.msg) message on `topic`. Three C++ nodes consume different fields of that message.

| CSV column | Message field | Drive action |
| --- | --- | --- |
| 1 · Knee angle (rad) | `maxonposition` | [Maxon EPOS4](src/my_cpp_py_pkg/src/HelloEposCmd.cpp) converts radians to encoder counts using the gear ratio and writes the CSP target position. |
| 2 · Assistance | `smctorque` | [SMC](src/my_cpp_py_pkg/src/SMCmotor_node.cpp) sends the assistive torque command over SocketCAN. |
| 3 · Load | `fumtorque` | [FUM](src/my_cpp_py_pkg/src/FUMmotor_node.cpp) commands the opposing load through the lab CAN protocol. |

The [feedback node](src/my_cpp_py_pkg/src/CANread_node.cpp) assembles the latest drive readings into [CANrespond](src/tutorial_interfaces/msg/CANrespond.msg) on `CANdata`. The [Python recorder](src/my_cpp_py_pkg/scripts/DataGather_node.py) logs callback times, motion, torque and the FUM analog channel to CSV. These timestamps describe reception at the recorder. The drives can sample at different times.

## Timing across versions

| Source | Trajectory publisher | EPOS4 interpolation period |
| --- | --- | --- |
| [100 Hz workspace](https://github.com/alisaadatpour2003-cmd/SetupMotor/tree/ros2/knee-trajectory-100hz/ros2-bench) | 10 ms per point | 10 ms |
| [Earlier ROS 2 workspace](https://github.com/alisaadatpour2003-cmd/SetupMotor/tree/main/ros2-bench) | 1 ms per point | 4 ms |

These are configured periods. The feedback node has its own 1 ms timer and publishes conditionally. The Simulink model uses a separate 1 ms fixed step. Replaying a fixed sequence of rows at a different interval changes its duration.

## Hardware context

The workspace uses Linux, ROS 2, ament/colcon, SocketCAN and the Maxon EPOS Command Library SDK. Set `EPOS_LIB_PATH` to the unpacked SDK. The vendor SDK, raw gait data, logs and build products are excluded.

This is bench reference code. Startup can enable drives and reset position. At the end of the CSV the publisher cancels its timer without transmitting a final zero command. Review drive shutdown, scaling and travel limits before connecting hardware.
