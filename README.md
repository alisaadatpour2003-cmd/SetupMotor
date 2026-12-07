# Test Setup

Real-time hardware-in-the-loop test bench for reproducing knee-joint motion and load in rehabilitation robotics. The bench coordinates three motors with different CAN interfaces and uses a torque sensor to measure the coupled system.

| Component | Role |
| --- | --- |
| Maxon with EPOS4 | Drives the position trajectory through CANopen, with Stateflow logic for synchronization and enable transitions. |
| FUM motor | Applies the load torque and publishes feedback using the laboratory CAN/APPL protocol. |
| SMC RMD | Applies a separate assistive torque command. |
| Torque meter | Measures coupled torque for feedback and calibration. |

The gait input contains time, angle, and torque. MATLAB removes invalid and duplicate timestamps before constructing synchronized time series. The Simulink model uses a 1 ms fixed step, includes two PID blocks and tracks communication jitter. This step is the model setting and describes its simulated timing.

~~~mermaid
flowchart LR
    Ref["Position and torque reference"] --> Control["Simulink and Stateflow"]
    Control --> Maxon["Maxon EPOS4 motion"]
    Control --> FUM["FUM load"]
    Control --> SMC["SMC assistance"]
    Maxon --> Bench["Coupled motor bench"]
    FUM --> Bench
    SMC --> Bench
    Bench --> Torque["Torque meter"]
    Torque --> Control
~~~

## Explore from a workstation

- Open [the R2025b model](simulink/FUMCAN_Impedance_control_05_05_21.slx) in Simulink to inspect its subsystems. Its hardware integration uses Stateflow, Vehicle Network Toolbox, Simulink Desktop Real-Time and a supported PEAK PCAN configuration.
- From the `simulink` folder, run `DataLoad_human_knee` in MATLAB to load the illustrative input. [The bundled CSV](simulink/DegreeTorque_Knee.csv) contains a synthetic one-second signal.
- From the repository root, run `addpath('simulink/calibration'); fit_torquemeter()` for an offline example of estimating the torque-sensor scale and offset. The laboratory method sampled stepped torque at 100 Hz and fit a line in MATLAB. The public calibration CSV is synthetic.
- [The ROS 2 bench prototypes](ros2-bench/README.md) capture a separate Linux/SocketCAN approach to motor drivers and data collection.

## Hardware snapshot

The September scripts select FUM torque mode and Maxon cyclic synchronous position mode. Simulink calls the startup and shutdown scripts automatically when the model runs. The archived scripts require bench-specific verification before execution. The September startup uses the second PCAN channel for FUM, while its shutdown opens the first channel only. The Maxon homing comment names method 35 and the September command holds 37. The later laboratory write-up describes configurable motor modes beyond those in this supplied snapshot.

| Evidence date | Version |
| --- | --- |
| February–March 2026 | `archive/march-2026-impedance`, impedance and FUM calibration models |
| 8 August 2026 | `archive/model6-2026-08`, Model 6 single-interface snapshot |
| 13–16 September 2026 | `main`, split-channel control model and callbacks |

Dates refer to model metadata or the source archive. Git commit timestamps reflect this portfolio import.

## Project context

Test Setup was developed at the Center of Advanced Rehabilitation Engineering and Robotics at Ferdowsi University of Mashhad (CARE FUM). The portfolio presents work from the test bench and preserves the collaborative context of its motor drivers, calibration, and reports. The source models retain their control structure. Workstation-specific model paths and personal metadata were cleared for this import.
