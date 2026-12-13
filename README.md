# SetupMotor — Knee Joint Test Setup

Real-time hardware-in-the-loop test bench for reproducing knee-joint motion and load in rehabilitation robotics. The bench coordinates three motors with different CAN interfaces and uses a torque sensor to measure the coupled system.

| Component | Role |
| --- | --- |
| Maxon with EPOS4 | Drives the position trajectory through CANopen, with Stateflow logic for synchronization and enable transitions. |
| FUM motor | Applies the load torque and publishes feedback using the laboratory CAN/APPL protocol. |
| SMC RMD | Applies a separate assistive torque command. |
| Torque meter | Measures coupled torque for feedback and calibration. |

## Two implementations of the knee-motion algorithm

- **[Simulink and Stateflow](simulink)** coordinate the three drives, startup sequencing and torque feedback.
- **[ROS 2 on Linux](https://github.com/alisaadatpour2003-cmd/SetupMotor/tree/ros2/knee-trajectory-100hz/ros2-bench)** replays the same knee-motion algorithm on the bench. Each gait sample pairs a Maxon position target with SMC assistance and FUM load torque. [Compare the ROS 2 timing configurations](ros2-bench/README.md#timing-across-versions).

The gait input contains time, angle, angular velocity, torque and angular acceleration. MATLAB removes invalid and duplicate timestamps before constructing synchronized time series. The Simulink model uses a 1 ms fixed step, includes two PID blocks and tracks communication jitter. This step is the model setting and describes its simulated timing.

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
- From the `simulink` folder, run `DataLoad_human_knee` in MATLAB to load the illustrative input. [The bundled CSV](simulink/testsetupData2_1ms.csv) contains a synthetic one-second signal at 1 ms spacing.
- From the repository root, run `addpath('simulink/calibration'); fit_torquemeter()` for an offline example of estimating the torque-sensor scale and offset. The laboratory method sampled stepped torque at 100 Hz and fit a line in MATLAB. The bundled calibration CSV is synthetic.
- From the repository root, run `addpath('simulink'); generate_can_frequency_report('simulink/examples/synthetic_timing.trc', '0080', false)` to calculate frame rate, inter-packet intervals, jitter and CANopen SYNC latency from a synthetic trace.

## Development milestones

| Period | Work on the bench |
| --- | --- |
| July–November 2024 | Brought up ROS 2 Jazzy and SocketCAN on Raspberry Pi, tested bidirectional CAN communication, and supported the bench reassembly and drive cabling. |
| February–May 2025 | Tested a current sensor, established the Raspberry Pi CAN-to-MATLAB/Simulink bridge, and developed FUM drive tools for reference generation, drive-mode selection and feedback logging. The torque-meter signal chain was exercised separately. |
| July–December 2025 | Ran a mechanically coupled SMC–Maxon test at 100 Hz, added request-based and streaming FUM CAN/APPL feedback, and compared synchronous and asynchronous CANopen operation. |
| February–October 2026 | Iterated the Simulink/Stateflow startup and synchronization logic, separated the CAN channels, and tested the three-motor bench with a preliminary assistance controller. The archived models below show changes across revisions. |
| December 2026 | Prototyped the MATLAB/ADS to TwinCAT 3 and PEAK PCAN PCIe communication path. [TwinCAT validation notes](docs/twincat-can-validation.md) summarize the hardware test. |

The milestone dates describe recorded work. The version table below maps the recovered model snapshots to Git refs.

## Hardware snapshot

The October model exposes selectable Maxon CSP, CSV and CST modes and FUM open-loop, torque, speed and position modes. The FUM startup sends PID gains for speed and position. Simulink calls the startup and shutdown scripts automatically when the model runs. Review these scripts against the bench before execution. Startup uses the second PCAN channel for FUM, while shutdown opens the first channel only. The Maxon homing comment names method 35 and the October command holds 37.

| Evidence date | Version |
| --- | --- |
| February–March 2026 | `archive/march-2026-impedance`, impedance and FUM calibration models |
| 8 August 2026 | `archive/model6-2026-08`, Model 6 single-interface snapshot |
| 13–16 September 2026 | `archive/split-channel-2026-09`, split-channel control model and callbacks |
| 15 October 2026 | `bench-2026-10-v3`, selectable motor modes, four-channel trajectory and timing analysis |
| Confirmed 9 December 2026 | [Final v3 model](simulink/FUMCAN_Impedance_control_05_05_21.slx) on `main` and tag `bench-v3-final` |

Dates refer to model metadata, source archives or the final handoff. The final v3 handoff matches the portfolio model after removal of workstation metadata and MATLAB installation paths. This checkout also retains the synthetic trajectory and the offline timing-report option.

## Project context

Test Setup was developed at the Center of Advanced Rehabilitation Engineering and Robotics at Ferdowsi University of Mashhad (CARE FUM). The portfolio presents work from the test bench and preserves the collaborative context of its motor drivers, calibration, and reports. The source models retain their control structure. Workstation-specific model paths and personal metadata were cleared for this import.

[Original December 2025 Simulink development branch](https://github.com/alisaadatpour2003-cmd/SetupMotor/tree/feature/simulink-development). The branch retains its original commits.

## Bench media

### Test Setup

![Knee-joint test rig and drive control cabinet](media/test-rig-and-control-cabinet.png)

### Related EPP servo commissioning

[Watch or download the 35-second EPP commissioning clip](media/h7-servo-commissioning.mp4). It shows the servo moving as the STM32H7 sends point-by-point position setpoints. The clip documents the EPP bench experiment.
