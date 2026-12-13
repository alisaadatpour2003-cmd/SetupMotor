# Architecture and research workflow

## What the rig reproduces

A rehabilitation lab can compare the same knee movement under different loads. The Maxon drive tracks a reference angle. The FUM motor supplies the load and the SMC motor supplies assistive torque. A torque meter observes their combined effect. The reference, commanded assistance and measured shaft torque are distinct signals.

## Simulink data path

1. [DataLoad_human_knee.m](../simulink/DataLoad_human_knee.m) reads time in seconds, angle in radians, angular velocity, torque in N·m and angular acceleration. It filters invalid time, position and torque rows, shifts the origin and retains the first sample at each timestamp.
2. The combined time series orders its channels as position, torque, velocity and acceleration. The model uses a 1 ms fixed step. Stateflow handles drive state transitions and synchronization. The control model includes two PID blocks.
3. [Initialization](../simulink/Motor_initialize.m) opens two PCAN channels. [Shutdown](../simulink/Motor_Stop.m) opens one. See [the channel review](https://github.com/alisaadatpour2003-cmd/SetupMotor/issues/1) before considering hardware use.
4. The [calibration function](../simulink/calibration/fit_torquemeter.m) fits torque = slope × voltage + bias by least squares. Residual RMS is expressed in N·m. The example coefficients apply only to the fixture.

## ROS 2 data path

The Python publisher reads three columns in order (angle in radians, SMC torque target, FUM torque target). It sends one Mcmd per sample. Three C++ nodes consume the same message. The EPOS4 node converts the angle to encoder counts. The two torque nodes use SocketCAN. The recorder timestamps feedback on receipt. Sharing a command message does not establish simultaneous device sampling.

The [100 Hz workspace](https://github.com/alisaadatpour2003-cmd/ros2-knee-test-bench) pairs a 10 ms publisher with a 10 ms interpolation period. The [archived version](../ros2-bench/README.md) has different timing. The six-column Simulink CSV cannot be passed directly to the ROS publisher. Torque allocation and units need explicit mapping.

## Comparing experiments

Keep raw data local. For each experiment, record the commit, interface map, gear ratio, sensor calibration, reference sample interval and clock source. Compare commanded and measured position on a common time base. Report timing distributions separately from angle and torque error. A model step or nominal transmission rate alone cannot establish deadline compliance.

## Reproducing the offline checks

Python 3.12 and Git are sufficient. From the repository root, run `python offline/analyze.py`. Use `--root PATH` for a directory mirroring the three fixture paths under `simulink/`. The analyzer rejects nonfinite measurements and nonincreasing gait times so data problems remain visible during review.

| Input | Expected result |
| --- | --- |
| [Gait](../simulink/testsetupData2_1ms.csv) | 1,001 samples including both endpoints, 1 s duration, ±0.18 rad |
| [Calibration](../simulink/calibration/synthetic_torquemeter.csv) | 10.51786 N·m/V, −26.29464 N·m bias, 0.14124 N·m RMS residual |
| [Trace](../simulink/examples/synthetic_timing.trc) | 25 transmitted SYNC frames, 24 intervals, 1,000 Hz |

The trace parser supports the bundled whitespace-delimited format only. It reads frame number, milliseconds, DT, hexadecimal ID, direction, payload length and bytes. It selects transmitted ID 0x80 frames and reports the largest absolute departure from the mean interval. All three examples are synthetic. No actuator, hardware driver or MATLAB runtime is used.
