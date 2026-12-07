# Test Setup · Model 6 archive

This CARE FUM bench snapshot comes from the Model 6 archive dated 8 August 2026. It includes the Simulink impedance model and its input, startup, and shutdown scripts. The startup script shows the earlier single-interface PCAN configuration and a Maxon homing value of 35. The later split-channel implementation is on `main`.

The included CSV is a synthetic signal for inspecting the input path on a workstation. Starting the model can invoke CAN hardware callbacks. This archive preserves the model and scripts as source evidence with workspace-specific metadata cleared.

This Git branch was created when the archive was imported. The source date comes from the original archive.
