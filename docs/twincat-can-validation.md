# MATLAB, TwinCAT and PCAN hardware validation

On 6 December 2026, a diagnostic request from MATLAB reached a Maxon EPOS4 through the local ADS router, a TwinCAT 3 real-time TcCOM task and a PEAK PCAN PCI Express FD adapter. This prototype evaluated a communication path for the bench.

~~~mermaid
flowchart LR
    Matlab[MATLAB] <-->|ADS| TwinCAT[TwinCAT 3 TcCOM task]
    TwinCAT <--> PCAN[PEAK PCAN PCIe]
    PCAN <-->|Classical CAN| EPOS4[Maxon EPOS4]
~~~

| Check | Result |
| --- | --- |
| Adapter bring-up | A read-only TwinCAT probe identified the card firmware. This check generated no CAN traffic. |
| Receive prototype | A disconnected-bus run verified the handoff from the Windows kernel driver to TwinCAT. External frame reception was outside that test. |
| End-to-end exchange | MATLAB issued a single CANopen SDO read of statusword object 0x6041:00. The physical EPOS4 replied with 0x0040. The diagnostic issued no motion command. |

The 1 ms value was the configured TcCOM task period. The exchange also traversed the ADS client, the Windows driver and the PCIe card. Repeated timing measurements under representative load would be needed to establish an end-to-end deadline.

The Simulink/Stateflow bench and this diagnostic prototype were evaluated separately. [Back to Test Setup](../README.md)
