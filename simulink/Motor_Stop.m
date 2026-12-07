% =========================================================================
% STOP_MOTORS.M
% Full Hardware Shutdown Sequence for FUM, SMC, and Maxon Motors
% Executed automatically when the Simulink simulation stops.
% =========================================================================

fprintf('\n[STOP_SCRIPT] Simulink stopped. Initializing full hardware shutdown...\n');

try
    % 1. Open a temporary hardware channel to send safe state commands
    ch_stop = canFDChannel("PEAK-System", "PCAN_PCIBUS1");
    ch_stop.configBusSpeed(80, 10, 2, 5, 2, 5, 4, 11, 4);
    ch_stop.start();

    % 2. FUM Motor Shutdown (ID: 0x300, Data = 8 -> Motor_Stop)
    msg_fum_stop = canMessage(hex2dec('300'), false, 1);
    msg_fum_stop.Data = uint8(8);
    transmit(ch_stop, msg_fum_stop);
    fprintf('[STOP_SCRIPT] FUM Motor: Stop command sent.\n');

    % 3. SMC / RMD Motor Shutdown (ID: 0x141, Data = 0x80 -> Motor Off)
    % Note: 0x88 enables it in your init script; 0x80 cleanly disables the inverter stage.
    msg_smc_stop = canMessage(hex2dec('141'), false, 8);
    msg_smc_stop.Data = uint8([hex2dec('80'), 0, 0, 0, 0, 0, 0, 0]);
    transmit(ch_stop, msg_smc_stop);
    fprintf('[STOP_SCRIPT] SMC Motor: Disable command sent.\n');

% =========================================================================
% STOP_MOTORS.M (Corrected Section 4 & 5)
% =========================================================================

    % ---------------------------------------------------------------------
    % 4. Maxon Motor Shutdown (Node 31, RxPDO1 = 543)
    % ---------------------------------------------------------------------
    % SYNC Trigger Frame MUST have DLC = 0
    msg_sync = canMessage(128, false, 0);

    % Step 4a: Disable Operation (CW = 7, Mode = maxonModeVal)
    % Disables inverter bridge, drops motor holding torque immediately
    msg_maxon_disable = canMessage(543, false, 8);
    msg_maxon_disable.Data = uint8([7, 0, 0, 0, 0, 0, maxonModeVal, 0]);
    transmit(ch_stop, msg_maxon_disable);
    transmit(ch_stop, msg_sync); % Triggers execution of CW = 7
    pause(0.02);

    % Step 4b: Shutdown (CW = 6, Mode = maxonModeVal)
    % Transitions drive into 'Ready to Switch On' state
    msg_maxon_stop = canMessage(543, false, 8);
    msg_maxon_stop.Data = uint8([6, 0, 0, 0, 0, 0, maxonModeVal, 0]);
    transmit(ch_stop, msg_maxon_stop);
    transmit(ch_stop, msg_sync); % Triggers execution of CW = 6
    pause(0.02);

    % Step 4c (Optional): Put Node into NMT Pre-Operational
    % If you want to stop PDO processing altogether:
    % Command 0x80 = Enter Pre-Operational, Node = 31
    msg_nmt_preop = canMessage(0, false, 2);
    msg_nmt_preop.Data = uint8([hex2dec('80'), 31]);
    transmit(ch_stop, msg_nmt_preop);

    fprintf('[STOP_SCRIPT] Maxon Motor: Successfully disabled and shutdown.\n');

    % Allow hardware transmit buffers to flush completely onto the bus
    pause(0.05);
    % 5. Clean up the temporary channel safely
    ch_stop.stop();
    clear ch_stop;

    fprintf('[STOP_SCRIPT] All motors successfully disabled. Bus released.\n\n');

catch ME
    warning('[STOP_SCRIPT] Hardware shutdown command failed: %s', ME.message);
    % Clean up channel reference if it was partially initialized
    if exist('ch_stop', 'var')
        clear ch_stop;
    end
end
