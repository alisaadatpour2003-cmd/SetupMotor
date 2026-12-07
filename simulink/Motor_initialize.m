 ch1 = canFDChannel("PEAK-System", "PCAN_PCIBUS1");
 ch1.configBusSpeed(80, 10, 2, 5, 2, 5, 4, 11, 4);
 ch1.start();


 ch2 = canFDChannel("PEAK-System", "PCAN_PCIBUS2");
 ch2.configBusSpeed(80, 10, 2, 5, 2, 5, 4, 11, 4);
 ch2.start();


% --- Define Trigger Packet (For Maxon Motor) ---
%ID: 128, Data: [1, 0, 0, 0, 0, 0, 0, 0]
msg_trigger = canMessage(128, false, 8);

msg_trigger.Data = uint8([1, 0, 0, 0, 0, 0, 0, 0]);

% ==========================================
% Fum Motor
% ==========================================

%Motor_Stop
msg_fum_Motor_Stop = canMessage(hex2dec('300'), false, 1);
msg_fum_Motor_Stop.Data = uint8(8);
transmit(ch2, msg_fum_Motor_Stop);
pause(0.1);

%Motor_Stop_feedback
msg_fum_Motor_Stop_feedback = canMessage(hex2dec('300'), false, 1);
msg_fum_Motor_Stop_feedback.Data = uint8(6);
transmit(ch2, msg_fum_Motor_Stop_feedback);
pause(0.1);

%Clear_Fault
msg_fum_Clear_Fault = canMessage(hex2dec('300'), false, 1);
msg_fum_Clear_Fault.Data = uint8(1);
transmit(ch2, msg_fum_Clear_Fault);
pause(0.1);

% Mode_Select open_loop:0 Torque_Mode:1 speed_Mode:2 position_Mode:3
msg_fum_Mode_Select = canMessage(hex2dec('345'), false, 1);
msg_fum_Mode_Select.Data = uint8(1);
transmit(ch2, msg_fum_Mode_Select);
pause(0.1);

% Setpoint
msg_fum_Setpoint = canMessage(hex2dec('340'), false, 4);
msg_fum_Setpoint.Data = typecast(single(1.5), 'uint8');
transmit(ch2, msg_fum_Setpoint);
pause(0.1);

% Setpoint_Rate
msg_fum_Setpoint_Rate = canMessage(hex2dec('346'), false, 4);
msg_fum_Setpoint_Rate.Data = typecast(single(0), 'uint8');
transmit(ch2, msg_fum_Setpoint_Rate);
pause(0.1);

% %KP
% msg_fum_KP = canMessage(hex2dec('341'), false, 4);
% msg_fum_KP.Data = typecast(single(0.0170), 'uint8');
% transmit(ch2, msg_fum_KP);
% pause(0.1);
%
% % KI
% msg_fum_KI = canMessage(hex2dec('342'), false, 4);
% msg_fum_KI.Data = typecast(single(0.2543), 'uint8');
% transmit(ch2, msg_fum_KI);
% pause(0.1);
%
% % KD
% msg_fum_KD = canMessage(hex2dec('343'), false, 4);
% msg_fum_KD.Data = typecast(single(0.0003), 'uint8');
% transmit(ch2, msg_fum_KD);
% pause(0.1);
%
% % KF
% msg_fum_KF = canMessage(hex2dec('344'), false, 4);
% msg_fum_KF.Data = typecast(single(0.5), 'uint8');
% transmit(ch, msg_fum_KF);
% pause(0.1);

%Fum_Start_Command
msg_fum_start_command = canMessage(hex2dec('300'), false, 1);
msg_fum_start_command.Data = uint8(7);
transmit(ch2, msg_fum_start_command);
pause(0.1);

%feedback select
msg1 = canMessage(hex2dec('304'), false, 4);
msg1.Data = uint8([1, 3, 23, 2]);
transmit(ch2, msg1);
pause(0.1);
%%%% arame mige bayad 4 bashe
%Start_Stream
msg2 = canMessage(hex2dec('300'), false, 1);
msg2.Data = uint8(5);
transmit(ch2, msg2);
pause(0.1);


% % ==========================================
% % SMC/RMD Motor (ID: 0x141 / 321) Initialization
% % ==========================================
smc_motor_id = hex2dec('141'); % 321

% 1. Enable Motor (0x88)
msg_smc_enable = canMessage(smc_motor_id, false, 8);
msg_smc_enable.Data = uint8([hex2dec('88'), 0, 0, 0, 0, 0, 0, 0]);
transmit(ch1, msg_smc_enable);
disp('SMC Motor Enabled...');
pause(0.1);

% 2. Zero Position Command (0x95)
msg_smc_zero = canMessage(smc_motor_id, false, 8);
msg_smc_zero.Data = uint8([hex2dec('95'), 0, 0, 0, 0, 0, 0, 0]);
transmit(ch1, msg_smc_zero);
disp('SMC Motor Zero Positioned...');
pause(0.1);

disp('Ready for Simulink!');


% ==========================================
% Maxon Homing (Method 35) & Switch to CSP Mode
% ==========================================

% 1. Start Node (NMT)
msg_start_node = canMessage(0, false, 8);
msg_start_node.Data = uint8([1, 0, 0, 0, 0, 0, 0, 0]);
transmit(ch1, msg_start_node);
transmit(ch1, msg_trigger);
pause(0.1);

% 2. Set Homing Method to 35 via SDO (Object 0x6098, Node 31 -> ID = 0x61F = 1567)
% Command 0x2F (1-byte write), Index 0x6098, Subindex 0x00, Data = 35
msg_set_homing = canMessage(1567, false, 8);
msg_set_homing.Data = uint8([0x2F, 0x98, 0x60, 0x00, 37, 0, 0, 0]);
transmit(ch1, msg_set_homing);
pause(0.1);

% 3. Fault Reset (CW=128, Mode = 6)
msg_init_reset = canMessage(543, false, 8);
msg_init_reset.Data = uint8([128, 0, 0, 0, 0, 0, 6, 0]);
transmit(ch1, msg_init_reset);
transmit(ch1, msg_trigger);
pause(0.1);

% 4. Shutdown (CW=6, Mode = 6)
msg_send_shutdown = canMessage(543, false, 8);
msg_send_shutdown.Data = uint8([6, 0, 0, 0, 0, 0, 6, 0]);
transmit(ch1, msg_send_shutdown);
transmit(ch1, msg_trigger);
pause(0.1);

% 5. Switch On (CW=7, Mode = 6)
msg_switch_on = canMessage(543, false, 8);
msg_switch_on.Data = uint8([7, 0, 0, 0, 0, 0, 6, 0]);
transmit(ch1, msg_switch_on);
transmit(ch1, msg_trigger);
pause(0.1);

% 6. Enable Operation (CW=15, Mode = 6)
% برای استارت شدن Homing، درایو حتما باید در مد 6 اینیبل شود
msg_enable = canMessage(543, false, 8);
msg_enable.Data = uint8([15, 0, 0, 0, 0, 0, 6, 0]);
transmit(ch1, msg_enable);
transmit(ch1, msg_trigger);
pause(0.1);

% 7. Start Homing (CW=31, Mode = 6)
msg_start_homing = canMessage(543, false, 8);
msg_start_homing.Data = uint8([31, 0, 0, 0, 0, 0, 6, 0]);
transmit(ch1, msg_start_homing);
transmit(ch1, msg_trigger);
pause(0.1); % زمان لازم برای ثبت شدن موقعیت صفر

% 8. Switch to CSP (CW=7, Mode = 8)
% **نکته کلیدی رفع مشکل:** گرفتن Enable و بازگشت به Switch On همزمان با تغییر مد به 8
msg_switch_csp = canMessage(543, false, 8);
msg_switch_csp.Data = uint8([7, 0, 0, 0, 0, 0, 8, 0]);
transmit(ch1, msg_switch_csp);
transmit(ch1, msg_trigger);
pause(0.1);

disp('Maxon Homing (Method 35) Completed.');
disp('Drive is in CSP Mode (Mode 8) and ready. Simulink should now send CW=15 and Target Position...');

% Cleanup-
 ch1.stop();
 clear ch1;

 ch2.stop();
 clear ch2;
