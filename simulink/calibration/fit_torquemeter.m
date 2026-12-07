function result = fit_torquemeter(dataPath)
% Fit torque = slope * voltage + bias using a two-column calibration CSV.
arguments
    dataPath (1,1) string = string(fullfile(fileparts(mfilename('fullpath')), ...
        'synthetic_torquemeter.csv'))
end

samples = readtable(dataPath);
voltage = samples.voltage_v;
torque = samples.torque_nm;
valid = isfinite(voltage) & isfinite(torque);
voltage = voltage(valid);
torque = torque(valid);
if numel(voltage) < 2 || numel(unique(voltage)) < 2
    error('TestSetup:InsufficientCalibrationData', ...
        'At least two finite measurements at distinct voltages are required.');
end

coefficients = polyfit(voltage, torque, 1);
residual = torque - polyval(coefficients, voltage);
result = struct('slopeNmPerVolt', coefficients(1), ...
    'biasNm', coefficients(2), 'rmseNm', sqrt(mean(residual.^2)));
end
