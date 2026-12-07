%%

clc
clear all

file = 'DegreeTorque_Knee.csv';

T = readtable(file, 'VariableNamingRule','preserve');

t      = T{:,1};   % ستون اول: Time
posRef = T{:,2};   % ستون دوم: angle-rad (یا position reference)
torRef = T{:,3};   % ستون سوم: torque (یا torque reference)

% اگر متن/سلول باشد، عددش کن
t      = str2double(string(t));
posRef = str2double(string(posRef));
torRef = str2double(string(torRef));

% حذف ردیف‌های خراب
ok = isfinite(t) & isfinite(posRef) & isfinite(torRef);
t      = t(ok);
posRef = posRef(ok);
torRef = torRef(ok);

% زمان از صفر شروع شود
t = t - t(1);

% حذف زمان‌های تکراری (خیلی مهم)
[t, ia] = unique(t, 'stable');
posRef  = posRef(ia);
torRef  = torRef(ia);

% دو تایم‌سریز جدا
pos_mat    = timeseries(posRef, t);
torque_mat = timeseries(torRef, t);

% (پیشنهاد بهتر برای سینک کامل)
traj_mat = timeseries([posRef torRef], t);   % Nx2 => [pos, torque]
