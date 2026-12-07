%%

clc
clear all

file = 'testsetupData2_1ms.csv';

T = readtable(file, 'VariableNamingRule','preserve');

t      = T{:,1};
posRef = T{:,3};
velocityRef = T{:,4};
torRef = T{:,5};
ACC_Ref = T{:,6};
% اگر متن/سلول باشد، عددش کن
t      = str2double(string(t));
posRef = str2double(string(posRef));
velocityRef = str2double(string(velocityRef));
torRef = str2double(string(torRef));
ACC_Ref = str2double(string(ACC_Ref));
% حذف ردیف‌های خراب
ok = isfinite(t) & isfinite(posRef) & isfinite(torRef);
t      = t(ok);
posRef = posRef(ok);
torRef = torRef(ok);
velocityRef=velocityRef(ok)
ACC_Ref=ACC_Ref(ok)
% زمان از صفر شروع شود
t = t - t(1);

% حذف زمان‌های تکراری (خیلی مهم)
[t, ia] = unique(t, 'stable');
posRef  = posRef(ia);
torRef  = torRef(ia);
velocityRef=velocityRef(ia)
ACC_Ref=ACC_Ref(ia)
% دو تایم‌سریز جدا
pos_mat    = timeseries(posRef, t);
torque_mat = timeseries(torRef, t);
velocity_mat= timeseries(velocityRef, t);
ACC_mat= timeseries(ACC_Ref, t);
% (پیشنهاد بهتر برای سینک کامل)
traj_mat = timeseries([posRef torRef velocityRef ACC_Ref], t);   % Columns: position, torque, velocity, acceleration
