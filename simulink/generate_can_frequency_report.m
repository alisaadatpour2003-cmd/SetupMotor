function report = generate_can_frequency_report(filename, sync_id, show_plots)
    % filename : مسیر فایل .trc
    % sync_id  : شناسه هگز پیام SYNC مرجع (پیش‌فرض '0080' طبق CANopen)
    %
    % خروجی: جدولی با آماره‌های فرکانس/IPI/جیتر و تاخیر نسبت به SYNC
    %         برای هر CAN ID یافت‌شده در فایل، به‌صورت مجزا

    % show_plots defaults to true. Use false for a table-only report.
    if nargin < 3 || isempty(show_plots)
        show_plots = true;
    end
    if nargin < 2 || isempty(sync_id)
        sync_id = '0080';
    end
    if nargin < 1 || isempty(filename)
        [file, path] = uigetfile('*.trc', 'Select PCAN TRC File');
        if isequal(file, 0)
            disp('فایلی انتخاب نشد.');
            report = table();
            return;
        end
        filename = fullfile(path, file);
    end

    [t_all, id_all] = parse_trc(filename);
    if isempty(t_all)
        warning('هیچ داده معتبری در فایل یافت نشد.');
        report = table();
        return;
    end

    uids = unique(id_all);
    uids = uids(:);   % اطمینان از ستونی بودن، مستقل از شکل خروجی unique
    n = numel(uids);

    t_sync = sort(t_all(id_all == sync_id));

    ID              = uids;
    Count           = zeros(n,1);
    Duration_s      = zeros(n,1);
    MeanFreq_Hz     = zeros(n,1);
    IPI_Mean_ms     = zeros(n,1);
    IPI_Max_ms      = zeros(n,1);
    Jitter_Mean_ms  = zeros(n,1);
    Jitter_Max_ms   = zeros(n,1);
    Jitter_RMS_ms   = zeros(n,1);
    SyncLat_Mean_ms = nan(n,1);
    SyncLat_Std_ms  = nan(n,1);

    for k = 1:n
        t_k = sort(t_all(id_all == uids(k)));
        Count(k) = numel(t_k);

        if numel(t_k) >= 2
            Duration_s(k)  = t_k(end) - t_k(1);
            MeanFreq_Hz(k) = (Count(k) - 1) / Duration_s(k);

            ipi = diff(t_k);
            IPI_Mean_ms(k) = mean(ipi) * 1000;
            IPI_Max_ms(k)  = max(ipi)  * 1000;

            if numel(ipi) >= 2
                jit = abs(diff(ipi));
                Jitter_Mean_ms(k) = mean(jit) * 1000;
                Jitter_Max_ms(k)  = max(jit)  * 1000;
                Jitter_RMS_ms(k)  = sqrt(mean(jit.^2)) * 1000;
            end
        end

        % تاخیر نسبت به نزدیک‌ترین SYNC قبلی (Sync-to-PDO Latency)
        if uids(k) ~= sync_id && ~isempty(t_sync) && ~isempty(t_k) && numel(t_sync) >= 2
            prev_sync = interp1(t_sync, t_sync, t_k, 'previous');
            lat = t_k - prev_sync;
            lat = lat(~isnan(lat));
            if ~isempty(lat)
                SyncLat_Mean_ms(k) = mean(lat) * 1000;
                SyncLat_Std_ms(k)  = std(lat)  * 1000;
            end
        end
    end

    report = table(ID, Count, Duration_s, MeanFreq_Hz, IPI_Mean_ms, IPI_Max_ms, ...
        Jitter_Mean_ms, Jitter_Max_ms, Jitter_RMS_ms, SyncLat_Mean_ms, SyncLat_Std_ms);

    disp(report);

    % --- بخش جدید: نمودار فرکانس هر سه موتور در طول زمان شبیه‌سازی ---
    if show_plots
        plot_motor_frequency(t_all, id_all);
    end
end

% --- نگاشت CAN ID به موتور، طبق جدول پروتکل پروژه (SMC/MAXON/FUM) ---
function motor_map = get_motor_id_map()
    % SMC:   CAN ID = 0x140 + Motor_ID  (Motor_ID فعلی = 1) => 0x141
    %        فرمان و فیدبک روی همین یک ID مشترک هستند
    % MAXON: فیدبک (TxPDO) = 0x19F (Position+Velocity), 0x29F (Torque avg)
    %        فرمان (RxPDO)  = 0x21F (CSP), 0x31F (CSV), 0x41F (CST)
    % FUM:   فرمان = 0x300 (Control), 0x340 (Setpoint), 0x341-0x345 (KP/KI/KD/KF/Mode)
    %        (این IDها فقط سمت فرمان‌اند؛ ID فیدبک FUM در این جدول مشخص نشده)
    motor_map = struct( ...
        'SMC',   ["0141"], ...
        'MAXON', ["019F","029F","021F","031F","041F"], ...
        'FUM',   ["0300","0340","0341","0342","0343","0344","0345"] ...
    );
end

% --- رسم فرکانس هر موتور در طول زمان شبیه‌سازی (نرم/غیرپالسی) ---
function plot_motor_frequency(t_all, id_all, ideal_freq)
    if nargin < 3 || isempty(ideal_freq)
        ideal_freq = 1000;   % Hz — بر اساس گام شبیه‌سازی 0.001s / SYNC
    end

    motor_map = get_motor_id_map();
    motors = fieldnames(motor_map);

    ideal_period = 1 / ideal_freq;
    dt_grid  = ideal_period * 5;    % رزولوشن شبکه زمانی نمودار
    win_size = ideal_period * 50;   % پنجره میانگین‌گیری (نرم، غیرپالسی)
    half_win = win_size / 2;

    t_min = min(t_all);
    t_max = max(t_all);
    t_grid = (t_min:dt_grid:t_max)';

    figure('Color', 'w', 'Position', [100, 100, 1050, 600]);
    hold on; box on; grid on;
    colors = {[0 0.45 0.74], [0.85 0.33 0.10], [0.47 0.67 0.19]};

    any_plotted = false;
    for m = 1:numel(motors)
        name = motors{m};
        ids  = motor_map.(name);
        mask = ismember(id_all, ids);
        t_m  = sort(t_all(mask));

        if isempty(t_m)
            warning('موتور %s در این فایل لاگ یافت نشد (احتمالاً روی کانال دیگر CAN ثبت شده است).', name);
            continue;
        end

        freq = zeros(size(t_grid));
        for i = 1:numel(t_grid)
            tc = t_grid(i);
            freq(i) = sum(t_m >= (tc - half_win) & t_m < (tc + half_win)) / win_size;
        end

        plot(t_grid, freq, '-', 'LineWidth', 1.7, ...
            'Color', colors{mod(m-1,3)+1}, 'DisplayName', name);
        any_plotted = true;
    end

    if any_plotted
        yline(ideal_freq, 'k--', 'LineWidth', 1.1, ...
            'DisplayName', sprintf('Ideal (%g Hz)', ideal_freq));
    else
        warning('هیچ‌کدام از سه موتور در این فایل یافت نشدند؛ نموداری رسم نشد.');
        close(gcf);
        return;
    end

    xlabel('Time (s)', 'FontSize', 12, 'FontWeight', 'bold');
    ylabel('Frequency (Hz)', 'FontSize', 12, 'FontWeight', 'bold');
    title('Per-Motor Message Frequency Over Simulation Time', ...
        'FontSize', 13, 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 11);
    xlim([t_min, t_max]);
end

% --- تابع کمکی: خواندن فایل trc و استخراج زمان/شناسه پیام‌های DT ---
function [t_all, id_all] = parse_trc(filename)
    fid = fopen(filename, 'r');
    if fid == -1
        error('امکان باز کردن فایل وجود ندارد.');
    end

    t_all  = zeros(0,1);
    id_all = strings(0,1);

    while ~feof(fid)
        line = strtrim(fgetl(fid));
        if isempty(line) || startsWith(line, ';') || startsWith(line, '-')
            continue;
        end
        tokens = strsplit(line);
        % فرمت: [MsgNum, TimeOffset(ms), Type, ID, Rx/Tx, DLC, Data...]
        if length(tokens) >= 6 && strcmp(tokens{3}, 'DT')
            t_ms = str2double(tokens{2});
            if ~isnan(t_ms)
                % ایندکس (end+1,1) صریح => همیشه بردار ستونی رشد می‌کند
                t_all(end+1,1)  = t_ms / 1000;      %#ok<AGROW>
                id_all(end+1,1) = string(tokens{4}); %#ok<AGROW>
            end
        end
    end
    fclose(fid);
end
