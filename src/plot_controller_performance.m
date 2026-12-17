%% Ball-and-Beam Controller Performance: Error vs. Time Plot
% Visualises logged Arduino serial CSV data (Time [s], Position Error [cm])
% for a single experimental step-response trial.

clear; clc;

%% Configuration
csvFile    = 'sample_fuzzy_trial.csv';  % Input CSV with columns: Time, Error
smoothWin  = 15;                        % Moving-average smoothing window (samples)
seriesName = '7x7 Takagi-Sugeno FLC Error';

%% Load, Sort, and Smooth Telemetry
data   = readmatrix(csvFile);
time_s = data(:, 1);
err_cm = data(:, 2);

[time_s, sortIdx] = sort(time_s);
err_cm = err_cm(sortIdx);
err_cm = smoothdata(err_cm, 'movmean', smoothWin);

% Align start of trial to t = 0 s
time_s = time_s - time_s(1);

%% Plot Step-Response Error Trajectory
figure('Name', 'Ball-and-Beam Controller Error Analysis', 'Color', 'w');
hold on; grid on;

yline(0, 'r--', 'Setpoint (0 cm Error)', 'LineWidth', 1.5, ...
    'LabelHorizontalAlignment', 'left');
plot(time_s, err_cm, 'b-', 'LineWidth', 2, 'DisplayName', seriesName);

title('Ball-and-Beam Controller: Position Error Over Time', ...
    'FontSize', 14, 'FontWeight', 'bold');
xlabel('Time (s)', 'FontSize', 12);
ylabel('Position Error (cm)', 'FontSize', 12);
ylim([-15 15]);
xlim([0 max(time_s)]);
legend('Location', 'northeast', 'FontSize', 11);
hold off;
