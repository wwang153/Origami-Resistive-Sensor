
clear; clc; close all;

cc = distinguishable_colors(20);

%% ==========================================================
% Parameters
% ==========================================================

FILE_NAME = 'Dec10_wheatstone/Dec10_Mocap_Step_2';

% Filtering parameters
MEDIAN_WINDOW = 3;      % Remove isolated spikes
MEAN_WINDOW = 20;       % Smooth remaining noise


%% ==========================================================
% Read CSV
% ==========================================================

T = readtable(FILE_NAME);

valid = ~isnan(T.l1) & ~isnan(T.l2) & ~isnan(T.l3);

T = T(valid,:);

if isempty(T)
    error('No valid robot command data found.');
end

t0 = T.time_sec(1);
T.time_sec = T.time_sec - t0;

time = T.time_sec;

R1 = T.arduino_f1;
R2 = T.arduino_f2;
R3 = T.arduino_f3;
R4 = T.arduino_f4;
R5 = T.arduino_f5;
R6 = T.arduino_f6;

l1 = T.l1;
l2 = T.l2;
l3 = T.l3;

sensor_names = {'R1', 'R2', 'R3', 'R4', 'R5', 'R6'};


%% ==========================================================
% Normalize Sensor Resistance
% ==========================================================

R_raw = [R1, R2, R3, R4, R5, R6];

% Original normalization:
% -(R - R0) / R0

R0 = R_raw(1,:);

if any(~isfinite(R0)) || any(R0 == 0)
    error('Invalid initial resistance values.');
end

R_normalized = abs(R_raw - R0) ./ R0;


%% ==========================================================
% Figure 1: Robot Input vs Time
% ==========================================================

figure; hold on; grid on;

plot(time, l1, ...
    'Color', cc(10,:), ...
    'LineWidth', 1.5, ...
    'LineStyle', '-', ...
    'Marker', 'none');

plot(time, l2, ...
    'Color', cc(11,:), ...
    'LineWidth', 1.5, ...
    'LineStyle', '-', ...
    'Marker', 'none');

plot(time, l3, ...
    'Color', cc(12,:), ...
    'LineWidth', 1.5, ...
    'LineStyle', '-', ...
    'Marker', 'none');

set(gca, 'fontName', 'CMU Serif', 'fontSize', 12);

ylim([70, 180]);

ylabel('Robot Input [mm]');
xlabel('Time [s]');

legend({'l1', 'l2', 'l3'}, ...
    'Location', 'northeast');

box on;


%% ==========================================================
% Figure 2: Raw Sensor Response vs Time
% ==========================================================

figure; hold on; grid on;

yyaxis left

h = gobjects(1,7);

for i = 1:6

    h(i) = plot(time, R_normalized(:,i), ...
        'Color', cc(9+i,:), ...
        'LineWidth', 1.2, ...
        'LineStyle', '-', ...
        'Marker', 'none');

end

xlabel('Time [s]');
ylabel('$\Delta R / R_0$', 'Interpreter', 'latex');

set(gca, 'fontName', 'CMU Serif', 'fontSize', 12);

yyaxis right

h(7) = plot(time, l1, ...
    'Color', cc(6,:), ...
    'LineWidth', 1.2, ...
    'LineStyle', '-', ...
    'Marker', 'none');

ylabel('Robot Input [mm]');

legend(h, ...
    {'R1', 'R2', 'R3', 'R4', 'R5', 'R6', 'Command'}, ...
    'NumColumns', 4, ...
    'Location', 'best');

ax = gca;
ax.YAxis(1).Color = 'k';
ax.YAxis(2).Color = 'k';

title('Raw Sensor Response');

box on;


%% ==========================================================
% Figure 3: Raw Sensor Characterization
% Command vs Normalized Resistance
% ==========================================================

figure; hold on; grid on;

h = gobjects(1,6);

for i = 1:6

    h(i) = plot(l1, R_normalized(:,i), ...
        'Color', cc(9+i,:), ...
        'LineWidth', 1.2, ...
        'LineStyle', '-', ...
        'Marker', 'none');

end

xlabel('Robot Command [mm]');
ylabel('$\Delta R / R_0$', 'Interpreter', 'latex');

set(gca, 'fontName', 'CMU Serif', 'fontSize', 12);

legend(h, sensor_names, ...
    'NumColumns', 3, ...
    'Location', 'best');

title('Raw Sensor Characterization');

box on;


%% ==========================================================
% Sensor Post-Processing
% Moving Median + Moving Average
% ==========================================================

R_filtered = zeros(size(R_normalized));

for i = 1:6

    signal = R_normalized(:,i);

    % Fill missing sensor measurements
    signal = fillmissing(signal, 'linear', ...
        'EndValues', 'nearest');

    if any(~isfinite(signal))
        error('Sensor R%d contains invalid values.', i);
    end

    % Step 1: Remove isolated spikes
    signal_median = movmedian(signal, MEDIAN_WINDOW);

    % Step 2: Smooth remaining noise
    R_filtered(:,i) = movmean(signal_median, MEAN_WINDOW);

end

fprintf('Sensor filtering completed.\n');
fprintf('Median window: %d samples\n', MEDIAN_WINDOW);
fprintf('Mean window: %d samples\n', MEAN_WINDOW);


%% ==========================================================
% Figure 4: Filtered Sensor Response vs Time
% ==========================================================

figure; hold on; grid on;

yyaxis left

h = gobjects(1,7);

for i = 1:6

    h(i) = plot(time, R_filtered(:,i), ...
        'Color', cc(9+i,:), ...
        'LineWidth', 1.2, ...
        'LineStyle', '-', ...
        'Marker', 'none');

end

xlabel('Time [s]');
ylabel('$\Delta R / R_0$', 'Interpreter', 'latex');

set(gca, 'fontName', 'CMU Serif', 'fontSize', 12);

yyaxis right

h(7) = plot(time, l1, ...
    'Color', cc(6,:), ...
    'LineWidth', 1.2, ...
    'LineStyle', '-', ...
    'Marker', 'none');

ylabel('Robot Input [mm]');

legend(h, ...
    {'R1', 'R2', 'R3', 'R4', 'R5', 'R6', 'Command'}, ...
    'NumColumns', 4, ...
    'Location', 'best');

ax = gca;
ax.YAxis(1).Color = 'k';
ax.YAxis(2).Color = 'k';

title('Filtered Sensor Response');

box on;


%% ==========================================================
% Figure 5: Filtered Sensor Characterization
% Command vs Filtered Normalized Resistance
% ==========================================================

figure; hold on; grid on;

h = gobjects(1,6);

for i = 1:6

    h(i) = plot(l1, R_filtered(:,i), ...
        'Color', cc(9+i,:), ...
        'LineWidth', 1.2, ...
        'LineStyle', '-', ...
        'Marker', 'none');

end

xlabel('Robot Command [mm]');
ylabel('$\Delta R / R_0$', 'Interpreter', 'latex');

set(gca, 'fontName', 'CMU Serif', 'fontSize', 12);

legend(h, sensor_names, ...
    'NumColumns', 3, ...
    'Location', 'best');

title('Filtered Sensor Characterization');

box on;
