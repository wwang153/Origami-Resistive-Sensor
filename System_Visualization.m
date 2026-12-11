clear; clc; close all;

cc = distinguishable_colors(20);
cmap = colororder();

data = readtable('May26_DirectPrint_Origami_hwtest1');

% Cable Lengths
l1 = data.l1;
l2 = data.l2;
l3 = data.l3;
t_diff = data.t_diff;

% 
t = data.time_sec;
encoder = data.encoder;
R1 = data.arduino_f1;
R2 = data.arduino_f2;
R3 = data.arduino_f3;

% Latency
figure; hold on; grid on;

plot(t, l1, 'LineWidth', 1.5)
plot(t, l2, 'LineWidth', 1.5)
plot(t, l3, 'LineWidth', 1.5)

set(gca, 'fontName', 'CMU Serif', 'FontSize', 12)

xlabel('Time [s]', 'Interpreter', 'tex')
ylabel('Cable Length [mm]', 'Interpreter', 'tex')

yyaxis right

plot(t, t_diff, ...
    'Color', [0.7 0.7 0.7], ...
    'LineStyle', '--', ...
    'LineWidth', 0.7)

ylabel('Latency [s]', 'Interpreter', 'tex')

set(gca,'YColor','k')   % Right axis black

legend({'l1', 'l2', 'l3', 'latency'}, ...
    'location', 'southEast', ...
    'Interpreter', 'tex')

title('System Lantency', 'Interpreter', 'tex')

%
t_diff_clean = t_diff(~isnan(t_diff));

avg_t_diff = mean(t_diff_clean);

disp('Averaged Latency (sec) = ')
disp(avg_t_diff)

%% Sensor values

figure; hold on; grid on;

plot(t, l1, 'LineWidth', 1.5)
plot(t, l2, 'LineWidth', 1.5)
plot(t, l3, 'LineWidth', 1.5)

set(gca, 'fontName', 'CMU Serif', 'FontSize', 12)

xlabel('Time [s]', 'Interpreter', 'tex')
ylabel('Cable Length [mm]', 'Interpreter', 'tex')

% xlim([40, 100])

yyaxis right

plot(t, -(R1 - R1(1)), ...
    'LineStyle', '-.', ...
    'LineWidth', 1, ...
    'Color', cmap(1,:))

plot(t, -(R2 - R2(1)), ...
    'LineStyle', '-.', ...
    'LineWidth', 1, ...
    'Color', cmap(2,:))

plot(t, -(R3 - R3(1)), ...
    'LineStyle', '-.', ...
    'LineWidth', 1, ...
    'Color', cmap(3,:))

ylabel('\DeltaR [\Omega]', 'Interpreter', 'tex')

set(gca,'YColor','k')   % Right axis black

legend({'l1', 'l2', 'l3', 'R1', 'R2', 'R3'}, ...
    'location', 'southEast', ...
    'Interpreter', 'tex')