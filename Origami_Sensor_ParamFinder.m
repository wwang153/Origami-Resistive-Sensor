% Use this code for obtaining the SLS compensation parameters for
% each sensor.
%
% Parameter fitting can be based on:
%   1. Creep response
%   2. Relaxation response

clear; clc; close all; format long;

cc = distinguishable_colors(20);

%% ================================================================
%  0. USER SETTINGS
%  ================================================================

response_type = "relaxation";       % "creep" or "relaxation"

% Select sensor
sensor_number = 1;             % 1 - 6

% Time range used for parameter fitting
if response_type == "creep"
    t1 = 1.9800;
    t2 = 62;
elseif response_type == "relaxation"
    t1 = 1.9800;               % <-- change for relaxation experiment
    t2 = 32;                   % <-- change for relaxation experiment
else
    error('response_type must be "creep" or "relaxation".');
end


%% ================================================================
%  1. LOAD DATA
%  ================================================================

T = readtable( ...
    'Aug26_6sensors_Origami_singleHold_2s.csv');

valid = ~isnan(T.l1) & ~isnan(T.l2) & ~isnan(T.l3);

t0 = T.time_sec(find(valid, 1));

T.time_sec = T.time_sec - t0;
T = T(valid, :);

t = T.time_sec;

R1 = T.arduino_f1;
R2 = T.arduino_f2;
R3 = T.arduino_f3;
R4 = T.arduino_f4;
R5 = T.arduino_f5;
R6 = T.arduino_f6;

l1 = T.l1;
l2 = T.l2;
l3 = T.l3;


%% Select sensor

switch sensor_number
    case 1
        R = R1;
    case 2
        R = R2;
    case 3
        R = R3;
    case 4
        R = R4;
    case 5
        R = R5;
    case 6
        R = R6;
    otherwise
        error('sensor_number must be between 1 and 6.');
end

R_measured = -(R - R(4));


%% ================================================================
%  2. PLOT RAW RESPONSE
%  ================================================================

figure;

plot(t, R_measured, ...
    'LineWidth', 1.5, ...
    'Color', cc(11,:));

xlabel('Time [s]');
ylabel('\DeltaR [\Omega]', 'Interpreter', 'tex');
ax = gca;
ax.YAxis(1).Color = 'k';   % Left y-axis black

hold on;

yyaxis right;
ax.YAxis(2).Color = 'k';

plot(t, l1);

ylabel('Arc Length [mm]');

title('Raw Response');

set(gca, ...
    'FontName', 'CMU Serif', ...
    'FontSize', 16);

grid on;


%% ================================================================
%  3. FIND FITTING SEGMENT
%  ================================================================

% More robust than using t == t1
[~, idx1] = min(abs(t - t1));
[~, idx2] = min(abs(t - t2));

fprintf('\nSelected response type: %s\n', response_type);
fprintf('Requested fitting interval: %.4f - %.4f s\n', t1, t2);
fprintf('Actual fitting interval:    %.4f - %.4f s\n\n', ...
    t(idx1), t(idx2));


%% ================================================================
%  4. SLS PARAMETER FITTING
%  ================================================================

% Initial guess [p0, p1, q0]
initial_guess = [0.188, 2.38, 0.1];


switch lower(response_type)

    %% ------------------------------------------------------------
    %  CREEP-BASED PARAMETER FITTING
    %  ------------------------------------------------------------

    case "creep"

        creep = R_measured(idx1:idx2);

        t_fit = t(idx1:idx2) - t(idx1);


        % Plot creep segment
        figure;

        plot(t_fit, creep, ...
            'LineWidth', 1.5, ...
            'Color', cc(11,:));

        set(gca, ...
            'FontName', 'CMU Serif', ...
            'FontSize', 16);

        xlabel('Time [s]');
        ylabel('\DeltaR [\Omega]', 'Interpreter', 'tex');

        grid on;

        title('Creep Response Visualization');


        % ---------------------------------------------------------
        % Creep Compliance Model
        % ---------------------------------------------------------

        J_fit = @(p) R_measured(idx1) .* ...
            ( ...
            p(1)/p(3) + ...
            ( ...
            p(2)/(1 + p(3)/p(1)*p(2)) ...
            - p(1)/p(3) ...
            ) .* ...
            exp( ...
            -p(3)/(1 + p(3)/p(1)*p(2)) .* t_fit ...
            ) ...
            );


        objective = @(p) sum((J_fit(p) - creep).^2);


        [p, fval] = fmincon( ...
            objective, ...
            initial_guess, ...
            [], [], [], [], ...
            [-inf, -inf, -inf], ...
            [ inf,  inf,  inf], ...
            []);


        % q1
        q1 = 1 + p(3)/p(1) * p(2);


        % Extract parameters
        p0 = p(1);
        p1 = p(2);
        q0 = p(3);


        % Plot fitting result
        figure;

        plot(t_fit, creep, ...
            'LineWidth', 1.5, ...
            'Color', cc(11,:));

        hold on;

        plot(t_fit, J_fit(p), ...
            'LineWidth', 1.5, ...
            'Color', cc(5,:));

        set(gca, ...
            'FontName', 'CMU Serif', ...
            'FontSize', 16);

        legend({'Raw', 'Fitted'}, ...
            'Location', 'southeast');

        xlabel('Time [s]');
        ylabel('\DeltaR [\Omega]', 'Interpreter', 'tex');

        grid on;

        title('Parameter Fitting from Creep Response');


        % ---------------------------------------------------------
        % Relaxation modulus used for compensation
        % ---------------------------------------------------------

        G = @(tt) ...
            q0/p0 + ...
            (q1/p1 - q0/p0) .* ...
            exp(-p0/p1 .* tt);


        compensation_model = "G";


    %% ------------------------------------------------------------
    %  RELAXATION-BASED PARAMETER FITTING
    %  ------------------------------------------------------------

    case "relaxation"

        relax = R_measured(idx1:idx2) - R_measured(1);

        t_fit = t(idx1:idx2) - t(idx1);


        % Plot relaxation segment
        figure;

        plot(t_fit, relax, ...
            'LineWidth', 1.5, ...
            'Color', cc(11,:));

        set(gca, ...
            'FontName', 'CMU Serif', ...
            'FontSize', 16);

        xlabel('Time [s]');
        ylabel('\DeltaR [\Omega]', 'Interpreter', 'tex');

        grid on;

        title('Relaxation Response Visualization');


        % ---------------------------------------------------------
        % Relaxation Modulus Model
        % ---------------------------------------------------------

        G_fit = @(p) R_measured(idx1) .* ...
            ( ...
            p(3)/p(1) + ...
            ( ...
            (1 + (p(3)/p(1))*p(2))/p(2) ...
            - p(3)/p(1) ...
            ) .* ...
            exp(-p(1)/p(2) .* t_fit) ...
            );


        objective = @(p) sum((G_fit(p) - relax).^2);


        [p, fval] = fmincon( ...
            objective, ...
            initial_guess, ...
            [], [], [], [], ...
            [-inf, -inf, -inf], ...
            [ inf,  inf,  inf], ...
            []);


        % q1
        q1 = 1 + p(3)/p(1) * p(2);


        % Extract parameters
        p0 = p(1);
        p1 = p(2);
        q0 = p(3);


        % Plot fitting result
        figure;

        plot(t_fit, relax, ...
            'LineWidth', 1.5, ...
            'Color', cc(11,:));

        hold on;

        plot(t_fit, G_fit(p), ...
            'LineWidth', 1.5, ...
            'Color', cc(5,:));

        set(gca, ...
            'FontName', 'CMU Serif', ...
            'FontSize', 16);

        legend({'Raw', 'Fitted'}, ...
            'Location', 'northeast');

        xlabel('Time [s]');
        ylabel('\DeltaR [\Omega]', 'Interpreter', 'tex');

        grid on;

        title('Parameter Fitting from Relaxation Response');


        % ---------------------------------------------------------
        % Creep compliance used for compensation
        % ---------------------------------------------------------

        J = @(tt) ...
            p0/q0 + ...
            (p1/q1 - p0/q0) .* ...
            exp(-q0/q1 .* tt);


        compensation_model = "J";


    otherwise

        error('response_type must be "creep" or "relaxation".');

end


%% ================================================================
%  5. DISPLAY PARAMETERS
%  ================================================================

disp('================================================');
fprintf('Sensor %d\n', sensor_number);
fprintf('Fitting method: %s\n', response_type);
disp('================================================');

fprintf('p0 = %.10f\n', p0);
fprintf('p1 = %.10f\n', p1);
fprintf('q0 = %.10f\n', q0);
fprintf('q1 = %.10f\n', q1);
fprintf('SSE = %.10f\n', fval);

disp('================================================');


%% ================================================================
%  6. SIGNAL COMPENSATION
%  ================================================================

dR = R_measured - R_measured(1);

output = zeros(size(dR));

Ts = 0.01;


switch compensation_model

    %% ------------------------------------------------------------
    % Creep-fitted parameters -> use G(t)
    % ------------------------------------------------------------

    case "G"

        G0 = G(0);

        S1 = exp(p0/p1 * t(1)) * dR(1) * Ts;

        for i = 1:length(t)

            if i == 1

                output(i) = dR(i);
                Lprev = S1;

                continue

            end

            Li = Lprev + ...
                exp(p0/p1 * t(i)) * dR(i) * Ts;

            Value = ...
                dR(i) * G0 ...
                - ...
                (q1/p1 - q0/p0) * ...
                (p0/p1) * ...
                exp(-p0/p1 * t(i)) * ...
                Li;

            output(i) = Value;

            Lprev = Li;

        end


    %% ------------------------------------------------------------
    % Relaxation-fitted parameters -> use J(t)
    % ------------------------------------------------------------

    case "J"

        J0 = J(0);

        S1 = exp(q0/q1 * t(1)) * dR(1) * Ts;

        for i = 1:length(t)

            if i == 1

                output(i) = dR(i);
                Lprev = S1;

                continue

            end

            Li = Lprev + ...
                exp(q0/q1 * t(i)) * dR(i) * Ts;

            Value = ...
                dR(i) * J0 ...
                - ...
                (p1/q1 - p0/q0) * ...
                (q0/q1) * ...
                exp(-q0/q1 * t(i)) * ...
                Li;

            output(i) = Value;

            Lprev = Li;

        end

end


%% ================================================================
%  7. PLOT COMPENSATED RESPONSE
%  ================================================================

figure;
hold on;

plot(t, R_measured, ...
    'LineWidth', 1.5, ...
    'Color', cc(11,:));

plot(t, output, ...
    'LineWidth', 1.5, ...
    'Color', cc(5,:));

xlabel('Time [s]');
ylabel('\DeltaR [\Omega]', 'Interpreter', 'tex');
ax = gca;
ax.YAxis(1).Color = 'k';

yyaxis right;
ax.YAxis(2).Color = 'k';

plot(t, l1);

ylabel('Arc Length [mm]');

legend({'Raw', 'w/ Compensation'});

title(sprintf( ...
    'SLS Compensation (%s-based fitting)', ...
    response_type));

set(gca, ...
    'FontName', 'CMU Serif', ...
    'FontSize', 16);

grid on;