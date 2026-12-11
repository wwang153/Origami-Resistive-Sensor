clear; clc; close all; format long;

cc = distinguishable_colors(20);

%% ================================================================
%  1. RECORD PARAMETERS FOR EACH SENSOR
%  ================================================================
%
% type:
%   "creep"      -> parameters obtained from creep fitting
%   "relaxation" -> parameters obtained from relaxation fitting

sensors(1) = struct( ...
    'type', "relaxation", ...
    'p0', 0.6788667315, ...
    'p1', 8.6220455605, ...
    'q0', 0.6392562148, ...
    'q1', 9.1189664383);

sensors(2) = struct( ...
    'type', "relaxation", ...
    'p0', 0.1936041537, ...
    'p1', 8.2826361302, ...
    'q0', 0.1853493041, ...
    'q1', 8.9294829869);

sensors(3) = struct( ...
    'type', "relaxation", ...
    'p0', 0.6030076948, ...
    'p1', 8.7215512792, ...
    'q0', 0.5737752388, ...
    'q1', 9.2987501010);

sensors(4) = struct( ...
    'type', "relaxation", ...
    'p0', 0.1985859772, ...
    'p1', 5.0647924033, ...
    'q0', 0.1716904067, ...
    'q1', 5.3788402375);

sensors(5) = struct( ...
    'type', "relaxation", ...
    'p0', 0.8083749865, ...
    'p1', 11.9079211156, ...
    'q0', 0.8011083659, ...
    'q1', 12.8008787822);

sensors(6) = struct( ...
    'type', "relaxation", ...
    'p0', 0.3164934803, ...
    'p1', 6.0401973763, ...
    'q0', 0.2877431687, ...
    'q1', 6.4915050082);


%% ================================================================
%  2. READ NEW RAW SENSOR READINGS
%  ================================================================

T = readtable( ...
    'Aug26_6sensors_Origami_triangle_5s.csv');

valid = ~isnan(T.l1) & ~isnan(T.l2) & ~isnan(T.l3);

t0 = T.time_sec(find(valid,1));

T.time_sec = T.time_sec - t0;
T = T(valid,:);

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


%% ================================================================
%  3. SIGNAL COMPENSATION FOR ALL 6 SENSORS
%  ================================================================

% Put raw sensor readings into one matrix
R_all = [R1 R2 R3 R4 R5 R6];

% Preallocate output
R_comp = zeros(size(R_all));

Ts = 0.01;   % Sampling time [s]


for k = 1:6

    %% Parameters for this sensor

    response_type = lower(sensors(k).type);

    p0 = sensors(k).p0;
    p1 = sensors(k).p1;
    q0 = sensors(k).q0;
    q1 = sensors(k).q1;


    %% Raw signal

    R_measured = R_all(:,k);
   
    dR = -(R_measured - R_measured(1));

    output = zeros(size(dR));


    %% ------------------------------------------------------------
    %  SELECT COMPENSATION METHOD
    %  ------------------------------------------------------------

    switch response_type


        %% ========================================================
        %  CREEP-FITTED PARAMETERS
        %
        %  Creep fitting -> construct G(t)
        %  ========================================================

        case "creep"

            % Relaxation modulus
            G = @(tt) ...
                q0/p0 ...
                + (q1/p1 - q0/p0) ...
                .* exp(-p0/p1 .* tt);

            G0 = G(0);


            % Initialize integral term
            Lprev = ...
                exp(p0/p1 * t(1)) ...
                * dR(1) * Ts;


            for i = 1:length(t)

                if i == 1

                    output(i) = dR(i);

                    continue

                end


                Li = Lprev ...
                    + exp(p0/p1 * t(i)) ...
                    * dR(i) * Ts;


                output(i) = ...
                    dR(i) * G0 ...
                    - (q1/p1 - q0/p0) ...
                    * (p0/p1) ...
                    * exp(-p0/p1 * t(i)) ...
                    * Li;


                Lprev = Li;

            end


        %% ========================================================
        %  RELAXATION-FITTED PARAMETERS
        %
        %  Relaxation fitting -> construct J(t)
        %  ========================================================

        case "relaxation"

            % Creep compliance
            J = @(tt) ...
                p0/q0 ...
                + (p1/q1 - p0/q0) ...
                .* exp(-q0/q1 .* tt);

            J0 = J(0);


            % Initialize integral term
            Lprev = ...
                exp(q0/q1 * t(1)) ...
                * dR(1) * Ts;


            for i = 1:length(t)

                if i == 1

                    output(i) = dR(i);

                    continue

                end


                Li = Lprev ...
                    + exp(q0/q1 * t(i)) ...
                    * dR(i) * Ts;


                output(i) = ...
                    dR(i) * J0 ...
                    - (p1/q1 - p0/q0) ...
                    * (q0/q1) ...
                    * exp(-q0/q1 * t(i)) ...
                    * Li;


                Lprev = Li;

            end


        otherwise

            error( ...
                'Sensor %d: type must be "creep" or "relaxation".', ...
                k);

    end


    %% Store compensated signal

    R_comp(:,k) = output;


    %% Display method

    fprintf( ...
        'Sensor %d: %s-based compensation\n', ...
        k, response_type);

end


%% ================================================================
%  4. PLOT RAW VS COMPENSATED WITH ROBOT INPUT
%  ================================================================

figure;

robot_input = {l1, l1, l2, l2, l3, l3};


for k = 1:6

    subplot(3,2,k)


    %% Left y-axis: sensor signal

    yyaxis left

    hold on
    grid on


    plot( ...
        t, ...
        -(R_all(:,k) - R_all(1,k)), ... % flip here is opposite side
        'Color', cc(k,:), ...
        'LineWidth', 1.5);


    plot( ...
        t, ...
        R_comp(:,k), ...
        '--', ...
        'Color', cc(k,:), ...
        'LineWidth', 1.5);


    ylabel('\DeltaR [\Omega]', ...
        'Interpreter', 'tex');


    ax = gca;
    ax.YColor = 'k';


    %% Right y-axis: robot input

    yyaxis right


    plot( ...
        t, ...
        robot_input{k}, ...
        'k-.', ...
        'LineWidth', 1.5);


    ylabel('Robot Input');


    ax.YColor = 'k';


    %% Labels

    xlabel('Time [s]');


    title(sprintf( ...
        'Sensor %d (%s)', ...
        k, sensors(k).type));


    legend( ...
        'Raw', ...
        'Compensated', ...
        'Robot Input', ...
        'Location', 'best');

end