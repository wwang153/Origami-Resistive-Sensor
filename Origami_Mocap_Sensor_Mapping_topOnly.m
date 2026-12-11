close all;
clear;
clc;

%% ========================================================================
% ENTIRE-BODY CONSTANT-CURVATURE MODEL USING ONLY TOP SENSORS R1, R2, R3
%
% PURPOSE
% -------------------------------------------------------------------------
%
% Bottom sensors R4, R5, R6 are currently not reliable enough.
%
% This script therefore ignores R4-R6 completely and uses only:
%
%       R1
%       R2
%       R3
%
% to estimate the configuration of the ENTIRE robot from Base to Top.
%
%
% PIPELINE
% -------------------------------------------------------------------------
%
%       R1, R2, R3
%
%               |
%               v
%
%       Full-body midpoint virtual lengths
%
%           m1, m2, m3
%
%               |
%               v
%
%       Equivalent vertex cable lengths
%
%           l1, l2, l3
%
%               |
%               v
%
%       Full-body constant-curvature parameters
%
%           s, kappa, phi
%
%               |
%               v
%
%       Forward Kinematics
%
%               |
%               v
%
%       Predicted Base -> Top
%
%               |
%               v
%
%       Compare against Mocap Base -> Top
%
%
% IMPORTANT MODEL ASSUMPTION
% -------------------------------------------------------------------------
%
% R1-R3 physically measure the TOP segment.
%
% In this diagnostic experiment, we assume that their measured deformation
% is representative of the deformation of the entire robot.
%
% Therefore this is NOT a two-segment reconstruction.
%
% Instead:
%
%       entire robot = one equivalent constant-curvature segment
%
%
% CALIBRATION
% -------------------------------------------------------------------------
%
% Previously, when calibrating an individual segment:
%
%       target length = Base-to-Top distance / 2
%
%
% NOW, because R1-R3 are being used to represent the ENTIRE BODY:
%
%       target length = Base-to-Top distance
%
%
% Therefore:
%
%       R1 -> full-body m1
%
%       R2 -> full-body m2
%
%       R3 -> full-body m3
%
%
% MIDPOINT -> VERTEX LENGTH
% -------------------------------------------------------------------------
%
% Assume:
%
%       m1 = (l1+l2)/2
%
%       m2 = (l2+l3)/2
%
%       m3 = (l3+l1)/2
%
%
% Therefore:
%
%       l1 = m1-m2+m3
%
%       l2 = m1+m2-m3
%
%       l3 = -m1+m2+m3
%
%
% ERROR
% -------------------------------------------------------------------------
%
% Full trajectory is retained and plotted.
%
% Final 8 seconds are ignored ONLY when calculating numerical errors.
%
% ========================================================================


%% ========================================================================
% USER SETTINGS
% ========================================================================

data_path = pwd;


%% ------------------------------------------------------------------------
% CALIBRATION MODE
% -------------------------------------------------------------------------
%
% TRUE:
%
%       Create a NEW full-body calibration using R1-R3.
%
%
% FALSE:
%
%       Load the previously saved full-body R1-R3 calibration.
%
%
% FIRST RUN:
%
%       CREATE_NEW_CALIBRATION = true;
%
%       mocap_file = pure-Z calibration experiment
%       resistance_file = pure-Z calibration experiment
%
%
% VALIDATION RUN:
%
%       CREATE_NEW_CALIBRATION = false;
%
%       mocap_file = bending experiment
%       resistance_file = bending experiment

CREATE_NEW_CALIBRATION = false;


%% ------------------------------------------------------------------------
% CALIBRATION FILE
% -------------------------------------------------------------------------
%
% Use a NEW filename.
%
% Do NOT overwrite the previous two-segment calibration because this
% calibration has a different physical meaning:
%
%       old:
%           R -> segment length
%
%       new:
%           R1-R3 -> entire-body length

calibration_file = ...
    "top_sensors_full_body_calibration.mat";


%% ------------------------------------------------------------------------
% CURRENT EXPERIMENT FILES
% -------------------------------------------------------------------------
%
% For calibration:
%
%       use pure-Z / triangle experiment
%
%
% For validation:
%
%       change these to the bending experiment
%       and set CREATE_NEW_CALIBRATION = false

mocap_file = ...
    "Take 2026-09-10 11.55.csv";

resistance_file = ...
    "Sep10_SRL_bending_1200_1.csv";


%% ========================================================================
% ROBOT GEOMETRY
% ========================================================================
%
% rm = center -> side midpoint distance
%
% The sensor geometry is still based on the triangular cross-section.

rm = ...
    19.4;


%% ------------------------------------------------------------------------
% VERTEX RADIUS
% -------------------------------------------------------------------------
%
% For an equilateral triangle:
%
%       r = 2*rm
%
% where:
%
%       rm = center -> side midpoint
%
%       r  = center -> vertex

r = ...
    2 * rm;


fprintf('\n');
fprintf('============================================================\n');
fprintf('FULL-BODY TOP-SENSOR MODEL\n');
fprintf('============================================================\n');

fprintf( ...
    'Midpoint radius rm : %.6f mm\n', ...
    rm);

fprintf( ...
    'Vertex radius r    : %.6f mm\n', ...
    r);

fprintf('\n');

fprintf( ...
    'Sensors used       : R1, R2, R3 ONLY\n');

fprintf( ...
    'Sensors ignored    : R4, R5, R6\n');

fprintf( ...
    'Model              : One equivalent full-body CC segment\n');

fprintf('============================================================\n');


%% ========================================================================
% ERROR SETTINGS
% ========================================================================
%
% Keep your current setting:
%
%       ignore last 8 seconds for numerical errors only.
%
% Full trajectory is still plotted.

IGNORE_LAST_SECONDS_FOR_ERROR = ...
    0;


%% ========================================================================
% LOAD AND SYNCHRONIZE DATA
% ========================================================================

robotData = ...
    SynchronizedData( ...
        data_path, ...
        mocap_file, ...
        resistance_file, false);

robotData.plotSynchronizedResistance();
%% ========================================================================
% CREATE OR LOAD FULL-BODY R1-R3 CALIBRATION
% ========================================================================

if CREATE_NEW_CALIBRATION

    fprintf('\n');
    fprintf('============================================================\n');
    fprintf('CREATING FULL-BODY CALIBRATION USING R1-R3\n');
    fprintf('============================================================\n');


    fitResult = ...
        calibrateTopSensorsToFullBodyLength( ...
            robotData);


    %% --------------------------------------------------------------------
    % Metadata
    % ---------------------------------------------------------------------

    fitResult.calibration_mocap_file = ...
        char(mocap_file);


    fitResult.calibration_resistance_file = ...
        char(resistance_file);


    fitResult.created_on = ...
        char(datetime('now'));


    fitResult.rm = ...
        rm;


    fitResult.vertex_radius = ...
        r;


    fitResult.sensors_used = ...
        'R1, R2, R3';


    fitResult.sensors_ignored = ...
        'R4, R5, R6';


    fitResult.body_model = ...
        'one equivalent full-body constant-curvature segment';


    %% --------------------------------------------------------------------
    % Save
    % ---------------------------------------------------------------------

    save( ...
        calibration_file, ...
        'fitResult');


    fprintf('\n');

    fprintf( ...
        'Full-body calibration saved to:\n%s\n', ...
        calibration_file);

else

    fprintf('\n');
    fprintf('============================================================\n');
    fprintf('LOADING FULL-BODY R1-R3 CALIBRATION\n');
    fprintf('============================================================\n');


    if ~isfile(calibration_file)

        error( ...
            ['Cannot find full-body calibration file:\n\n' ...
             '%s\n\n' ...
             'Run the pure-Z calibration first with ' ...
             'CREATE_NEW_CALIBRATION = true.'], ...
            calibration_file);

    end


    calibrationData = ...
        load( ...
            calibration_file, ...
            'fitResult');


    fitResult = ...
        calibrationData.fitResult;


    fprintf( ...
        'Loaded calibration:\n%s\n', ...
        calibration_file);

end


%% ========================================================================
% DISPLAY CALIBRATION EQUATIONS
% ========================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf('R1-R3 -> FULL-BODY MIDPOINT LENGTH\n');
fprintf('============================================================\n');


for i = 1:3

    sensorName = ...
        sprintf('R%d',i);


    p = ...
        fitResult.(sensorName).p;


    fprintf( ...
        'm%d_body = %.10f * R%d %+.10f mm', ...
        i, ...
        p(1), ...
        i, ...
        p(2));


    if isfield( ...
            fitResult.(sensorName), ...
            'R_squared')

        fprintf( ...
            '     R^2 = %.6f', ...
            fitResult.(sensorName).R_squared);

    end


    fprintf('\n');

end


fprintf('============================================================\n');


%% ========================================================================
% GET SYNCHRONIZED DATA
% ========================================================================

t = ...
    robotData.Data.t(:);


%% ------------------------------------------------------------------------
% ONLY R1, R2, R3 ARE USED
% -------------------------------------------------------------------------

R1 = ...
    robotData.Data.Resistances.R1(:);


R2 = ...
    robotData.Data.Resistances.R2(:);


R3 = ...
    robotData.Data.Resistances.R3(:);


numSamples = ...
    length(t);


%% ========================================================================
% CHECK DATA LENGTH
% ========================================================================

if length(R1) ~= numSamples || ...
   length(R2) ~= numSamples || ...
   length(R3) ~= numSamples

    error( ...
        'R1-R3 length does not match synchronized time.');

end


%% ========================================================================
% STEP 1
%
% R1,R2,R3 -> FULL-BODY MIDPOINT LENGTHS
% ========================================================================
%
% IMPORTANT:
%
% These are no longer interpreted as top-segment lengths.
%
% For this diagnostic model:
%
%       m1_body
%       m2_body
%       m3_body
%
% represent the equivalent sensing-line lengths of the entire robot.

m1_body = ...
    polyval( ...
        fitResult.R1.p, ...
        R1);


m2_body = ...
    polyval( ...
        fitResult.R2.p, ...
        R2);


m3_body = ...
    polyval( ...
        fitResult.R3.p, ...
        R3);


%% ========================================================================
% STEP 2
%
% FULL-BODY MIDPOINT LENGTHS
%
%       ->
%
% FULL-BODY EQUIVALENT VERTEX CABLE LENGTHS
% ========================================================================

[l1_body, ...
 l2_body, ...
 l3_body] = ...
    midpoint_to_cablelength( ...
        m1_body, ...
        m2_body, ...
        m3_body);


%% ========================================================================
% STEP 3
%
% FULL-BODY VERTEX CABLE LENGTHS
%
%       ->
%
% s, kappa, phi
% ========================================================================

[s_body, ...
 kappa_body, ...
 phi_body] = ...
    cablelength_to_skp( ...
        l1_body, ...
        l2_body, ...
        l3_body, ...
        r);


%% ========================================================================
% DISPLAY LENGTH RANGE
% ========================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf('FULL-BODY LENGTH RANGE FROM R1-R3\n');
fprintf('============================================================\n');


fprintf('\nMIDPOINT LENGTHS\n');


fprintf( ...
    'm1_body: %.4f -> %.4f mm\n', ...
    min(m1_body), ...
    max(m1_body));


fprintf( ...
    'm2_body: %.4f -> %.4f mm\n', ...
    min(m2_body), ...
    max(m2_body));


fprintf( ...
    'm3_body: %.4f -> %.4f mm\n', ...
    min(m3_body), ...
    max(m3_body));


fprintf('\nEQUIVALENT VERTEX CABLE LENGTHS\n');


fprintf( ...
    'l1_body: %.4f -> %.4f mm\n', ...
    min(l1_body), ...
    max(l1_body));


fprintf( ...
    'l2_body: %.4f -> %.4f mm\n', ...
    min(l2_body), ...
    max(l2_body));


fprintf( ...
    'l3_body: %.4f -> %.4f mm\n', ...
    min(l3_body), ...
    max(l3_body));


fprintf('\nCENTERLINE LENGTH\n');


fprintf( ...
    's_body : %.4f -> %.4f mm\n', ...
    min(s_body), ...
    max(s_body));


fprintf('============================================================\n');


%% ========================================================================
% PREALLOCATE FULL-BODY FK
% ========================================================================

T_top_predicted = ...
    zeros(4,4,numSamples);


p_top_predicted = ...
    zeros(numSamples,3);


%% ========================================================================
% STEP 4
%
% FULL-BODY ONE-SEGMENT FORWARD KINEMATICS
% ========================================================================
%
% IMPORTANT:
%
% There is NO:
%
%       T_bottom * T_top
%
% in this diagnostic model.
%
%
% Instead:
%
%       T_base_top =
%
%           T_full_body
%
%
% where T_full_body is directly calculated from:
%
%       s_body
%       kappa_body
%       phi_body

for i = 1:numSamples


    T_body_i = ...
        continuum_fk_arc( ...
            s_body(i), ...
            kappa_body(i), ...
            phi_body(i), ...
            1);


    T_top_predicted(:,:,i) = ...
        T_body_i;


    p_top_predicted(i,:) = ...
        T_body_i(1:3,4)';

end


%% ========================================================================
% GET MOCAP TRANSFORMS
% ========================================================================

T_base_mocap = ...
    robotData.Data.T_base;


T_top_mocap = ...
    robotData.Data.T_top;


if size(T_base_mocap,3) ~= numSamples

    error( ...
        'Mocap Base transform length does not match synchronized time.');

end


if size(T_top_mocap,3) ~= numSamples

    error( ...
        'Mocap Top transform length does not match synchronized time.');

end


%% ========================================================================
% MOCAP TOP IN BASE FRAME
% ========================================================================
%
% Sensor model predicts:
%
%       Base -> Top
%
%
% Mocap therefore needs:
%
%       Base -> Top
%
%
% calculated from:
%
%       T_base \ T_top

T_top_relative_mocap = ...
    zeros(4,4,numSamples);


p_top_mocap = ...
    zeros(numSamples,3);


for i = 1:numSamples


    T_relative_i = ...
        T_base_mocap(:,:,i) \ ...
        T_top_mocap(:,:,i);


    T_top_relative_mocap(:,:,i) = ...
        T_relative_i;


    p_top_mocap(i,:) = ...
        T_relative_i(1:3,4)';

end


%% ========================================================================
% FULL POSITION ERROR
% ========================================================================

position_error_vector = ...
    p_top_predicted - ...
    p_top_mocap;


position_error = ...
    vecnorm( ...
        position_error_vector, ...
        2, ...
        2);


%% ========================================================================
% IGNORE FINAL 8 SECONDS FOR ERROR METRICS ONLY
% ========================================================================

if t(end) - t(1) <= IGNORE_LAST_SECONDS_FOR_ERROR

    error( ...
        ['Experiment duration is too short to ignore the final ' ...
         '%.3f seconds.'], ...
        IGNORE_LAST_SECONDS_FOR_ERROR);

end


error_cutoff_time = ...
    t(end) - ...
    IGNORE_LAST_SECONDS_FOR_ERROR;


errorMask = ...
    t <= error_cutoff_time;


errorMask = ...
    errorMask & ...
    all(isfinite(position_error_vector),2) & ...
    isfinite(position_error);


if ~any(errorMask)

    error( ...
        'No valid samples remain for error calculation.');

end


%% ========================================================================
% DATA USED FOR ERROR METRICS
% ========================================================================

t_error_eval = ...
    t(errorMask);


position_error_vector_eval = ...
    position_error_vector(errorMask,:);


position_error_eval = ...
    position_error(errorMask);


%% ========================================================================
% 3D RMSE
% ========================================================================

RMSE_3D = ...
    sqrt( ...
        mean( ...
            position_error_eval.^2, ...
            'omitnan'));


%% ========================================================================
% 3D MAE
% ========================================================================

MAE_3D = ...
    mean( ...
        position_error_eval, ...
        'omitnan');


%% ========================================================================
% X/Y/Z MEAN ABSOLUTE ERROR
% ========================================================================

meanErrorXYZ = ...
    mean( ...
        abs(position_error_vector_eval), ...
        1, ...
        'omitnan');


%% ========================================================================
% X/Y/Z RMSE
% ========================================================================

RMSE_XYZ = ...
    sqrt( ...
        mean( ...
            position_error_vector_eval.^2, ...
            1, ...
            'omitnan'));


RMSE_X = ...
    RMSE_XYZ(1);


RMSE_Y = ...
    RMSE_XYZ(2);


RMSE_Z = ...
    RMSE_XYZ(3);


%% ========================================================================
% DISPLAY ERROR RESULTS
% ========================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf('TOP-SENSOR FULL-BODY MODEL vs MOCAP\n');
fprintf('============================================================\n');


fprintf( ...
    'Full trajectory       : %.3f -> %.3f s\n', ...
    t(1), ...
    t(end));


fprintf( ...
    'Error evaluation      : %.3f -> %.3f s\n', ...
    t_error_eval(1), ...
    t_error_eval(end));


fprintf( ...
    'Ignored at end        : %.3f s\n', ...
    IGNORE_LAST_SECONDS_FOR_ERROR);


fprintf( ...
    'Samples used          : %d / %d\n', ...
    sum(errorMask), ...
    numSamples);


fprintf('\n');


fprintf( ...
    '3D RMSE               : %.6f mm\n', ...
    RMSE_3D);


fprintf( ...
    '3D MAE                : %.6f mm\n', ...
    MAE_3D);


fprintf('\n');


fprintf( ...
    'Mean |X error|        : %.6f mm\n', ...
    meanErrorXYZ(1));


fprintf( ...
    'Mean |Y error|        : %.6f mm\n', ...
    meanErrorXYZ(2));


fprintf( ...
    'Mean |Z error|        : %.6f mm\n', ...
    meanErrorXYZ(3));


fprintf('\n');


fprintf( ...
    'X RMSE                : %.6f mm\n', ...
    RMSE_X);


fprintf( ...
    'Y RMSE                : %.6f mm\n', ...
    RMSE_Y);


fprintf( ...
    'Z RMSE                : %.6f mm\n', ...
    RMSE_Z);


fprintf('============================================================\n');


%% ========================================================================
% FIGURE 1
%
% 3D FULL-BODY FK vs MOCAP
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','Top Sensors Full Body FK vs Mocap');


ax = axes;
axis equal

hold(ax,'on');


%% ------------------------------------------------------------------------
% Mocap
% -------------------------------------------------------------------------

plot3( ...
    ax, ...
    p_top_mocap(:,1), ...
    p_top_mocap(:,2), ...
    p_top_mocap(:,3), ...
    'LineWidth',2, ...
    'DisplayName','Mocap Top');


%% ------------------------------------------------------------------------
% FK
% -------------------------------------------------------------------------

plot3( ...
    ax, ...
    p_top_predicted(:,1), ...
    p_top_predicted(:,2), ...
    p_top_predicted(:,3), ...
    '.', ...
    'LineWidth',2, ...
    'DisplayName','R1-R3 Full-Body FK');


%% ------------------------------------------------------------------------
% Base
% -------------------------------------------------------------------------

scatter3( ...
    ax, ...
    0, ...
    0, ...
    0, ...
    80, ...
    'filled', ...
    'DisplayName','Base');


grid(ax,'on');

axis(ax,'equal');


xlabel(ax,'X (mm)');
ylabel(ax,'Y (mm)');
zlabel(ax,'Z (mm)');


title( ...
    ax, ...
    sprintf( ...
        ['R1-R3 Equivalent Full-Body Model vs Mocap | ' ...
         'RMSE = %.3f mm'], ...
        RMSE_3D));


legend( ...
    ax, ...
    'Location','best');


view(ax,3);


%% ========================================================================
% FIGURE 2
%
% X / Y / Z COMPONENTS
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','Full Body Position Components');


tl = tiledlayout( ...
    3, ...
    1, ...
    'TileSpacing','compact', ...
    'Padding','compact');


title( ...
    tl, ...
    sprintf( ...
        ['R1-R3 Full-Body FK vs Mocap | ' ...
         'Last %.1f s ignored for error metrics'], ...
        IGNORE_LAST_SECONDS_FOR_ERROR));


%% ------------------------------------------------------------------------
% X
% -------------------------------------------------------------------------

ax1 = ...
    nexttile(tl,1);


plot( ...
    ax1, ...
    t, ...
    p_top_mocap(:,1), ...
    'LineWidth',1.5, ...
    'DisplayName','Mocap');


hold(ax1,'on');


plot( ...
    ax1, ...
    t, ...
    p_top_predicted(:,1), ...
    '.', ...
    'LineWidth',1.5, ...
    'DisplayName','FK');


xline( ...
    ax1, ...
    error_cutoff_time, ...
    'k--', ...
    'Error cutoff');


grid(ax1,'on');


ylabel(ax1,'X (mm)');


title( ...
    ax1, ...
    sprintf( ...
        'X Position | RMSE = %.3f mm', ...
        RMSE_X));


legend( ...
    ax1, ...
    'Location','best');


%% ------------------------------------------------------------------------
% Y
% -------------------------------------------------------------------------

ax2 = ...
    nexttile(tl,2);


plot( ...
    ax2, ...
    t, ...
    p_top_mocap(:,2), ...
    'LineWidth',1.5, ...
    'DisplayName','Mocap');


hold(ax2,'on');


plot( ...
    ax2, ...
    t, ...
    p_top_predicted(:,2), ...
    '.', ...
    'LineWidth',1.5, ...
    'DisplayName','FK');


xline( ...
    ax2, ...
    error_cutoff_time, ...
    'k--', ...
    'Error cutoff');


grid(ax2,'on');


ylabel(ax2,'Y (mm)');


title( ...
    ax2, ...
    sprintf( ...
        'Y Position | RMSE = %.3f mm', ...
        RMSE_Y));


%% ------------------------------------------------------------------------
% Z
% -------------------------------------------------------------------------

ax3 = ...
    nexttile(tl,3);


plot( ...
    ax3, ...
    t, ...
    p_top_mocap(:,3), ...
    'LineWidth',1.5, ...
    'DisplayName','Mocap');


hold(ax3,'on');


plot( ...
    ax3, ...
    t, ...
    p_top_predicted(:,3), ...
    '.', ...
    'LineWidth',1.5, ...
    'DisplayName','FK');


xline( ...
    ax3, ...
    error_cutoff_time, ...
    'k--', ...
    'Error cutoff');


grid(ax3,'on');


xlabel(ax3,'Relative Time (s)');
ylabel(ax3,'Z (mm)');


title( ...
    ax3, ...
    sprintf( ...
        'Z Position | RMSE = %.3f mm', ...
        RMSE_Z));


linkaxes( ...
    [ax1,ax2,ax3], ...
    'x');


%% ========================================================================
% FIGURE 3
%
% FULL 3D POSITION ERROR
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','Full Body FK Position Error');


plot( ...
    t, ...
    position_error, ...
    'LineWidth',1.5);


hold on;


xline( ...
    error_cutoff_time, ...
    'k--', ...
    sprintf( ...
        'Error cutoff = %.2f s', ...
        error_cutoff_time), ...
    'LineWidth',1.5);


grid on;


xlabel('Relative Time (s)');
ylabel('3D Position Error (mm)');


title( ...
    sprintf( ...
        ['R1-R3 Full-Body Position Error | ' ...
         'RMSE = %.3f mm'], ...
        RMSE_3D));


%% ========================================================================
% FIGURE 4
%
% R1-R3 DERIVED FULL-BODY MIDPOINT LENGTHS
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','Full Body Midpoint Lengths');


plot( ...
    t, ...
    [ ...
        m1_body, ...
        m2_body, ...
        m3_body ...
    ], ...
    'LineWidth',1.3);


grid on;


xlabel('Relative Time (s)');

ylabel('Midpoint Length m (mm)');


title( ...
    'R1-R3 Derived Full-Body Midpoint Virtual Lengths');


legend( ...
    { ...
        'm1 from R1', ...
        'm2 from R2', ...
        'm3 from R3' ...
    }, ...
    'Location','best');


%% ========================================================================
% FIGURE 5
%
% EQUIVALENT FULL-BODY VERTEX CABLE LENGTHS
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','Full Body Equivalent Cable Lengths');


plot( ...
    t, ...
    [ ...
        l1_body, ...
        l2_body, ...
        l3_body ...
    ], ...
    'LineWidth',1.3);


grid on;


xlabel('Relative Time (s)');

ylabel('Equivalent Cable Length l (mm)');


title( ...
    'R1-R3 -> Midpoint Length -> Equivalent Full-Body Cable Length');


legend( ...
    { ...
        'l1', ...
        'l2', ...
        'l3' ...
    }, ...
    'Location','best');


%% ========================================================================
% FIGURE 6
%
% FULL-BODY s, kappa, phi
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','Full Body Configuration Parameters');


tlSKP = tiledlayout( ...
    3, ...
    1, ...
    'TileSpacing','compact', ...
    'Padding','compact');


title( ...
    tlSKP, ...
    'Full-Body Configuration Estimated from R1-R3');


%% ------------------------------------------------------------------------
% s
% -------------------------------------------------------------------------

axS = ...
    nexttile(tlSKP,1);


plot( ...
    axS, ...
    t, ...
    s_body, ...
    'LineWidth',1.5);


grid(axS,'on');


ylabel( ...
    axS, ...
    's (mm)');


title( ...
    axS, ...
    'Full-Body Arc Length');


%% ------------------------------------------------------------------------
% kappa
% -------------------------------------------------------------------------

axK = ...
    nexttile(tlSKP,2);


plot( ...
    axK, ...
    t, ...
    kappa_body, ...
    'LineWidth',1.5);


grid(axK,'on');


ylabel( ...
    axK, ...
    '\kappa (1/mm)');


title( ...
    axK, ...
    'Full-Body Curvature');


%% ------------------------------------------------------------------------
% phi
% -------------------------------------------------------------------------

axPhi = ...
    nexttile(tlSKP,3);


plot( ...
    axPhi, ...
    t, ...
    rad2deg(phi_body), ...
    'LineWidth',1.5);


grid(axPhi,'on');


xlabel( ...
    axPhi, ...
    'Relative Time (s)');


ylabel( ...
    axPhi, ...
    '\phi (deg)');


title( ...
    axPhi, ...
    'Full-Body Bending Direction');


linkaxes( ...
    [axS,axK,axPhi], ...
    'x');


%% ========================================================================
% HELPER FUNCTION 1
%
% CALIBRATE R1-R3 TO FULL-BODY MIDPOINT LENGTH
% ========================================================================
%
% IMPORTANT DIFFERENCE FROM PREVIOUS CALIBRATION:
%
%
% OLD TWO-SEGMENT CALIBRATION:
%
%       target =
%
%           Base-to-Top distance / 2
%
%
% NEW FULL-BODY DIAGNOSTIC CALIBRATION:
%
%       target =
%
%           Base-to-Top distance
%
%
% because R1-R3 are now being interpreted as equivalent sensing lines
% extending along the entire robot.
%
%
% Fit:
%
%       m1_body = a1*R1+b1
%
%       m2_body = a2*R2+b2
%
%       m3_body = a3*R3+b3

function fitResult = ...
    calibrateTopSensorsToFullBodyLength( ...
        robotData)


    %% ====================================================================
    % TIME
    % =====================================================================

    t = ...
        robotData.Data.t(:);


    %% ====================================================================
    % ONLY TOP SENSORS
    % =====================================================================

    R1 = ...
        robotData.Data.Resistances.R1(:);


    R2 = ...
        robotData.Data.Resistances.R2(:);


    R3 = ...
        robotData.Data.Resistances.R3(:);


    R = [ ...
        R1, ...
        R2, ...
        R3];


    %% ====================================================================
    % MOCAP BASE -> TOP DISTANCE
    % =====================================================================

    p_base = ...
        robotData.Data.p_base;


    p_top = ...
        robotData.Data.p_top;


    fullBodyLength = ...
        vecnorm( ...
            p_top - p_base, ...
            2, ...
            2);


    %% ====================================================================
    % IMPORTANT
    %
    % DO NOT DIVIDE BY TWO
    % =====================================================================
    %
    % Because these three sensors are being used as equivalent sensing
    % lines for the ENTIRE robot:
    %
    %       calibration target = fullBodyLength

    midpointLength = ...
        fullBodyLength;


    %% ====================================================================
    % VALID DATA
    % =====================================================================

    validMask = ...
        isfinite(t) & ...
        isfinite(midpointLength) & ...
        all(isfinite(R),2);


    midpointLength_fit = ...
        midpointLength(validMask);


    R_fit = ...
        R(validMask,:);


    if length(midpointLength_fit) < 2

        error( ...
            'Not enough valid calibration samples.');

    end


    %% ====================================================================
    % FIT R1, R2, R3
    % =====================================================================

    fitResult = ...
        struct();


    for i = 1:3


        Ri = ...
            R_fit(:,i);


        %% ----------------------------------------------------------------
        % Linear model
        %
        %       m_body = a*R+b
        % -----------------------------------------------------------------

        p = ...
            polyfit( ...
                Ri, ...
                midpointLength_fit, ...
                1);


        predicted = ...
            polyval( ...
                p, ...
                Ri);


        %% ----------------------------------------------------------------
        % R squared
        % -----------------------------------------------------------------

        SS_res = ...
            sum( ...
                (midpointLength_fit - predicted).^2);


        SS_tot = ...
            sum( ...
                (midpointLength_fit - ...
                 mean(midpointLength_fit)).^2);


        if SS_tot > 0

            R_squared = ...
                1 - ...
                SS_res/SS_tot;

        else

            R_squared = ...
                NaN;

        end


        %% ----------------------------------------------------------------
        % Save
        % -----------------------------------------------------------------

        sensorName = ...
            sprintf( ...
                'R%d', ...
                i);


        fitResult.(sensorName).p = ...
            p;


        fitResult.(sensorName).slope = ...
            p(1);


        fitResult.(sensorName).intercept = ...
            p(2);


        fitResult.(sensorName).R_squared = ...
            R_squared;


        fprintf( ...
            ['R%d: full-body midpoint length = ' ...
             '%.10f*R%d %+.10f mm    R^2 = %.6f\n'], ...
            i, ...
            p(1), ...
            i, ...
            p(2), ...
            R_squared);

    end


    %% ====================================================================
    % METADATA
    % =====================================================================

    fitResult.model = ...
        'm_i_body = a_i * R_i + b_i';


    fitResult.output_type = ...
        'equivalent full-body midpoint virtual length';


    fitResult.virtual_length_definition = ...
        'Base-to-Top Mocap distance';


    fitResult.sensors = ...
        'R1,R2,R3 only';


    fitResult.numSamples = ...
        length(midpointLength_fit);


    %% ====================================================================
    % CALIBRATION FIGURE
    % =====================================================================

    figure( ...
        'Color','w', ...
        'Name','R1-R3 Full Body Calibration');


    tl = tiledlayout( ...
        1, ...
        3, ...
        'TileSpacing','compact', ...
        'Padding','compact');


    title( ...
        tl, ...
        'R1-R3 -> Equivalent Full-Body Midpoint Length');


    for i = 1:3


        ax = ...
            nexttile(tl,i);


        Ri = ...
            R_fit(:,i);


        sensorName = ...
            sprintf( ...
                'R%d', ...
                i);


        p = ...
            fitResult.(sensorName).p;


        %% ----------------------------------------------------------------
        % Calibration data
        % -----------------------------------------------------------------

        scatter( ...
            ax, ...
            Ri, ...
            midpointLength_fit, ...
            10, ...
            'filled', ...
            'MarkerFaceAlpha',0.3);


        hold(ax,'on');


        %% ----------------------------------------------------------------
        % Fitted line
        % -----------------------------------------------------------------

        R_line = ...
            linspace( ...
                min(Ri), ...
                max(Ri), ...
                300)';


        m_line = ...
            polyval( ...
                p, ...
                R_line);


        plot( ...
            ax, ...
            R_line, ...
            m_line, ...
            'LineWidth',2);


        grid(ax,'on');


        xlabel( ...
            ax, ...
            sprintf( ...
                'R%d (\\Omega)', ...
                i));


        ylabel( ...
            ax, ...
            'Equivalent Full-Body Length (mm)');


        title( ...
            ax, ...
            sprintf( ...
                'R%d | R^2 = %.4f', ...
                i, ...
                fitResult.(sensorName).R_squared));

    end

end


%% ========================================================================
% HELPER FUNCTION 2
%
% MIDPOINT LENGTH
%
%       ->
%
% EQUIVALENT VERTEX CABLE LENGTH
% ========================================================================
%
% Geometry:
%
%
%                    l1
%                     *
%                    / \
%                   /   \
%              m3  /     \  m1
%                 /       \
%                /         \
%               *-----------*
%              l3     m2     l2
%
%
% Relations:
%
%       m1 = (l1+l2)/2
%
%       m2 = (l2+l3)/2
%
%       m3 = (l3+l1)/2
%
%
% Therefore:
%
%       l1 = m1-m2+m3
%
%       l2 = m1+m2-m3
%
%       l3 = -m1+m2+m3

function [l1,l2,l3] = ...
    midpoint_to_cablelength( ...
        m1, ...
        m2, ...
        m3)


    l1 = ...
        m1 - ...
        m2 + ...
        m3;


    l2 = ...
        m1 + ...
        m2 - ...
        m3;


    l3 = ...
        -m1 + ...
        m2 + ...
        m3;

end


%% ========================================================================
% HELPER FUNCTION 3
%
% VERTEX CABLE LENGTHS
%
%       ->
%
% s, kappa, phi
% ========================================================================
%
% Cable angular locations:
%
%       beta1 = 0
%
%       beta2 = 2*pi/3
%
%       beta3 = 4*pi/3
%
%
% Constant-curvature cable model:
%
%       li =
%
%       s - r*s*kappa*cos(phi-beta_i)
%
%
% Centerline arc length:
%
%       s =
%
%       (l1+l2+l3)/3
%
%
% Curvature:
%
%                       2 sqrt(D)
%       kappa = ---------------------------
%                 r(l1+l2+l3)
%
%
% where:
%
%       D =
%
%       l1^2+l2^2+l3^2
%
%       -l1*l2-l2*l3-l3*l1
%
%
% Bending direction:
%
%       phi =
%
%       atan2(
%
%           sqrt(3)*(l3-l2),
%
%           l2+l3-2*l1
%
%       )

function [s,kappa,phi] = ...
    cablelength_to_skp( ...
        l1, ...
        l2, ...
        l3, ...
        r)


    %% ====================================================================
    % ARC LENGTH
    % =====================================================================

    s = ...
        (l1 + l2 + l3) ./ 3;


    %% ====================================================================
    % DIFFERENTIAL TERM
    % =====================================================================

    differentialTerm = ...
        l1.^2 + ...
        l2.^2 + ...
        l3.^2 - ...
        l1.*l2 - ...
        l2.*l3 - ...
        l3.*l1;


    differentialTerm = ...
        max( ...
            differentialTerm, ...
            0);


    %% ====================================================================
    % CURVATURE
    % =====================================================================

    denominator = ...
        r .* ...
        (l1 + l2 + l3);


    if any( ...
            abs(denominator(:)) < eps)

        error( ...
            'Zero denominator while calculating curvature.');

    end


    kappa = ...
        2 .* ...
        sqrt(differentialTerm) ./ ...
        denominator;


    %% ====================================================================
    % BENDING DIRECTION
    % =====================================================================

    bx = ...
        l2 + ...
        l3 - ...
        2.*l1;


    by = ...
        sqrt(3) .* ...
        (l3-l2);


    phi = ...
        atan2( ...
            by, ...
            bx);


    %% ====================================================================
    % STRAIGHT CASE
    % =====================================================================

    kappaTolerance = ...
        1e-10;


    straightMask = ...
        abs(kappa) < ...
        kappaTolerance;


    phi(straightMask) = ...
        0;


    %% ====================================================================
    % ANGLE RANGE
    % =====================================================================

    phi = ...
        mod( ...
            phi, ...
            2*pi);

end


%% ========================================================================
% HELPER FUNCTION 4
%
% CONSTANT-CURVATURE FORWARD KINEMATICS
% ========================================================================

function T = ...
    continuum_fk_arc( ...
        s, ...
        kappa, ...
        phi, ...
        ksi)


    %% ====================================================================
    % DEFAULT ksi
    % =====================================================================

    if nargin < 4 || ...
       isempty(ksi)

        ksi = ...
            1;

    end


    %% ====================================================================
    % BENDING ANGLE
    % =====================================================================

    theta = ...
        ksi * ...
        s * ...
        kappa;


    %% ====================================================================
    % FRAME CONVENTION
    % =====================================================================
    %
    % Keep your current +pi/2 correction.

    phi_fk = ...
        phi + ...
        pi;


    Cphi = ...
        cos(phi_fk);


    Sphi = ...
        sin(phi_fk);


    Ctheta = ...
        cos(theta);


    Stheta = ...
        sin(theta);


    %% ====================================================================
    % ROTATION
    % =====================================================================

    R11 = ...
        Cphi^2*Ctheta + ...
        Sphi^2;


    R12 = ...
        Cphi*Sphi * ...
        (Ctheta-1);


    R13 = ...
        Cphi*Stheta;


    R21 = ...
        R12;


    R22 = ...
        Sphi^2*Ctheta + ...
        Cphi^2;


    R23 = ...
        Sphi*Stheta;


    R31 = ...
        -R13;


    R32 = ...
        -R23;


    R33 = ...
        Ctheta;


    %% ====================================================================
    % POSITION
    % =====================================================================

    kappaTolerance = ...
        1e-10;


    if abs(kappa) > ...
            kappaTolerance


        PX = ...
            Cphi * ...
            (1-Ctheta) / ...
            kappa;


        PY = ...
            Sphi * ...
            (1-Ctheta) / ...
            kappa;


        PZ = ...
            Stheta / ...
            kappa;


    else


        PX = ...
            0;


        PY = ...
            0;


        PZ = ...
            ksi*s;


    end


    %% ====================================================================
    % HOMOGENEOUS TRANSFORMATION
    % =====================================================================

    T = [ ...
        R11, R12, R13, PX; ...
        R21, R22, R23, PY; ...
        R31, R32, R33, PZ; ...
        0,   0,   0,   1];

end