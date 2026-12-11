close all;
clear;
clc;

%% ========================================================================
% TWO-SEGMENT CONSTANT-CURVATURE MODEL USING ALL 6 RESISTANCE SENSORS
%
% SENSOR MAPPING
% -------------------------------------------------------------------------
%
% TOP SEGMENT:
%
%       R4 -> m1_top
%       R5 -> m2_top
%       R6 -> m3_top
%
% BOTTOM SEGMENT:
%
%       R1 -> m1_bottom
%       R2 -> m2_bottom
%       R3 -> m3_bottom
%
%
% PIPELINE
% -------------------------------------------------------------------------
%
% TOP:
%
%       R4,R5,R6
%           |
%           v
%       m1_top,m2_top,m3_top
%           |
%           v
%       mLength_to_skp_top
%           |
%           v
%       s_top,kappa_top,phi_top
%           |
%           v
%       T_top_segment
%
%
% BOTTOM:
%
%       R1,R2,R3
%           |
%           v
%       m1_bottom,m2_bottom,m3_bottom
%           |
%           v
%       mLength_to_skp_bottom
%           |
%           v
%       s_bottom,kappa_bottom,phi_bottom
%           |
%           v
%       T_bottom_segment
%
%
% SERIAL COMPOSITION:
%
%       T_base_top =
%
%           T_bottom_segment * T_top_segment
%
%
% CALIBRATION
% -------------------------------------------------------------------------
%
% During the pure-Z calibration experiment:
%
%       totalLength =
%
%           || p_top - p_base ||
%
% With 12 bottom folds and 11 top folds:
%
%       segmentLength =
%
%           Bottom: 12/23 * totalLength; Top: 11/23 * totalLength
%
% Therefore every resistance sensor is independently calibrated to the
% midpoint length of ITS OWN segment:
%
%       mi = ai*Ri + bi
%
%
% IMPORTANT
% -------------------------------------------------------------------------
%
% This model works DIRECTLY with midpoint lengths.
%
% There is NO conversion from:
%
%       midpoint length -> equivalent vertex cable length
%
% in the current modeling pipeline.
%
% Therefore:
%
%       R -> m -> (s,kappa,phi) -> FK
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
% FIRST calibration run:
%
%       CREATE_NEW_CALIBRATION = true;
%
%       mocap_file      = pure-Z calibration experiment
%       resistance_file = pure-Z calibration experiment
%
%
% Bending validation:
%
%       CREATE_NEW_CALIBRATION = false;
%
%       mocap_file       = bending experiment
%       resistance_file = bending experiment

CREATE_NEW_CALIBRATION = false;

flipMocap = false; % only true when mocap is pointing downwards


%% ------------------------------------------------------------------------
% CALIBRATION FILE
% -------------------------------------------------------------------------

calibration_file = ...
    "Dec10_step2_calibration.mat";


%% ------------------------------------------------------------------------
% CURRENT EXPERIMENT FILES
% -------------------------------------------------------------------------
%
% VALIDATION EXAMPLE:

mocap_file = ...
    "Dec10_mocap/Take 2026-12-10 02.53.51 PM.csv";

resistance_file = ...
    "Dec10_wheatstone/Dec10_Mocap_externalForce_1.csv";


%% ========================================================================
% ROBOT GEOMETRY
% ========================================================================
%
% rm = center -> side midpoint distance

rm = ...
    22.5018;


%% ------------------------------------------------------------------------
% RADIUS PARAMETER USED IN s/kappa MODEL
% -------------------------------------------------------------------------
%
% Current geometry:
%
%       r = 2*rm

r = ...
    1 * rm;


fprintf('\n');
fprintf('============================================================\n');
fprintf('ALL-6-SENSOR TWO-SEGMENT CONSTANT-CURVATURE MODEL\n');
fprintf('============================================================\n');

fprintf( ...
    'Midpoint radius rm : %.6f mm\n', ...
    rm);

fprintf( ...
    'Radius r           : %.6f mm\n', ...
    r);

fprintf('\n');

fprintf( ...
    'Top sensors        : R4, R5, R6\n');

fprintf( ...
    'Bottom sensors     : R1, R2, R3\n');

fprintf( ...
    'Model              : Two serial CC segments\n');

fprintf( ...
    'SKP input          : Midpoint lengths directly\n');

fprintf( ...
    'Composition        : T_bottom * T_top\n');

fprintf('============================================================\n');


%% ========================================================================
% ERROR SETTINGS
% ========================================================================

IGNORE_LAST_SECONDS_FOR_ERROR = ...
    0;


%% ========================================================================
% LOAD AND SYNCHRONIZE DATA
% ========================================================================

robotData = SynchronizedData( ...
    data_path, ...
    mocap_file, ...
    resistance_file, ...
    false, ...
    flipMocap, ...   % Force proper mocap frame orientation
    true);      % Align initial Body/Top XY to (0,0)


robotData.plotSynchronizedResistance();

%% ================================================================
% INITIAL MOCAP FRAME ORIENTATIONS
% Base, Body, Top
% ================================================================

% First synchronized sample
idx = 1;

T_base = robotData.Data.T_base(:,:,idx);
T_body = robotData.Data.T_body(:,:,idx);
T_top  = robotData.Data.T_top(:,:,idx);

% Rotation matrices in Mocap world coordinates
R_base = T_base(1:3,1:3);
R_body = T_body(1:3,1:3);
R_top  = T_top(1:3,1:3);

fprintf('\n============================================\n');
fprintf('INITIAL FRAME ORIENTATIONS (WORLD FRAME)\n');
fprintf('============================================\n');

frameNames = {'Base', 'Body', 'Top'};
rotations = {R_base, R_body, R_top};

for i = 1:3
    R = rotations{i};

    fprintf('\n%s frame:\n', frameNames{i});
    fprintf('Rotation matrix:\n');
    disp(R);

    fprintf('X axis (world): [%.4f %.4f %.4f]\n', R(:,1));
    fprintf('Y axis (world): [%.4f %.4f %.4f]\n', R(:,2));
    fprintf('Z axis (world): [%.4f %.4f %.4f]\n', R(:,3));

    fprintf('det(R) = %.6f\n', det(R));
end


%% ================================================================
% BODY AND TOP ORIENTATION RELATIVE TO BASE
% ================================================================

R_body_rel = R_base' * R_body;
R_top_rel  = R_base' * R_top;

fprintf('\n============================================\n');
fprintf('INITIAL ORIENTATIONS RELATIVE TO BASE\n');
fprintf('============================================\n');

fprintf('\nBody relative to Base:\n');
disp(R_body_rel);

fprintf('\nTop relative to Base:\n');
disp(R_top_rel);

% Rotation angle relative to Base
angle_body = acosd(max(-1, min(1, ...
    (trace(R_body_rel)-1)/2)));

angle_top = acosd(max(-1, min(1, ...
    (trace(R_top_rel)-1)/2)));

fprintf('\nBody relative rotation angle: %.3f deg\n', ...
    angle_body);

fprintf('Top relative rotation angle : %.3f deg\n', ...
    angle_top);


%% ================================================================
% VISUALIZE INITIAL BASE / BODY / TOP FRAMES
% ================================================================

figure('Color','w','Name','Initial Mocap Frames');
hold on;
grid on;
axis equal;
view(3);

T_all = {T_base, T_body, T_top};
colors = {'r','g','b'};
axisLength = 30;  % mm

for i = 1:3
    T = T_all{i};

    p = T(1:3,4);
    R = T(1:3,1:3);

    % X axis (red)
    quiver3(p(1),p(2),p(3), ...
        R(1,1)*axisLength, ...
        R(2,1)*axisLength, ...
        R(3,1)*axisLength, ...
        0,'r','LineWidth',2);

    % Y axis (green)
    quiver3(p(1),p(2),p(3), ...
        R(1,2)*axisLength, ...
        R(2,2)*axisLength, ...
        R(3,2)*axisLength, ...
        0,'g','LineWidth',2);

    % Z axis (blue)
    quiver3(p(1),p(2),p(3), ...
        R(1,3)*axisLength, ...
        R(2,3)*axisLength, ...
        R(3,3)*axisLength, ...
        0,'b','LineWidth',2);

    plot3(p(1),p(2),p(3),'ko', ...
        'MarkerFaceColor','k','MarkerSize',6);

    text(p(1),p(2),p(3)+10,frameNames{i}, ...
        'FontSize',12,'FontWeight','bold');
end

xlabel('World X (mm)');
ylabel('World Y (mm)');
zlabel('World Z (mm)');

title('Initial Base, Body, and Top Coordinate Frames');

fprintf('\n============================================\n');
fprintf('INITIAL FRAME ANALYSIS COMPLETE\n');
fprintf('============================================\n');


%% ========================================================================
% CREATE OR LOAD ALL-6-SENSOR CALIBRATION
% ========================================================================

if CREATE_NEW_CALIBRATION

    fprintf('\n');
    fprintf('============================================================\n');
    fprintf('CREATING TWO-SEGMENT CALIBRATION USING R1-R6\n');
    fprintf('============================================================\n');


    fitResult = ...
        OrigamiKinematics_phiPrime.calibrateAllSixSensorsToSegmentLength( ...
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


    fitResult.radius = ...
        r;


    fitResult.top_sensors = ...
        'R4, R5, R6';


    fitResult.bottom_sensors = ...
        'R1, R2, R3';


    fitResult.body_model = ...
        'two serial constant-curvature segments';


    fitResult.skp_input = ...
        'resistance-derived midpoint lengths directly';


    fitResult.composition = ...
        'T_base_top = T_bottom * T_top';


    %% --------------------------------------------------------------------
    % Save
    % ---------------------------------------------------------------------

    save( ...
        calibration_file, ...
        'fitResult');


    fprintf('\n');

    fprintf( ...
        'Two-segment calibration saved to:\n%s\n', ...
        calibration_file);

else

    fprintf('\n');
    fprintf('============================================================\n');
    fprintf('LOADING TWO-SEGMENT R1-R6 CALIBRATION\n');
    fprintf('============================================================\n');


    if ~isfile(calibration_file)

        error( ...
            ['Cannot find calibration file:\n\n' ...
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
fprintf('R1-R6 -> SEGMENT MIDPOINT LENGTH\n');
fprintf('============================================================\n');


for i = 1:6

    sensorName = ...
        sprintf( ...
            'R%d', ...
            i);


    p = ...
        fitResult.(sensorName).p;


    if i <= 3

        segmentName = ...
            'BOTTOM';

        localIndex = ...
            i;

    else

        segmentName = ...
            'TOP';

        localIndex = ...
            i - 3;

    end


    fprintf( ...
        'R%d -> m%d_%s = %.10f * R%d %+.10f mm', ...
        i, ...
        localIndex, ...
        lower(segmentName), ...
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


R1 = ...
    robotData.Data.Resistances.R1(:);

R2 = ...
    robotData.Data.Resistances.R2(:);

R3 = ...
    robotData.Data.Resistances.R3(:);

R4 = ...
    robotData.Data.Resistances.R4(:);

R5 = ...
    robotData.Data.Resistances.R5(:);

R6 = ...
    robotData.Data.Resistances.R6(:);


numSamples = ...
    length(t);


%% ========================================================================
% CHECK DATA LENGTH
% ========================================================================

if length(R1) ~= numSamples || ...
   length(R2) ~= numSamples || ...
   length(R3) ~= numSamples || ...
   length(R4) ~= numSamples || ...
   length(R5) ~= numSamples || ...
   length(R6) ~= numSamples

    error( ...
        'R1-R6 length does not match synchronized time.');

end


%% ========================================================================
% STEP 1
%
% RESISTANCE -> MIDPOINT LENGTH
% ========================================================================
%
% TOP:
%
%       R4 -> m1_top
%       R5 -> m2_top
%       R6 -> m3_top
%
% BOTTOM:
%
%       R1 -> m1_bottom
%       R2 -> m2_bottom
%       R3 -> m3_bottom
% ========================================================================

m1_top = ...
    polyval( ...
        fitResult.R4.p, ...
        R4);


m2_top = ...
    polyval( ...
        fitResult.R5.p, ...
        R5);


m3_top = ...
    polyval( ...
        fitResult.R6.p, ...
        R6);


m1_bottom = ...
    polyval( ...
        fitResult.R1.p, ...
        R1);


m2_bottom = ...
    polyval( ...
        fitResult.R2.p, ...
        R2);


m3_bottom = ...
    polyval( ...
        fitResult.R3.p, ...
        R3);


%% ========================================================================
% STEP 2
%
% MIDPOINT LENGTH -> s, kappa, phi
% ========================================================================
%
% IMPORTANT:
%
% There is NO vertex cable length calculation anymore.
%
%
% TOP:
%
%       m1_top,m2_top,m3_top
%
%                   |
%                   v
%
%       OrigamiKinematics.mLength_to_skp_top(...)
%
%                   |
%                   v
%
%       s_top,kappa_top,phi_top
%
%
% BOTTOM:
%
%       m1_bottom,m2_bottom,m3_bottom
%
%                   |
%                   v
%
%       OrigamiKinematics.mLength_to_skp_bottom(...)
%
%                   |
%                   v
%
%       s_bottom,kappa_bottom,phi_bottom
%
%
% s and kappa use the same equations for both segments.
%
% phi uses a different equation for each segment.
% ========================================================================


%% ------------------------------------------------------------------------
% TOP SEGMENT
% -------------------------------------------------------------------------

[s_top, ...
 kappa_top, ...
 phi_top] = ...
    OrigamiKinematics_phiPrime.mLength_to_skp_top( ...
        m1_top, ...
        m2_top, ...
        m3_top, ...
        r);

phi_top =  phi_top + 0 * pi; % add pi/2, if mocap is going downwards
%% ------------------------------------------------------------------------
% BOTTOM SEGMENT
% -------------------------------------------------------------------------

[s_bottom, ...
 kappa_bottom, ...
 phi_bottom] = ...
    OrigamiKinematics_phiPrime.mLength_to_skp_bottom( ...
        m1_bottom, ...
        m2_bottom, ...
        m3_bottom, ...
        r);

phi_bottom =  phi_bottom + 0 * pi; % add pi/2, if mocap is going downwards
%% ========================================================================
% DISPLAY MIDPOINT LENGTH AND CONFIGURATION PARAMETER RANGES
% ========================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf('TOP SEGMENT FROM R4-R6\n');
fprintf('============================================================\n');


fprintf( ...
    'm1_top       : %.4f -> %.4f mm\n', ...
    min(m1_top), ...
    max(m1_top));

fprintf( ...
    'm2_top       : %.4f -> %.4f mm\n', ...
    min(m2_top), ...
    max(m2_top));

fprintf( ...
    'm3_top       : %.4f -> %.4f mm\n', ...
    min(m3_top), ...
    max(m3_top));


fprintf('\n');


fprintf( ...
    's_top        : %.4f -> %.4f mm\n', ...
    min(s_top), ...
    max(s_top));

fprintf( ...
    'kappa_top    : %.8f -> %.8f 1/mm\n', ...
    min(kappa_top), ...
    max(kappa_top));

fprintf( ...
    'phi_top      : %.4f -> %.4f deg\n', ...
    min(rad2deg(phi_top)), ...
    max(rad2deg(phi_top)));


fprintf('\n');
fprintf('============================================================\n');
fprintf('BOTTOM SEGMENT FROM R1-R3\n');
fprintf('============================================================\n');


fprintf( ...
    'm1_bottom    : %.4f -> %.4f mm\n', ...
    min(m1_bottom), ...
    max(m1_bottom));

fprintf( ...
    'm2_bottom    : %.4f -> %.4f mm\n', ...
    min(m2_bottom), ...
    max(m2_bottom));

fprintf( ...
    'm3_bottom    : %.4f -> %.4f mm\n', ...
    min(m3_bottom), ...
    max(m3_bottom));


fprintf('\n');


fprintf( ...
    's_bottom     : %.4f -> %.4f mm\n', ...
    min(s_bottom), ...
    max(s_bottom));

fprintf( ...
    'kappa_bottom : %.8f -> %.8f 1/mm\n', ...
    min(kappa_bottom), ...
    max(kappa_bottom));

fprintf( ...
    'phi_bottom   : %.4f -> %.4f deg\n', ...
    min(rad2deg(phi_bottom)), ...
    max(rad2deg(phi_bottom)));


fprintf('============================================================\n');


%% ========================================================================
% PREALLOCATE TWO-SEGMENT FK
% ========================================================================

T_bottom_predicted = ...
    zeros(4,4,numSamples);


T_top_segment_predicted = ...
    zeros(4,4,numSamples);


T_top_predicted = ...
    zeros(4,4,numSamples);


p_body_predicted = ...
    zeros(numSamples,3);


p_top_predicted = ...
    zeros(numSamples,3);


%% ========================================================================
% STEP 3
%
% TWO-SEGMENT SERIAL FORWARD KINEMATICS
% ========================================================================
%
%       T_bottom =
%
%           FK(s_bottom,kappa_bottom,phi_bottom)
%
%
%       T_top_segment =
%
%           FK(s_top,kappa_top,phi_top)
%
%
%       T_base_top =
%
%           T_bottom * T_top_segment
%
% ========================================================================

for i = 1:numSamples


    %% --------------------------------------------------------------------
    % Bottom segment
    % ---------------------------------------------------------------------

    T_bottom_i = ...
        OrigamiKinematics_phiPrime.continuum_fk_arc( ...
            s_bottom(i), ...
            kappa_bottom(i), ...
            phi_bottom(i), ...
            1);


    %% --------------------------------------------------------------------
    % Top segment relative to bottom tip
    % ---------------------------------------------------------------------

    T_top_segment_i = ...
        OrigamiKinematics_phiPrime.continuum_fk_arc( ...
            s_top(i), ...
            kappa_top(i), ...
            phi_top(i), ...
            1);


    %% --------------------------------------------------------------------
    % Serial composition
    % ---------------------------------------------------------------------

    T_total_i = ...
        T_bottom_i * ...
        T_top_segment_i;


    %% --------------------------------------------------------------------
    % Save
    % ---------------------------------------------------------------------

    T_bottom_predicted(:,:,i) = ...
        T_bottom_i;


    T_top_segment_predicted(:,:,i) = ...
        T_top_segment_i;


    T_top_predicted(:,:,i) = ...
        T_total_i;


    p_body_predicted(i,:) = ...
        T_bottom_i(1:3,4)';


    p_top_predicted(i,:) = ...
        T_total_i(1:3,4)';


end


%% ========================================================================
% GET MOCAP TRANSFORMS
% ========================================================================

T_base_mocap = ...
    robotData.Data.T_base;


T_body_mocap = ...
    robotData.Data.T_body;


T_top_mocap = ...
    robotData.Data.T_top;


if size(T_base_mocap,3) ~= numSamples

    error( ...
        'Mocap Base transform length does not match synchronized time.');

end


if size(T_body_mocap,3) ~= numSamples

    error( ...
        'Mocap Body transform length does not match synchronized time.');

end


if size(T_top_mocap,3) ~= numSamples

    error( ...
        'Mocap Top transform length does not match synchronized time.');

end


%% ========================================================================
% MOCAP BODY AND TOP IN CORRECTED ROBOT BASE FRAME
% ========================================================================
% SynchronizedData may apply a common world-frame rotation to all three
% bodies. That rotation cancels in inv(T_base)*T_top. Therefore we also
% calibrate the BASE-LOCAL axes used for comparison with positive-Z FK.
%
% A 180-degree rotation about Base-local X changes (x,y,z)->(x,-y,-z).
% This is a proper rotation (determinant +1), NOT a Z-only reflection.
% ========================================================================

T_body_relative_mocap = zeros(4,4,numSamples);
T_top_relative_mocap  = zeros(4,4,numSamples);
p_body_mocap = zeros(numSamples,3);
p_top_mocap  = zeros(numSamples,3);

R_base_local_flip = diag([1, -1, -1]);
T_base_local_flip = eye(4);
T_base_local_flip(1:3,1:3) = R_base_local_flip;

% Decide once from the initial synchronized sample, then apply consistently
% to the whole recording. This is separate from the GLOBAL world flip.
T_top_initial_uncorrected = T_base_mocap(:,:,1) \ T_top_mocap(:,:,1);
applyBaseLocalFlip = T_top_initial_uncorrected(3,4) < 0;

fprintf('\n============================================================\n');
fprintf('MOCAP BASE-LOCAL COORDINATE CORRECTION\n');
fprintf('============================================================\n');
fprintf('Initial Top relative Z before correction: %.4f mm\n', ...
    T_top_initial_uncorrected(3,4));
fprintf('Base-local 180-degree X flip applied: %d\n', applyBaseLocalFlip);
fprintf('det(R_base_local_flip) = %.1f\n', det(R_base_local_flip));

for i = 1:numSamples
    % Raw relative poses (a common world rotation cancels here)
    T_body_relative_i = T_base_mocap(:,:,i) \ T_body_mocap(:,:,i);
    T_top_relative_i  = T_base_mocap(:,:,i) \ T_top_mocap(:,:,i);

    % Re-express both relative poses in the same corrected Base-local axes
    if applyBaseLocalFlip
        T_body_relative_i = T_base_local_flip \ T_body_relative_i;
        T_top_relative_i  = T_base_local_flip \ T_top_relative_i;
    end

    T_body_relative_mocap(:,:,i) = T_body_relative_i;
    T_top_relative_mocap(:,:,i)  = T_top_relative_i;
    p_body_mocap(i,:) = T_body_relative_i(1:3,4)';
    p_top_mocap(i,:)  = T_top_relative_i(1:3,4)';

    % Mirror XY trajectory across X axis only when flipMocap is enabled.
    % This changes Y -> -Y and leaves X and Z unchanged.
    if flipMocap
        p_body_mocap(i,2) = -p_body_mocap(i,2);
        p_top_mocap(i,2)  = -p_top_mocap(i,2);
    end
end

fprintf('Initial corrected Body XYZ: [%.3f, %.3f, %.3f] mm\n', ...
    p_body_mocap(1,1), p_body_mocap(1,2), p_body_mocap(1,3));
fprintf('Initial corrected Top  XYZ: [%.3f, %.3f, %.3f] mm\n', ...
    p_top_mocap(1,1), p_top_mocap(1,2), p_top_mocap(1,3));
fprintf('============================================================\n');

%% ========================================================================
% POSITION ERRORS
% ========================================================================

body_position_error_vector = ...
    p_body_predicted - ...
    p_body_mocap;


body_position_error = ...
    vecnorm( ...
        body_position_error_vector, ...
        2, ...
        2);


top_position_error_vector = ...
    p_top_predicted - ...
    p_top_mocap;


top_position_error = ...
    vecnorm( ...
        top_position_error_vector, ...
        2, ...
        2);


%% ========================================================================
% ERROR MASK
% ========================================================================

if IGNORE_LAST_SECONDS_FOR_ERROR < 0

    error( ...
        'IGNORE_LAST_SECONDS_FOR_ERROR cannot be negative.');

end


if IGNORE_LAST_SECONDS_FOR_ERROR > 0 && ...
   t(end) - t(1) <= IGNORE_LAST_SECONDS_FOR_ERROR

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
    all(isfinite(top_position_error_vector),2) & ...
    isfinite(top_position_error) & ...
    all(isfinite(body_position_error_vector),2) & ...
    isfinite(body_position_error);


if ~any(errorMask)

    error( ...
        'No valid samples remain for error calculation.');

end


%% ========================================================================
% DATA USED FOR ERROR METRICS
% ========================================================================

t_error_eval = ...
    t(errorMask);


top_error_vector_eval = ...
    top_position_error_vector(errorMask,:);


top_error_eval = ...
    top_position_error(errorMask);


body_error_vector_eval = ...
    body_position_error_vector(errorMask,:);


body_error_eval = ...
    body_position_error(errorMask);


%% ========================================================================
% TOP ERROR METRICS
% ========================================================================

TOP_RMSE_3D = ...
    sqrt( ...
        mean( ...
            top_error_eval.^2, ...
            'omitnan'));


TOP_MAE_3D = ...
    mean( ...
        top_error_eval, ...
        'omitnan');


TOP_meanErrorXYZ = ...
    mean( ...
        abs(top_error_vector_eval), ...
        1, ...
        'omitnan');


TOP_RMSE_XYZ = ...
    sqrt( ...
        mean( ...
            top_error_vector_eval.^2, ...
            1, ...
            'omitnan'));


%% ========================================================================
% BODY ERROR METRICS
% ========================================================================

BODY_RMSE_3D = ...
    sqrt( ...
        mean( ...
            body_error_eval.^2, ...
            'omitnan'));


BODY_MAE_3D = ...
    mean( ...
        body_error_eval, ...
        'omitnan');


BODY_meanErrorXYZ = ...
    mean( ...
        abs(body_error_vector_eval), ...
        1, ...
        'omitnan');


BODY_RMSE_XYZ = ...
    sqrt( ...
        mean( ...
            body_error_vector_eval.^2, ...
            1, ...
            'omitnan'));


%% ========================================================================
% DISPLAY ERROR RESULTS
% ========================================================================

fprintf('\n');
fprintf('============================================================\n');
fprintf('ALL-6-SENSOR TWO-SEGMENT MODEL vs MOCAP\n');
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
fprintf('---------------- TOP / END EFFECTOR ----------------\n');


fprintf( ...
    '3D RMSE               : %.6f mm\n', ...
    TOP_RMSE_3D);


fprintf( ...
    '3D MAE                : %.6f mm\n', ...
    TOP_MAE_3D);


fprintf( ...
    'Mean |X error|        : %.6f mm\n', ...
    TOP_meanErrorXYZ(1));


fprintf( ...
    'Mean |Y error|        : %.6f mm\n', ...
    TOP_meanErrorXYZ(2));


fprintf( ...
    'Mean |Z error|        : %.6f mm\n', ...
    TOP_meanErrorXYZ(3));


fprintf( ...
    'X RMSE                : %.6f mm\n', ...
    TOP_RMSE_XYZ(1));


fprintf( ...
    'Y RMSE                : %.6f mm\n', ...
    TOP_RMSE_XYZ(2));


fprintf( ...
    'Z RMSE                : %.6f mm\n', ...
    TOP_RMSE_XYZ(3));


fprintf('\n');
fprintf('---------------- BODY / INTERFACE ------------------\n');


fprintf( ...
    '3D RMSE               : %.6f mm\n', ...
    BODY_RMSE_3D);


fprintf( ...
    '3D MAE                : %.6f mm\n', ...
    BODY_MAE_3D);


fprintf( ...
    'Mean |X error|        : %.6f mm\n', ...
    BODY_meanErrorXYZ(1));


fprintf( ...
    'Mean |Y error|        : %.6f mm\n', ...
    BODY_meanErrorXYZ(2));


fprintf( ...
    'Mean |Z error|        : %.6f mm\n', ...
    BODY_meanErrorXYZ(3));


fprintf( ...
    'X RMSE                : %.6f mm\n', ...
    BODY_RMSE_XYZ(1));


fprintf( ...
    'Y RMSE                : %.6f mm\n', ...
    BODY_RMSE_XYZ(2));


fprintf( ...
    'Z RMSE                : %.6f mm\n', ...
    BODY_RMSE_XYZ(3));


fprintf('============================================================\n');


%% ========================================================================
% FIGURE 1
%
% 3D TWO-SEGMENT FK vs MOCAP
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','All 6 Sensors Two Segment FK vs Mocap');


ax = axes;

axis(ax,'equal');

hold(ax,'on');


%% ------------------------------------------------------------------------
% Mocap Top
% -------------------------------------------------------------------------

plot3( ...
    ax, ...
    p_top_mocap(:,1), ...
    p_top_mocap(:,2), ...
    p_top_mocap(:,3), ...
    'LineWidth',2, ...
    'DisplayName','Mocap Top');


%% ------------------------------------------------------------------------
% Predicted Top
% -------------------------------------------------------------------------

plot3( ...
    ax, ...
    p_top_predicted(:,1), ...
    p_top_predicted(:,2), ...
    p_top_predicted(:,3), ...
    '-', ...
    'LineWidth',1, ...
    'DisplayName','R1-R6 FK Top');


%% ------------------------------------------------------------------------
% Mocap Body
% -------------------------------------------------------------------------

plot3( ...
    ax, ...
    p_body_mocap(:,1), ...
    p_body_mocap(:,2), ...
    p_body_mocap(:,3), ...
    'LineWidth',1.5, ...
    'DisplayName','Mocap Body');


%% ------------------------------------------------------------------------
% Predicted Body
% -------------------------------------------------------------------------

plot3( ...
    ax, ...
    p_body_predicted(:,1), ...
    p_body_predicted(:,2), ...
    p_body_predicted(:,3), ...
    '-', ...
    'LineWidth',1, ...
    'DisplayName','R1-R3 FK Body');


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
set(gca, 'fontName', 'CMU Serif', 'fontSize', 11)


title( ...
    ax, ...
    sprintf( ...
        ['All-6-Sensor Two-Segment Model | ' ...
         'Top RMSE = %.3f mm'], ...
        TOP_RMSE_3D));


legend( ...
    ax, ...
    'Location','best');


view(ax,3);


%% ========================================================================
% FIGURE 2 - BODY XYZ COMPARISON
% ========================================================================

figure('Color','w','Name','Body XYZ vs Mocap');

tlBody = tiledlayout(3,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

title(tlBody,'Bottom Segment FK vs Mocap: Body (R1-R3)');

axisNames = {'X','Y','Z'};
axBody = gobjects(3,1);

for coord = 1:3

    axBody(coord) = nexttile(tlBody,coord);

    plot(axBody(coord),t,p_body_mocap(:,coord), ...
        'LineWidth',1.5, ...
        'DisplayName','Mocap');

    hold(axBody(coord),'on');

    plot(axBody(coord),t,p_body_predicted(:,coord), ...
        'LineWidth',1.3, ...
        'DisplayName','FK');

    xline(axBody(coord),error_cutoff_time,'k--', ...
        'HandleVisibility','off');

    grid(axBody(coord),'on');

    ylabel(axBody(coord), ...
        sprintf('%s (mm)',axisNames{coord}));

    title(axBody(coord), ...
        sprintf('Body %s | RMSE = %.3f mm', ...
        axisNames{coord},BODY_RMSE_XYZ(coord)));

    if coord == 1
        legend(axBody(coord),'Location','best');
    end

    if coord == 3
        xlabel(axBody(coord),'Relative Time (s)');
    end

end

linkaxes(axBody,'x');


%% ========================================================================
% FIGURE 3 - TOP XYZ COMPARISON
% ========================================================================

figure('Color','w','Name','Top XYZ vs Mocap');

tlTop = tiledlayout(3,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

title(tlTop,'Top Segment FK vs Mocap: Top (R4-R6)');

axTop = gobjects(3,1);

for coord = 1:3

    axTop(coord) = nexttile(tlTop,coord);

    plot(axTop(coord),t,p_top_mocap(:,coord), ...
        'LineWidth',1.5, ...
        'DisplayName','Mocap');

    hold(axTop(coord),'on');

    plot(axTop(coord),t,p_top_predicted(:,coord), ...
        'LineWidth',1.3, ...
        'DisplayName','FK');

    xline(axTop(coord),error_cutoff_time,'k--', ...
        'HandleVisibility','off');

    grid(axTop(coord),'on');

    ylabel(axTop(coord), ...
        sprintf('%s (mm)',axisNames{coord}));

    title(axTop(coord), ...
        sprintf('Top %s | RMSE = %.3f mm', ...
        axisNames{coord},TOP_RMSE_XYZ(coord)));

    if coord == 1
        legend(axTop(coord),'Location','best');
    end

    if coord == 3
        xlabel(axTop(coord),'Relative Time (s)');
    end

end

linkaxes(axTop,'x');

%% ========================================================================
% FIGURE 4
%
% POSITION ERROR
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','Two Segment Position Error');


plot( ...
    t, ...
    top_position_error, ...
    'LineWidth',1.5, ...
    'DisplayName','Top error');


hold on;


plot( ...
    t, ...
    body_position_error, ...
    'LineWidth',1.5, ...
    'DisplayName','Body error');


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
        ['Two-Segment Position Error | ' ...
         'Top RMSE = %.3f mm | Body RMSE = %.3f mm'], ...
        TOP_RMSE_3D, ...
        BODY_RMSE_3D));


legend('Location','best');


%% ========================================================================
% FIGURE 5
%
% MIDPOINT LENGTHS
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','Two Segment Midpoint Lengths');


tlM = tiledlayout( ...
    2, ...
    1, ...
    'TileSpacing','compact', ...
    'Padding','compact');


title( ...
    tlM, ...
    'Resistance-Derived Midpoint Lengths');


%% ------------------------------------------------------------------------
% Top
% -------------------------------------------------------------------------

axMT = ...
    nexttile(tlM,1);


plot( ...
    axMT, ...
    t, ...
    [ ...
        m1_top, ...
        m2_top, ...
        m3_top ...
    ], ...
    'LineWidth',1.3);


grid(axMT,'on');


ylabel(axMT,'m (mm)');


title( ...
    axMT, ...
    'Top Segment Midpoint Lengths from R4-R6');


legend( ...
    axMT, ...
    { ...
        'm1 top - R4', ...
        'm2 top - R5', ...
        'm3 top - R6' ...
    }, ...
    'Location','best');


%% ------------------------------------------------------------------------
% Bottom
% -------------------------------------------------------------------------

axMB = ...
    nexttile(tlM,2);


plot( ...
    axMB, ...
    t, ...
    [ ...
        m1_bottom, ...
        m2_bottom, ...
        m3_bottom ...
    ], ...
    'LineWidth',1.3);


grid(axMB,'on');


xlabel(axMB,'Relative Time (s)');
ylabel(axMB,'m (mm)');


title( ...
    axMB, ...
    'Bottom Segment Midpoint Lengths from R1-R3');


legend( ...
    axMB, ...
    { ...
        'm1 bottom - R1', ...
        'm2 bottom - R2', ...
        'm3 bottom - R3' ...
    }, ...
    'Location','best');


linkaxes( ...
    [axMT,axMB], ...
    'x');


%% ========================================================================
% FIGURE 6
%
% s, kappa, phi FOR BOTH SEGMENTS
% ========================================================================

figure( ...
    'Color','w', ...
    'Name','Two Segment Configuration Parameters');


tlSKP = tiledlayout( ...
    3, ...
    1, ...
    'TileSpacing','compact', ...
    'Padding','compact');


title( ...
    tlSKP, ...
    'Top and Bottom Constant-Curvature Parameters');


%% ------------------------------------------------------------------------
% s
% -------------------------------------------------------------------------

axS = ...
    nexttile(tlSKP,1);


plot( ...
    axS, ...
    t, ...
    s_top, ...
    'LineWidth',1.5, ...
    'DisplayName','Top');


hold(axS,'on');


plot( ...
    axS, ...
    t, ...
    s_bottom, ...
    'LineWidth',1.5, ...
    'DisplayName','Bottom');


grid(axS,'on');


ylabel(axS,'s (mm)');


title(axS,'Arc Length');


legend( ...
    axS, ...
    'Location','best');


%% ------------------------------------------------------------------------
% kappa
% -------------------------------------------------------------------------

axK = ...
    nexttile(tlSKP,2);


plot( ...
    axK, ...
    t, ...
    kappa_top, ...
    'LineWidth',1.5, ...
    'DisplayName','Top');


hold(axK,'on');


plot( ...
    axK, ...
    t, ...
    kappa_bottom, ...
    'LineWidth',1.5, ...
    'DisplayName','Bottom');


grid(axK,'on');


ylabel(axK,'\kappa (1/mm)');


title(axK,'Curvature');


legend( ...
    axK, ...
    'Location','best');


%% ------------------------------------------------------------------------
% phi
% -------------------------------------------------------------------------

axPhi = ...
    nexttile(tlSKP,3);


plot( ...
    axPhi, ...
    t, ...
    rad2deg(phi_top), ...
    'LineWidth',1.5, ...
    'DisplayName','Top');


hold(axPhi,'on');


plot( ...
    axPhi, ...
    t, ...
    rad2deg(phi_bottom), ...
    'LineWidth',1.5, ...
    'DisplayName','Bottom');


grid(axPhi,'on');


xlabel(axPhi,'Relative Time (s)');
ylabel(axPhi,'\phi (deg)');


title(axPhi,'Bending Direction');


legend( ...
    axPhi, ...
    'Location','best');


linkaxes( ...
    [axS,axK,axPhi], ...
    'x');


%% ========================================================================
% FIGURE - TOP VIEW (XY PLANE): TOP MOCAP VS TOP FK
% ========================================================================

figure('Color','w', ...
       'Name','Top View - XY Trajectory Comparison');

hold on;
grid on;
axis equal;

% Top Mocap trajectory
plot(p_top_mocap(:,1), ...
     p_top_mocap(:,2), ...
     'LineWidth',1.2, ...
     'DisplayName','Top Mocap');

% Top FK predicted trajectory
plot(p_top_predicted(:,1), ...
     p_top_predicted(:,2), ...
     'LineWidth',1.2, ...
     'DisplayName','Top FK (R1-R6)');


% % Robot base
% plot(0,0,'k+', ...
%      'MarkerSize',12, ...
%      'LineWidth',2, ...
%      'DisplayName','Robot Base');

xlabel('X (mm)');
ylabel('Y (mm)');

title('Top Trajectory Comparison - XY Plane');

legend('Location','best');

set(gca,'FontName','CMU Serif','FontSize',11);

% Explicitly use the XY top view
view(2);



%% ========================================================================
% FIGURE 8 - |Delta R/R0| VS MOCAP TIP-TO-BASE Z DISTANCE
% YYAXIS with interactive checkboxes
% ========================================================================

fig = figure( ...
    'Color','w', ...
    'Name','Resistance vs Mocap Z Distance', ...
    'Position',[200 200 1100 600]);

ax = axes('Parent',fig, ...
    'Position',[0.10 0.14 0.70 0.76]);

hold(ax,'on');
grid(ax,'on');

% Resistance data - absolute value only
R_all = abs([R1(:), R2(:), R3(:), R4(:), R5(:), R6(:)]);

colors = lines(6);
hR = gobjects(6,1);

% LEFT Y-AXIS: |Delta R/R0|
yyaxis(ax,'left');

for i = 1:6
    hR(i) = plot(ax,t,R_all(:,i), ...
        '-', ...
        'Color',colors(i,:), ...
        'LineWidth',1.3, ...
        'DisplayName',sprintf('R%d',i));
end

ylabel(ax,'|\Delta R/R_0|','Interpreter','tex');
ax.YAxis(1).Color = 'k';

% RIGHT Y-AXIS: Mocap tip-to-base Z
yyaxis(ax,'right');

mocap_z = p_top_mocap(:,3);

hZ = plot(ax,t,mocap_z, ...
    'k-', ...
    'LineWidth',2.2, ...
    'DisplayName','Mocap Z');

ylabel(ax,'Mocap Tip-to-Base Z (mm)');
ax.YAxis(2).Color = 'k';

% Figure formatting
xlabel(ax,'Relative Time (s)');
title(ax,'Resistance vs Mocap Tip-to-Base Z Distance');

xlim(ax,[t(1),t(end)]);
set(ax,'FontName','CMU Serif','FontSize',11);

% Checkbox panel
panel = uipanel( ...
    'Parent',fig, ...
    'Title','Show / Hide', ...
    'FontSize',11, ...
    'Units','normalized', ...
    'Position',[0.83 0.30 0.15 0.55]);

% R1-R6 checkboxes
for i = 1:6
    thisLine = hR(i);

    uicontrol( ...
        'Parent',panel, ...
        'Style','checkbox', ...
        'String',sprintf('R%d',i), ...
        'Units','normalized', ...
        'Position',[0.12,0.88-(i-1)*0.12,0.8,0.10], ...
        'Value',1, ...
        'FontSize',11, ...
        'Callback',@(src,~) set(thisLine, ...
            'Visible',matlab.lang.OnOffSwitchState(logical(src.Value))));
end

% Mocap Z checkbox
uicontrol( ...
    'Parent',panel, ...
    'Style','checkbox', ...
    'String','Mocap Z', ...
    'Units','normalized', ...
    'Position',[0.12 0.06 0.85 0.10], ...
    'Value',1, ...
    'FontSize',11, ...
    'Callback',@(src,~) set(hZ, ...
        'Visible',matlab.lang.OnOffSwitchState(logical(src.Value))));

legend(ax,[hR;hZ],'Location','best');

