function [ ...
    time_sync, ...
    T_base_sync, ...
    T_body_sync, ...
    T_top_sync, ...
    R_sync, ...
    cable_length_sync, ...
    t0_mocap] = ...
    syncRobotData( ...
    mocapFile, ...
    wheatstoneFile, ...
    t0Plot, ...
    t0_mocap, ...
    animation)

% ================================================================
% SYNCROBOTDATA
% ================================================================
%
% Synchronizes:
%
%   1. Mocap Base transformation matrix
%   2. Mocap Body transformation matrix
%   3. Mocap Top transformation matrix
%   4. Resistance sensors R1-R6
%   5. Cable lengths l1-l3
%
% Also:
%
%   - Automatically corrects Body and Top XY position offsets
%     relative to Base at synchronized time t = 0.
%
%   - Optionally displays a synchronized animation.
%
% INPUTS:
%
%   mocapFile
%   wheatstoneFile
%
%   t0Plot:
%       'on'  -> show Base-to-Top distance and ask for t0_mocap
%       'off' -> use supplied t0_mocap
%
%   t0_mocap:
%       required when t0Plot = 'off'
%
%   animation:
%       'off' -> default, no animation
%       'on'  -> show synchronized animation
%
% EXAMPLES:
%
%   No animation:
%
%   [time_sync,T_base_sync,T_body_sync,T_top_sync,...
%    R_sync,cable_length_sync,t0_mocap] = ...
%       syncRobotData( ...
%           mocapFile, ...
%           wheatstoneFile, ...
%           'off', ...
%           11.65);
%
%
%   With animation:
%
%   [time_sync,T_base_sync,T_body_sync,T_top_sync,...
%    R_sync,cable_length_sync,t0_mocap] = ...
%       syncRobotData( ...
%           mocapFile, ...
%           wheatstoneFile, ...
%           'off', ...
%           11.65, ...
%           'on');
%
% ================================================================



%% ================================================================
% 0. SETTINGS
% ================================================================

fs_mocap = 240;

maxInterpolationFrames = 5;

maxAllowedGap = ...
    maxInterpolationFrames / fs_mocap;



%% ================================================================
% 1. CHECK INPUTS
% ================================================================

if nargin < 3

    error( ...
        ['Not enough inputs.\n\n' ...
         'With t0 plot:\n' ...
         'syncRobotData(mocapFile,wheatstoneFile,''on'')\n\n' ...
         'Without t0 plot:\n' ...
         'syncRobotData(mocapFile,wheatstoneFile,''off'',t0_mocap)']);

end


t0Plot = ...
    lower(string(t0Plot));


if t0Plot ~= "on" && t0Plot ~= "off"

    error( ...
        't0Plot must be either ''on'' or ''off''.');

end


if t0Plot == "off"

    if nargin < 4 || isempty(t0_mocap)

        error( ...
            ['When t0Plot = ''off'', ' ...
             'you must provide t0_mocap as the fourth input.']);

    end

end


% ------------------------------------------------
% Animation is optional and defaults to OFF
% ------------------------------------------------

if nargin < 5 || isempty(animation)

    animation = 'off';

end


animation = ...
    lower(string(animation));


if animation ~= "on" && animation ~= "off"

    error( ...
        'animation must be either ''on'' or ''off''.');

end



%% ================================================================
% 2. LOAD WHEATSTONE DATA
% ================================================================

data_Wheatstone = ...
    readtable(wheatstoneFile);



%% ================================================================
% 3. EXTRACT WHEATSTONE TIME
% ================================================================

tR = ...
    data_Wheatstone.time_sec;

tR = ...
    tR(:);



%% ================================================================
% 4. EXTRACT RESISTANCE DATA
% ================================================================

R1 = data_Wheatstone.arduino_f1;
R2 = data_Wheatstone.arduino_f2;
R3 = data_Wheatstone.arduino_f3;
R4 = data_Wheatstone.arduino_f4;
R5 = data_Wheatstone.arduino_f5;
R6 = data_Wheatstone.arduino_f6;


R1 = R1(:);
R2 = R2(:);
R3 = R3(:);
R4 = R4(:);
R5 = R5(:);
R6 = R6(:);



%% ================================================================
% 5. EXTRACT CABLE LENGTHS
% ================================================================

l1 = data_Wheatstone.l1;
l2 = data_Wheatstone.l2;
l3 = data_Wheatstone.l3;


l1 = l1(:);
l2 = l2(:);
l3 = l3(:);



%% ================================================================
% 6. LOAD MOCAP DATA
% ================================================================

opts = ...
    detectImportOptions(mocapFile);

opts.VariableNamesLine = 7;

opts.DataLines = [8, Inf];


data_mocap = ...
    readtable( ...
        mocapFile, ...
        opts);



%% ================================================================
% 7. KEEP ONLY VALID REQUIRED MOCAP ROWS
% ================================================================
%
% Do NOT globally use rmmissing(data_mocap), because unrelated
% missing Motive marker columns could remove otherwise valid
% Base / Body / Top rigid-body frames.
%
% Required columns:
%
% BASE
%   Quaternion XYZ : 3:5
%   Quaternion W   : 6
%   Position XYZ   : 7:9
%
% BODY
%   Quaternion XYZ : 10:12
%   Quaternion W   : 13
%   Position XYZ   : 14:16
%
% TOP
%   Quaternion XYZ : 17:19
%   Quaternion W   : 20
%   Position XYZ   : 21:23
%
% ================================================================

requiredNumeric = ...
    data_mocap{:,3:23};


validRequiredRows = ...
    all( ...
        isfinite(requiredNumeric), ...
        2) ...
    & isfinite(data_mocap.Time_Seconds_);


numRemovedMocap = ...
    sum(~validRequiredRows);


data_mocap = ...
    data_mocap(validRequiredRows,:);


numFrames = ...
    height(data_mocap);


if numFrames < 2

    error( ...
        'Not enough valid Mocap frames remain.');

end


fprintf('\n');
fprintf('========================================\n');
fprintf('MOCAP DATA\n');
fprintf('========================================\n');

fprintf( ...
    'Valid Mocap frames   : %d\n', ...
    numFrames);

fprintf( ...
    'Removed Mocap frames : %d\n', ...
    numRemovedMocap);



%% ================================================================
% 8. EXTRACT MOCAP TIME
% ================================================================

time_mocap = ...
    data_mocap.Time_Seconds_;

time_mocap = ...
    time_mocap(:);



%% ================================================================
% 9. BUILD ORIGINAL TRANSFORMATION MATRICES
% ================================================================
%
% Motive quaternion:
%
%       [X Y Z W]
%
% MATLAB quat2rotm:
%
%       [W X Y Z]
%
% ================================================================

T_base_original = ...
    zeros(4,4,numFrames);

T_body_original = ...
    zeros(4,4,numFrames);

T_top_original = ...
    zeros(4,4,numFrames);


for i = 1:numFrames


    % ------------------------------------------------------------
    % BASE
    % ------------------------------------------------------------

    q_base = [ ...
        data_mocap{i,6}, ...
        data_mocap{i,3:5}];


    q_base = ...
        q_base / norm(q_base);


    p_base = ...
        data_mocap{i,7:9}';


    T_base_original(:,:,i) = [ ...
        quat2rotm(q_base), ...
        p_base;
        0 0 0 1];



    % ------------------------------------------------------------
    % BODY
    % ------------------------------------------------------------

    q_body = [ ...
        data_mocap{i,13}, ...
        data_mocap{i,10:12}];


    q_body = ...
        q_body / norm(q_body);


    p_body = ...
        data_mocap{i,14:16}';


    T_body_original(:,:,i) = [ ...
        quat2rotm(q_body), ...
        p_body;
        0 0 0 1];



    % ------------------------------------------------------------
    % TOP
    % ------------------------------------------------------------

    q_top = [ ...
        data_mocap{i,20}, ...
        data_mocap{i,17:19}];


    q_top = ...
        q_top / norm(q_top);


    p_top = ...
        data_mocap{i,21:23}';


    T_top_original(:,:,i) = [ ...
        quat2rotm(q_top), ...
        p_top;
        0 0 0 1];

end



%% ================================================================
% 10. EXTRACT ORIGINAL POSITIONS
% ================================================================

p_base_all = ...
    squeeze( ...
        T_base_original(1:3,4,:))';


p_body_all = ...
    squeeze( ...
        T_body_original(1:3,4,:))';


p_top_all = ...
    squeeze( ...
        T_top_original(1:3,4,:))';



%% ================================================================
% 11. CALCULATE BASE-TO-TOP DISTANCE
% ================================================================

distance_base_top = ...
    vecnorm( ...
        p_top_all - p_base_all, ...
        2, ...
        2);



%% ================================================================
% 12. DETERMINE t0_mocap
% ================================================================

if t0Plot == "on"


    figDistance = ...
        figure( ...
            'Color','w', ...
            'Name','Base-to-Top Distance');


    plot( ...
        time_mocap, ...
        distance_base_top, ...
        'LineWidth',1.5);


    grid on;

    xlabel('Time (s)');

    ylabel('Base-Top Distance (mm)');

    title( ...
        ['Base-to-Top Distance - ' ...
         'Determine t0_{mocap}']);


    [minDistance,minDistanceIdx] = ...
        min(distance_base_top);


    minDistanceTime = ...
        time_mocap(minDistanceIdx);


    fprintf('\n');
    fprintf('========================================\n');
    fprintf('SELECT t0 MOCAP\n');
    fprintf('========================================\n');


    fprintf( ...
        'Mocap time range          : %.6f -> %.6f s\n', ...
        time_mocap(1), ...
        time_mocap(end));


    fprintf( ...
        'Minimum Base-Top distance : %.6f mm\n', ...
        minDistance);


    fprintf( ...
        'Time of minimum distance  : %.6f s\n', ...
        minDistanceTime);


    fprintf('\n');

    fprintf( ...
        ['Inspect the Base-to-Top Distance figure.\n' ...
         'Determine the desired t0_mocap.\n\n']);


    drawnow;


    t0_mocap = ...
        input( ...
            'Enter t0_mocap from the figure (seconds): ');


    if isempty(t0_mocap) || ...
       ~isnumeric(t0_mocap) || ...
       ~isscalar(t0_mocap) || ...
       ~isfinite(t0_mocap)

        error( ...
            't0_mocap must be a finite numeric scalar.');

    end


    if t0_mocap < min(time_mocap) || ...
       t0_mocap > max(time_mocap)

        error( ...
            ['Selected t0_mocap = %.6f s is outside ' ...
             'the Mocap time range %.6f -> %.6f s.'], ...
            t0_mocap, ...
            min(time_mocap), ...
            max(time_mocap));

    end


    if ishandle(figDistance)

        figure(figDistance);

        hold on;


        xline( ...
            t0_mocap, ...
            'r--', ...
            sprintf( ...
                't_0 = %.3f s', ...
                t0_mocap), ...
            'LineWidth',2);

    end


    fprintf('\n');

    fprintf( ...
        'Selected t0_mocap = %.6f s\n', ...
        t0_mocap);

    fprintf('========================================\n');


else


    if ~isnumeric(t0_mocap) || ...
       ~isscalar(t0_mocap) || ...
       ~isfinite(t0_mocap)

        error( ...
            't0_mocap must be a finite numeric scalar.');

    end


    if t0_mocap < min(time_mocap) || ...
       t0_mocap > max(time_mocap)

        error( ...
            ['Provided t0_mocap = %.6f s is outside ' ...
             'the Mocap time range %.6f -> %.6f s.'], ...
            t0_mocap, ...
            min(time_mocap), ...
            max(time_mocap));

    end


    fprintf('\n');
    fprintf('========================================\n');
    fprintf('MANUAL t0 MOCAP\n');
    fprintf('========================================\n');

    fprintf( ...
        't0_mocap = %.6f s\n', ...
        t0_mocap);

end



%% ================================================================
% 13. AUTOMATIC BODY / TOP XY CENTER CORRECTION
% ================================================================
%
% At synchronized t = 0:
%
%       Body X,Y = Base X,Y
%       Top  X,Y = Base X,Y
%
% Only X/Y translation is corrected.
%
% Z is NOT changed.
% Rotation is NOT changed.
% Base is NOT changed.
%
% ================================================================


% ------------------------------------------------------------
% Find Mocap sample closest to t0_mocap
% ------------------------------------------------------------

[~,idx_t0] = ...
    min( ...
        abs(time_mocap - t0_mocap));


actual_t0_sample = ...
    time_mocap(idx_t0);


t0_sample_error = ...
    actual_t0_sample - t0_mocap;



% ------------------------------------------------------------
% Positions at t0
% ------------------------------------------------------------

p_base_t0 = ...
    T_base_original(1:3,4,idx_t0);


p_body_t0 = ...
    T_body_original(1:3,4,idx_t0);


p_top_t0 = ...
    T_top_original(1:3,4,idx_t0);



% ------------------------------------------------------------
% Calculate XY offsets
% ------------------------------------------------------------

body_xy_offset = ...
    p_body_t0(1:2) ...
    - p_base_t0(1:2);


top_xy_offset = ...
    p_top_t0(1:2) ...
    - p_base_t0(1:2);



% ------------------------------------------------------------
% Correction vectors
% ------------------------------------------------------------

body_xyz_correction = [ ...
    -body_xy_offset(1);
    -body_xy_offset(2);
    0];


top_xyz_correction = [ ...
    -top_xy_offset(1);
    -top_xy_offset(2);
    0];



% ------------------------------------------------------------
% Print correction information
% ------------------------------------------------------------

fprintf('\n');
fprintf('========================================\n');
fprintf('AUTOMATIC BODY / TOP XY CORRECTION\n');
fprintf('========================================\n');


fprintf( ...
    'Requested t0_mocap        : %.6f s\n', ...
    t0_mocap);


fprintf( ...
    'Nearest Mocap sample time : %.6f s\n', ...
    actual_t0_sample);


fprintf( ...
    'Nearest sample difference : %.6f s\n', ...
    t0_sample_error);


fprintf('\n');

fprintf('Before correction at t = 0:\n');


fprintf( ...
    'Base XY : [%10.4f, %10.4f] mm\n', ...
    p_base_t0(1), ...
    p_base_t0(2));


fprintf( ...
    'Body XY : [%10.4f, %10.4f] mm\n', ...
    p_body_t0(1), ...
    p_body_t0(2));


fprintf( ...
    'Top  XY : [%10.4f, %10.4f] mm\n', ...
    p_top_t0(1), ...
    p_top_t0(2));


fprintf('\n');

fprintf('Automatically measured offsets:\n');


fprintf( ...
    'Body - Base: dX = %10.4f mm, dY = %10.4f mm\n', ...
    body_xy_offset(1), ...
    body_xy_offset(2));


fprintf( ...
    'Top  - Base: dX = %10.4f mm, dY = %10.4f mm\n', ...
    top_xy_offset(1), ...
    top_xy_offset(2));


fprintf('\n');

fprintf('Applied corrections:\n');


fprintf( ...
    'Body: dX = %10.4f mm, dY = %10.4f mm\n', ...
    body_xyz_correction(1), ...
    body_xyz_correction(2));


fprintf( ...
    'Top : dX = %10.4f mm, dY = %10.4f mm\n', ...
    top_xyz_correction(1), ...
    top_xyz_correction(2));



% ------------------------------------------------------------
% Apply correction to every Mocap frame
% ------------------------------------------------------------

for i = 1:numFrames

    T_body_original(1:3,4,i) = ...
        T_body_original(1:3,4,i) ...
        + body_xyz_correction;


    T_top_original(1:3,4,i) = ...
        T_top_original(1:3,4,i) ...
        + top_xyz_correction;

end



% ------------------------------------------------------------
% Re-extract corrected positions
% ------------------------------------------------------------

p_base_all = ...
    squeeze( ...
        T_base_original(1:3,4,:))';


p_body_all = ...
    squeeze( ...
        T_body_original(1:3,4,:))';


p_top_all = ...
    squeeze( ...
        T_top_original(1:3,4,:))';



% ------------------------------------------------------------
% Verify correction
% ------------------------------------------------------------

p_base_t0_corrected = ...
    T_base_original(1:3,4,idx_t0);


p_body_t0_corrected = ...
    T_body_original(1:3,4,idx_t0);


p_top_t0_corrected = ...
    T_top_original(1:3,4,idx_t0);


body_xy_residual = ...
    p_body_t0_corrected(1:2) ...
    - p_base_t0_corrected(1:2);


top_xy_residual = ...
    p_top_t0_corrected(1:2) ...
    - p_base_t0_corrected(1:2);


fprintf('\n');

fprintf('After correction at t = 0:\n');


fprintf( ...
    'Base XY : [%10.4f, %10.4f] mm\n', ...
    p_base_t0_corrected(1), ...
    p_base_t0_corrected(2));


fprintf( ...
    'Body XY : [%10.4f, %10.4f] mm\n', ...
    p_body_t0_corrected(1), ...
    p_body_t0_corrected(2));


fprintf( ...
    'Top  XY : [%10.4f, %10.4f] mm\n', ...
    p_top_t0_corrected(1), ...
    p_top_t0_corrected(2));


fprintf('\n');


fprintf( ...
    'Body residual XY norm : %.12f mm\n', ...
    norm(body_xy_residual));


fprintf( ...
    'Top residual XY norm  : %.12f mm\n', ...
    norm(top_xy_residual));


fprintf('========================================\n');



%% ================================================================
% 14. DETERMINE WHEATSTONE t0
% ================================================================

validCableIndices = ...
    find( ...
        isfinite(l1));


if isempty(validCableIndices)

    error( ...
        'No valid l1 samples were found.');

end


wheatstoneStartIdx = ...
    validCableIndices(1);


t0_wheatstone = ...
    tR(wheatstoneStartIdx);


fprintf('\n');
fprintf('========================================\n');
fprintf('WHEATSTONE START\n');
fprintf('========================================\n');


fprintf( ...
    'First valid l1 index : %d\n', ...
    wheatstoneStartIdx);


fprintf( ...
    't0_wheatstone       : %.6f s\n', ...
    t0_wheatstone);



%% ================================================================
% 15. CREATE RELATIVE TIME
% ================================================================

t_mocap_rel = ...
    time_mocap ...
    - t0_mocap;


t_wheat_rel = ...
    tR ...
    - t0_wheatstone;



%% ================================================================
% 16. CHECK MOCAP TIMESTAMPS
% ================================================================

dt_mocap = ...
    diff(t_mocap_rel);


expectedDt = ...
    1 / fs_mocap;


if any(dt_mocap <= 0)

    error( ...
        ['Mocap timestamps are not strictly increasing. ' ...
         'Cannot safely synchronize data.']);

end


largeGapIdx = ...
    find( ...
        dt_mocap > maxAllowedGap);


fprintf('\n');
fprintf('========================================\n');
fprintf('MOCAP TIMESTAMP CHECK\n');
fprintf('========================================\n');


fprintf( ...
    'Expected dt          : %.8f s\n', ...
    expectedDt);


fprintf( ...
    'Minimum dt           : %.8f s\n', ...
    min(dt_mocap));


fprintf( ...
    'Maximum dt           : %.8f s\n', ...
    max(dt_mocap));


fprintf( ...
    'Mean dt              : %.8f s\n', ...
    mean(dt_mocap));


fprintf( ...
    'Median dt            : %.8f s\n', ...
    median(dt_mocap));


fprintf( ...
    'Maximum allowed gap  : %.8f s\n', ...
    maxAllowedGap);


fprintf( ...
    'Number of large gaps : %d\n', ...
    length(largeGapIdx));



%% ================================================================
% 17. FIND COMMON TIME RANGE
% ================================================================

mocap_t_min = ...
    min(t_mocap_rel);


mocap_t_max = ...
    max(t_mocap_rel);


wheat_t_min = ...
    min(t_wheat_rel);


wheat_t_max = ...
    max(t_wheat_rel);


commonStart = ...
    max([ ...
        0, ...
        mocap_t_min, ...
        wheat_t_min]);


commonEnd = ...
    min([ ...
        mocap_t_max, ...
        wheat_t_max]);


if commonEnd <= commonStart

    error( ...
        ['Mocap and Wheatstone data do not have ' ...
         'a valid overlapping time range after t0.']);

end


fprintf('\n');
fprintf('========================================\n');
fprintf('COMMON TIME RANGE\n');
fprintf('========================================\n');


fprintf( ...
    'Mocap relative time      : %.6f -> %.6f s\n', ...
    mocap_t_min, ...
    mocap_t_max);


fprintf( ...
    'Wheatstone relative time : %.6f -> %.6f s\n', ...
    wheat_t_min, ...
    wheat_t_max);


fprintf( ...
    'Common synchronized time : %.6f -> %.6f s\n', ...
    commonStart, ...
    commonEnd);



%% ================================================================
% 18. CREATE INITIAL SYNCHRONIZATION TARGET
% ================================================================
%
% Wheatstone timestamps are used as the final synchronization
% timeline.
%
% ================================================================

initialMask = ...
    (t_wheat_rel >= commonStart) ...
    & ...
    (t_wheat_rel <= commonEnd);


time_target_original = ...
    t_wheat_rel(initialMask);


wheatstoneIndicesOriginal = ...
    find(initialMask);


numTargetOriginal = ...
    length(time_target_original);


if numTargetOriginal == 0

    error( ...
        'No synchronization target samples were found.');

end



%% ================================================================
% 19. GAP-SAFE TARGET SELECTION
% ================================================================

safeTarget = ...
    false(numTargetOriginal,1);


for k = 1:numTargetOriginal


    tk = ...
        time_target_original(k);


    i1 = ...
        find( ...
            t_mocap_rel <= tk, ...
            1, ...
            'last');


    i2 = ...
        find( ...
            t_mocap_rel >= tk, ...
            1, ...
            'first');


    if isempty(i1) || isempty(i2)

        continue;

    end


    if i1 == i2

        safeTarget(k) = true;

        continue;

    end


    localGap = ...
        t_mocap_rel(i2) ...
        - t_mocap_rel(i1);


    if localGap <= maxAllowedGap

        safeTarget(k) = true;

    end

end



%% ================================================================
% 20. FINAL SYNCHRONIZED TIME
% ================================================================

time_sync = ...
    time_target_original(safeTarget);


time_sync = ...
    time_sync(:);


wheatstoneIndices = ...
    wheatstoneIndicesOriginal(safeTarget);


numSync = ...
    length(time_sync);


numRejected = ...
    numTargetOriginal ...
    - numSync;


if numSync == 0

    error( ...
        ['No synchronized samples remain after ' ...
         'the Mocap gap check.']);

end


fprintf('\n');
fprintf('========================================\n');
fprintf('GAP-SAFE SYNCHRONIZATION\n');
fprintf('========================================\n');


fprintf( ...
    'Initial target samples : %d\n', ...
    numTargetOriginal);


fprintf( ...
    'Accepted samples       : %d\n', ...
    numSync);


fprintf( ...
    'Rejected samples       : %d\n', ...
    numRejected);


fprintf( ...
    'Final time range       : %.6f -> %.6f s\n', ...
    time_sync(1), ...
    time_sync(end));



%% ================================================================
% 21. INTERPOLATE MOCAP POSITIONS
% ================================================================

p_base_sync = ...
    interp1( ...
        t_mocap_rel, ...
        p_base_all, ...
        time_sync, ...
        'linear');


p_body_sync = ...
    interp1( ...
        t_mocap_rel, ...
        p_body_all, ...
        time_sync, ...
        'linear');


p_top_sync = ...
    interp1( ...
        t_mocap_rel, ...
        p_top_all, ...
        time_sync, ...
        'linear');



%% ================================================================
% 22. EXTRACT ORIGINAL ROTATION QUATERNIONS
% ================================================================

q_base_all = ...
    zeros(numFrames,4);


q_body_all = ...
    zeros(numFrames,4);


q_top_all = ...
    zeros(numFrames,4);


for i = 1:numFrames


    q_base_all(i,:) = ...
        rotm2quat( ...
            T_base_original(1:3,1:3,i));


    q_body_all(i,:) = ...
        rotm2quat( ...
            T_body_original(1:3,1:3,i));


    q_top_all(i,:) = ...
        rotm2quat( ...
            T_top_original(1:3,1:3,i));

end



%% ================================================================
% 23. FIX QUATERNION SIGN CONTINUITY
% ================================================================

for i = 2:numFrames


    if dot( ...
            q_base_all(i-1,:), ...
            q_base_all(i,:)) < 0

        q_base_all(i,:) = ...
            -q_base_all(i,:);

    end


    if dot( ...
            q_body_all(i-1,:), ...
            q_body_all(i,:)) < 0

        q_body_all(i,:) = ...
            -q_body_all(i,:);

    end


    if dot( ...
            q_top_all(i-1,:), ...
            q_top_all(i,:)) < 0

        q_top_all(i,:) = ...
            -q_top_all(i,:);

    end

end



%% ================================================================
% 24. CONVERT TO MATLAB QUATERNION OBJECTS
% ================================================================

q_base_object = ...
    quaternion(q_base_all);


q_body_object = ...
    quaternion(q_body_all);


q_top_object = ...
    quaternion(q_top_all);



%% ================================================================
% 25. SLERP ORIENTATION
% ================================================================

q_base_sync = ...
    interp1( ...
        t_mocap_rel, ...
        q_base_object, ...
        time_sync, ...
        'slerp-short');


q_body_sync = ...
    interp1( ...
        t_mocap_rel, ...
        q_body_object, ...
        time_sync, ...
        'slerp-short');


q_top_sync = ...
    interp1( ...
        t_mocap_rel, ...
        q_top_object, ...
        time_sync, ...
        'slerp-short');



%% ================================================================
% 26. BUILD FINAL SYNCHRONIZED TRANSFORMATION MATRICES
% ================================================================

T_base_sync = ...
    zeros(4,4,numSync);


T_body_sync = ...
    zeros(4,4,numSync);


T_top_sync = ...
    zeros(4,4,numSync);


for k = 1:numSync


    % ------------------------------------------------------------
    % BASE
    % ------------------------------------------------------------

    q = ...
        compact( ...
            q_base_sync(k));


    R = ...
        quat2rotm(q);


    T_base_sync(:,:,k) = [ ...
        R, ...
        p_base_sync(k,:)';
        0 0 0 1];



    % ------------------------------------------------------------
    % BODY
    % ------------------------------------------------------------

    q = ...
        compact( ...
            q_body_sync(k));


    R = ...
        quat2rotm(q);


    T_body_sync(:,:,k) = [ ...
        R, ...
        p_body_sync(k,:)';
        0 0 0 1];



    % ------------------------------------------------------------
    % TOP
    % ------------------------------------------------------------

    q = ...
        compact( ...
            q_top_sync(k));


    R = ...
        quat2rotm(q);


    T_top_sync(:,:,k) = [ ...
        R, ...
        p_top_sync(k,:)';
        0 0 0 1];

end



%% ================================================================
% 27. SYNCHRONIZED RESISTANCES
% ================================================================
%
% Resistance processing:
%
%       R_sync = -abs(R - R_initial)
%
% ================================================================

R1temp = ...
    R1(wheatstoneIndices);


R1_sync = ...
    -abs( ...
        R1temp - R1temp(1));


R2temp = ...
    R2(wheatstoneIndices);


R2_sync = ...
    -abs( ...
        R2temp - R2temp(1));


R3temp = ...
    R3(wheatstoneIndices);


R3_sync = ...
    -abs( ...
        R3temp - R3temp(1));


R4temp = ...
    R4(wheatstoneIndices);


R4_sync = ...
    -abs( ...
        R4temp - R4temp(1));


R5temp = ...
    R5(wheatstoneIndices);


R5_sync = ...
    -abs( ...
        R5temp - R5temp(1));


R6temp = ...
    R6(wheatstoneIndices);


R6_sync = ...
    -abs( ...
        R6temp - R6temp(1));


R_sync = [ ...
    R1_sync, ...
    R2_sync, ...
    R3_sync, ...
    R4_sync, ...
    R5_sync, ...
    R6_sync];



%% ================================================================
% 28. SYNCHRONIZED CABLE LENGTHS
% ================================================================

cable_length_sync = [ ...
    l1(wheatstoneIndices), ...
    l2(wheatstoneIndices), ...
    l3(wheatstoneIndices)];



%% ================================================================
% 29. VERIFY SYNCHRONIZATION LENGTHS
% ================================================================

if size(T_base_sync,3) ~= numSync

    error( ...
        'T_base_sync length mismatch.');

end


if size(T_body_sync,3) ~= numSync

    error( ...
        'T_body_sync length mismatch.');

end


if size(T_top_sync,3) ~= numSync

    error( ...
        'T_top_sync length mismatch.');

end


if size(R_sync,1) ~= numSync

    error( ...
        'R_sync length mismatch.');

end


if size(cable_length_sync,1) ~= numSync

    error( ...
        'cable_length_sync length mismatch.');

end



%% ================================================================
% 30. CHECK FOR INVALID FINAL OUTPUTS
% ================================================================

numNaN_R = ...
    sum( ...
        any( ...
            ~isfinite(R_sync), ...
            2));


numNaN_cable = ...
    sum( ...
        any( ...
            ~isfinite(cable_length_sync), ...
            2));


if numNaN_R > 0

    warning( ...
        '%d synchronized samples contain invalid resistance values.', ...
        numNaN_R);

end


if numNaN_cable > 0

    warning( ...
        '%d synchronized samples contain invalid cable lengths.', ...
        numNaN_cable);

end



%% ================================================================
% 31. FINAL SUMMARY
% ================================================================

fprintf('\n');
fprintf('========================================\n');
fprintf('SYNCROBOTDATA COMPLETE\n');
fprintf('========================================\n');


fprintf( ...
    't0_mocap               : %.6f s\n', ...
    t0_mocap);


fprintf( ...
    't0_wheatstone          : %.6f s\n', ...
    t0_wheatstone);


fprintf('\n');


fprintf( ...
    'Body XY correction     : [%+.4f, %+.4f] mm\n', ...
    body_xyz_correction(1), ...
    body_xyz_correction(2));


fprintf( ...
    'Top XY correction      : [%+.4f, %+.4f] mm\n', ...
    top_xyz_correction(1), ...
    top_xyz_correction(2));


fprintf('\n');


fprintf( ...
    'Maximum Mocap dt       : %.8f s\n', ...
    max(dt_mocap));


fprintf( ...
    'Large Mocap gaps       : %d\n', ...
    length(largeGapIdx));


fprintf( ...
    'Rejected target points : %d\n', ...
    numRejected);


fprintf('\n');


fprintf( ...
    'time_sync              : %d x 1\n', ...
    length(time_sync));


fprintf( ...
    'T_base_sync            : 4 x 4 x %d\n', ...
    size(T_base_sync,3));


fprintf( ...
    'T_body_sync            : 4 x 4 x %d\n', ...
    size(T_body_sync,3));


fprintf( ...
    'T_top_sync             : 4 x 4 x %d\n', ...
    size(T_top_sync,3));


fprintf( ...
    'R_sync                 : %d x %d\n', ...
    size(R_sync,1), ...
    size(R_sync,2));


fprintf( ...
    'cable_length_sync      : %d x %d\n', ...
    size(cable_length_sync,1), ...
    size(cable_length_sync,2));


fprintf( ...
    'Animation              : %s\n', ...
    animation);


fprintf('========================================\n');



%% ================================================================
% 32. OPTIONAL SYNCHRONIZED ANIMATION
% ================================================================
%
% Default:
%
%       animation = 'off'
%
% To show:
%
%       animation = 'on'
%
%
% LEFT:
%
%       Base trajectory = BLACK
%       Body trajectory = BLUE
%       Top trajectory  = RED
%
%       X axis = RED
%       Y axis = GREEN
%       Z axis = BLUE
%
%       Current synchronized time is shown in the subplot title.
%
%
% RIGHT:
%
%       R1-R6 synchronized resistance
%
% ================================================================

if animation == "on"


    %% ------------------------------------------------------------
    % ANIMATION SETTINGS
    % ------------------------------------------------------------

    animationStep = 2;

    playbackSpeed = 2;

    axisLen = 30;


    R_plot = ...
        R_sync;


    resistanceLabel = ...
        '\Delta Resistance';



    %% ------------------------------------------------------------
    % PREPARE ANIMATION DATA
    % ------------------------------------------------------------

    numAnimationFrames = ...
        length(time_sync);


    p_base_animation = ...
        squeeze( ...
            T_base_sync(1:3,4,:))';


    p_body_animation = ...
        squeeze( ...
            T_body_sync(1:3,4,:))';


    p_top_animation = ...
        squeeze( ...
            T_top_sync(1:3,4,:))';



    %% ------------------------------------------------------------
    % CREATE FIGURE
    % ------------------------------------------------------------

    figAnimation = ...
        figure( ...
            'Color','w', ...
            'Name','Synchronized Robot Animation', ...
            'Position',[100 100 1500 650]);



    %% ============================================================
    % LEFT SUBPLOT — MOCAP
    % ============================================================

    ax1 = ...
        subplot(1,2,1);


    hold(ax1,'on');

    grid(ax1,'on');

    view(ax1,3);


    xlabel( ...
        ax1, ...
        'X (mm)');


    ylabel( ...
        ax1, ...
        'Y (mm)');


    zlabel( ...
        ax1, ...
        'Z (mm)');



    %% ------------------------------------------------------------
    % SUBPLOT TITLE
    %
    % Current synchronized time will be updated here during
    % animation instead of displaying floating text in the plot.
    % ------------------------------------------------------------

    hMocapTitle = ...
        title( ...
            ax1, ...
            sprintf( ...
                'Mocap Motion - t = %.3f s', ...
                time_sync(1)));



    %% ------------------------------------------------------------
    % COMPLETE TRAJECTORIES
    %
    % Base = BLACK
    % Body = BLUE
    % Top  = RED
    % ------------------------------------------------------------

    plot3( ...
        ax1, ...
        p_base_animation(:,1), ...
        p_base_animation(:,2), ...
        p_base_animation(:,3), ...
        'k-', ...
        'LineWidth',1.2);


    plot3( ...
        ax1, ...
        p_body_animation(:,1), ...
        p_body_animation(:,2), ...
        p_body_animation(:,3), ...
        'b-', ...
        'LineWidth',1.2);


    plot3( ...
        ax1, ...
        p_top_animation(:,1), ...
        p_top_animation(:,2), ...
        p_top_animation(:,3), ...
        'r-', ...
        'LineWidth',1.5);



    %% ------------------------------------------------------------
    % SET 3D AXIS RANGE
    % ------------------------------------------------------------

    allAnimationPositions = [ ...
        p_base_animation;
        p_body_animation;
        p_top_animation];


    xyzMinAnimation = ...
        min( ...
            allAnimationPositions, ...
            [], ...
            1);


    xyzMaxAnimation = ...
        max( ...
            allAnimationPositions, ...
            [], ...
            1);


    centerXYZAnimation = ...
        ( ...
            xyzMinAnimation ...
            + xyzMaxAnimation) ...
        / 2;


    maxAnimationRange = ...
        max( ...
            xyzMaxAnimation ...
            - xyzMinAnimation);


    halfAnimationRange = ...
        maxAnimationRange/2 ...
        + axisLen*1.5;


    xlim( ...
        ax1, ...
        [ ...
            centerXYZAnimation(1)-halfAnimationRange, ...
            centerXYZAnimation(1)+halfAnimationRange]);


    ylim( ...
        ax1, ...
        [ ...
            centerXYZAnimation(2)-halfAnimationRange, ...
            centerXYZAnimation(2)+halfAnimationRange]);


    zlim( ...
        ax1, ...
        [ ...
            centerXYZAnimation(3)-halfAnimationRange, ...
            centerXYZAnimation(3)+halfAnimationRange]);


    daspect( ...
        ax1, ...
        [1 1 1]);


    pbaspect( ...
        ax1, ...
        [1 1 1]);



    %% ------------------------------------------------------------
    % MOVING ROBOT POINTS
    %
    % Base = BLACK
    % Body = BLUE
    % Top  = RED
    % ------------------------------------------------------------

    hBase = ...
        plot3( ...
            ax1, ...
            NaN,NaN,NaN, ...
            'ko', ...
            'MarkerSize',8, ...
            'MarkerFaceColor','k');


    hBody = ...
        plot3( ...
            ax1, ...
            NaN,NaN,NaN, ...
            'bo', ...
            'MarkerSize',8, ...
            'MarkerFaceColor','b');


    hTop = ...
        plot3( ...
            ax1, ...
            NaN,NaN,NaN, ...
            'ro', ...
            'MarkerSize',8, ...
            'MarkerFaceColor','r');



    %% ------------------------------------------------------------
    % BASE COORDINATE FRAME
    %
    % X = RED
    % Y = GREEN
    % Z = BLUE
    % ------------------------------------------------------------

    hBaseX = ...
        quiver3( ...
            ax1, ...
            0,0,0, ...
            0,0,0, ...
            0, ...
            'r', ...
            'LineWidth',2);


    hBaseY = ...
        quiver3( ...
            ax1, ...
            0,0,0, ...
            0,0,0, ...
            0, ...
            'g', ...
            'LineWidth',2);


    hBaseZ = ...
        quiver3( ...
            ax1, ...
            0,0,0, ...
            0,0,0, ...
            0, ...
            'b', ...
            'LineWidth',2);



    %% ------------------------------------------------------------
    % BODY COORDINATE FRAME
    %
    % X = RED
    % Y = GREEN
    % Z = BLUE
    % ------------------------------------------------------------

    hBodyX = ...
        quiver3( ...
            ax1, ...
            0,0,0, ...
            0,0,0, ...
            0, ...
            'r', ...
            'LineWidth',2);


    hBodyY = ...
        quiver3( ...
            ax1, ...
            0,0,0, ...
            0,0,0, ...
            0, ...
            'g', ...
            'LineWidth',2);


    hBodyZ = ...
        quiver3( ...
            ax1, ...
            0,0,0, ...
            0,0,0, ...
            0, ...
            'b', ...
            'LineWidth',2);



    %% ------------------------------------------------------------
    % TOP COORDINATE FRAME
    %
    % X = RED
    % Y = GREEN
    % Z = BLUE
    % ------------------------------------------------------------

    hTopX = ...
        quiver3( ...
            ax1, ...
            0,0,0, ...
            0,0,0, ...
            0, ...
            'r', ...
            'LineWidth',2);


    hTopY = ...
        quiver3( ...
            ax1, ...
            0,0,0, ...
            0,0,0, ...
            0, ...
            'g', ...
            'LineWidth',2);


    hTopZ = ...
        quiver3( ...
            ax1, ...
            0,0,0, ...
            0,0,0, ...
            0, ...
            'b', ...
            'LineWidth',2);



    %% ------------------------------------------------------------
    % ROBOT CONNECTION LINES
    % ------------------------------------------------------------

    hBaseBody = ...
        plot3( ...
            ax1, ...
            [NaN NaN], ...
            [NaN NaN], ...
            [NaN NaN], ...
            'k--', ...
            'LineWidth',1.5);


    hBodyTop = ...
        plot3( ...
            ax1, ...
            [NaN NaN], ...
            [NaN NaN], ...
            [NaN NaN], ...
            'k--', ...
            'LineWidth',1.5);



    %% ============================================================
    % RIGHT SUBPLOT — RESISTANCE
    % ============================================================

    ax2 = ...
        subplot(1,2,2);


    hold(ax2,'on');

    grid(ax2,'on');


    hResistanceLines = ...
        gobjects(6,1);


    for j = 1:6

        hResistanceLines(j) = ...
            plot( ...
                ax2, ...
                time_sync, ...
                R_plot(:,j), ...
                'LineWidth',1.2);

    end


    xlabel( ...
        ax2, ...
        'Synchronized Time (s)');


    ylabel( ...
        ax2, ...
        resistanceLabel);


    title( ...
        ax2, ...
        'Synchronized Resistance');


    legend( ...
        ax2, ...
        {'R1','R2','R3','R4','R5','R6'}, ...
        'Location','best', ...
        'NumColumns',5);


    xlim( ...
        ax2, ...
        [ ...
            time_sync(1), ...
            time_sync(end)]);



    %% ------------------------------------------------------------
    % CURRENT TIME LINE
    % ------------------------------------------------------------

    hCurrentTime = ...
        xline( ...
            ax2, ...
            time_sync(1), ...
            'k--', ...
            'LineWidth',2);



    %% ------------------------------------------------------------
    % CURRENT RESISTANCE POINTS
    % ------------------------------------------------------------

    hR = ...
        gobjects(6,1);


    for j = 1:6


        currentColor = ...
            hResistanceLines(j).Color;


        hR(j) = ...
            plot( ...
                ax2, ...
                time_sync(1), ...
                R_plot(1,j), ...
                'o', ...
                'MarkerSize',7, ...
                'Color',currentColor, ...
                'MarkerFaceColor',currentColor);

    end



    %% ============================================================
    % ANIMATION LOOP
    % ============================================================

    for k = ...
            1:animationStep:numAnimationFrames


        %% --------------------------------------------------------
        % Stop if figure is closed
        % --------------------------------------------------------

        if ~ishandle(figAnimation)

            break;

        end



        %% --------------------------------------------------------
        % Current transforms
        % --------------------------------------------------------

        Tb = ...
            T_base_sync(:,:,k);


        Tm = ...
            T_body_sync(:,:,k);


        Tt = ...
            T_top_sync(:,:,k);



        %% --------------------------------------------------------
        % Positions
        % --------------------------------------------------------

        pb = ...
            Tb(1:3,4);


        pm = ...
            Tm(1:3,4);


        pt = ...
            Tt(1:3,4);



        %% --------------------------------------------------------
        % Rotations
        % --------------------------------------------------------

        Rb = ...
            Tb(1:3,1:3);


        Rm = ...
            Tm(1:3,1:3);


        Rt = ...
            Tt(1:3,1:3);



        %% --------------------------------------------------------
        % Update Base point
        % --------------------------------------------------------

        set( ...
            hBase, ...
            'XData',pb(1), ...
            'YData',pb(2), ...
            'ZData',pb(3));



        %% --------------------------------------------------------
        % Update Body point
        % --------------------------------------------------------

        set( ...
            hBody, ...
            'XData',pm(1), ...
            'YData',pm(2), ...
            'ZData',pm(3));



        %% --------------------------------------------------------
        % Update Top point
        % --------------------------------------------------------

        set( ...
            hTop, ...
            'XData',pt(1), ...
            'YData',pt(2), ...
            'ZData',pt(3));



        %% --------------------------------------------------------
        % Base coordinate frame
        % --------------------------------------------------------

        baseX = ...
            axisLen * Rb(:,1);


        baseY = ...
            axisLen * Rb(:,2);


        baseZ = ...
            axisLen * Rb(:,3);


        set( ...
            hBaseX, ...
            'XData',pb(1), ...
            'YData',pb(2), ...
            'ZData',pb(3), ...
            'UData',baseX(1), ...
            'VData',baseX(2), ...
            'WData',baseX(3));


        set( ...
            hBaseY, ...
            'XData',pb(1), ...
            'YData',pb(2), ...
            'ZData',pb(3), ...
            'UData',baseY(1), ...
            'VData',baseY(2), ...
            'WData',baseY(3));


        set( ...
            hBaseZ, ...
            'XData',pb(1), ...
            'YData',pb(2), ...
            'ZData',pb(3), ...
            'UData',baseZ(1), ...
            'VData',baseZ(2), ...
            'WData',baseZ(3));



        %% --------------------------------------------------------
        % Body coordinate frame
        % --------------------------------------------------------

        bodyX = ...
            axisLen * Rm(:,1);


        bodyY = ...
            axisLen * Rm(:,2);


        bodyZ = ...
            axisLen * Rm(:,3);


        set( ...
            hBodyX, ...
            'XData',pm(1), ...
            'YData',pm(2), ...
            'ZData',pm(3), ...
            'UData',bodyX(1), ...
            'VData',bodyX(2), ...
            'WData',bodyX(3));


        set( ...
            hBodyY, ...
            'XData',pm(1), ...
            'YData',pm(2), ...
            'ZData',pm(3), ...
            'UData',bodyY(1), ...
            'VData',bodyY(2), ...
            'WData',bodyY(3));


        set( ...
            hBodyZ, ...
            'XData',pm(1), ...
            'YData',pm(2), ...
            'ZData',pm(3), ...
            'UData',bodyZ(1), ...
            'VData',bodyZ(2), ...
            'WData',bodyZ(3));



        %% --------------------------------------------------------
        % Top coordinate frame
        % --------------------------------------------------------

        topX = ...
            axisLen * Rt(:,1);


        topY = ...
            axisLen * Rt(:,2);


        topZ = ...
            axisLen * Rt(:,3);


        set( ...
            hTopX, ...
            'XData',pt(1), ...
            'YData',pt(2), ...
            'ZData',pt(3), ...
            'UData',topX(1), ...
            'VData',topX(2), ...
            'WData',topX(3));


        set( ...
            hTopY, ...
            'XData',pt(1), ...
            'YData',pt(2), ...
            'ZData',pt(3), ...
            'UData',topY(1), ...
            'VData',topY(2), ...
            'WData',topY(3));


        set( ...
            hTopZ, ...
            'XData',pt(1), ...
            'YData',pt(2), ...
            'ZData',pt(3), ...
            'UData',topZ(1), ...
            'VData',topZ(2), ...
            'WData',topZ(3));



        %% --------------------------------------------------------
        % Connection lines
        % --------------------------------------------------------

        set( ...
            hBaseBody, ...
            'XData',[pb(1),pm(1)], ...
            'YData',[pb(2),pm(2)], ...
            'ZData',[pb(3),pm(3)]);


        set( ...
            hBodyTop, ...
            'XData',[pm(1),pt(1)], ...
            'YData',[pm(2),pt(2)], ...
            'ZData',[pm(3),pt(3)]);



        %% --------------------------------------------------------
        % UPDATE LEFT SUBPLOT TITLE WITH CURRENT TIME
        % --------------------------------------------------------

        set( ...
            hMocapTitle, ...
            'String', ...
            sprintf( ...
                'Mocap Motion - t = %.3f s', ...
                time_sync(k)));



        %% --------------------------------------------------------
        % Resistance current-time line
        % --------------------------------------------------------

        hCurrentTime.Value = ...
            time_sync(k);



        %% --------------------------------------------------------
        % Resistance current points
        % --------------------------------------------------------

        for j = 1:6

            set( ...
                hR(j), ...
                'XData',time_sync(k), ...
                'YData',R_plot(k,j));

        end



        %% --------------------------------------------------------
        % Draw
        % --------------------------------------------------------

        drawnow limitrate;



        %% --------------------------------------------------------
        % Real-time pause
        % --------------------------------------------------------

        if k + animationStep <= numAnimationFrames


            dt_animation = ...
                time_sync(k + animationStep) ...
                - time_sync(k);


            % Do not pause across a large rejected Mocap gap
            if dt_animation > 0 ...
                    && dt_animation < 0.2

                pause( ...
                    dt_animation ...
                    / playbackSpeed);

            end

        end

    end

end


end