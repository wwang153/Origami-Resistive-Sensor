classdef SynchronizedData < handle
    properties
        uncompressed_height = 160; % mm
        compressed_height = 60; % mm
        Data
        resistanceMode
    end

    methods
        function obj = SynchronizedData(data_path, mocap_file, resistance_file, loadAbsolute, forceBasePositiveZ, alignInitialXY)
            % Optional forceBasePositiveZ: if true and initial Top world Z is
            % below Base world Z, rotate ALL three poses 180 deg about
            % world X for every frame (proper right-handed rotation).
            % Optional alignInitialXY centers Body/Top XY at t0 in the
            % Base coordinate frame (default: forceBasePositiveZ).
            if nargin < 5 || isempty(forceBasePositiveZ)
                forceBasePositiveZ = false;
            end
            validateattributes(forceBasePositiveZ, {'logical','numeric'}, ...
                {'scalar'}, mfilename, 'forceBasePositiveZ');
            forceBasePositiveZ = logical(forceBasePositiveZ);
            if nargin < 6 || isempty(alignInitialXY)
                alignInitialXY = forceBasePositiveZ;
            end
            validateattributes(alignInitialXY, {'logical','numeric'}, ...
                {'scalar'}, mfilename, 'alignInitialXY');
            alignInitialXY = logical(alignInitialXY);

            %%%% Load data from the specified path
            mocap_file = fullfile(data_path, mocap_file);
            wheatstone_file = fullfile(data_path, resistance_file);
            %SYNCHRONIZEDATA Synchronize Motive mocap data with Wheatstone/sensor data.
            %
            %   sync = synchronizeData(obj, mocap_file, wheatstone_file)
            %
            % This is the non-graphing version of the synchronization test code. It:
            %   1) loads and validates both data sets,
            %   2) automatically estimates mocap motion start (t0),
            %   3) preserves raw positions; optionally corrects inverted Base +Z,
            %   4) rejects interpolation targets that span large mocap gaps,
            %   5) linearly interpolates position,
            %   6) SLERPs orientation,
            %   7) reconstructs synchronized SE(3) transforms, and
            %   8) returns synchronized sensor and mocap data in a struct.
            %

            % loadAbsolute
            %   Boolean
            %   Determines how the resistance values are loaded and stored;
            %   true for loading the absolute values instead of the delta
            %
            % Requires MATLAB quaternion functionality (quat2rotm, rotm2quat,
            % quaternion, compact, and quaternion interp1 support).

            % Merged from test_data_synchronization.m and Nik's code using
            % ChatGPT

            fs_mocap = 240;
            maxInterpolationFrames = 5;

            %% ================================================================
            %  LOAD WHEATSTONE DATA
            % ================================================================

            data_wheatstone = readtable(wheatstone_file);

            t_wheatstone = reshape(data_wheatstone.time_sec, [], 1);

            R1 = reshape(data_wheatstone.arduino_f1, [], 1);
            R2 = reshape(data_wheatstone.arduino_f2, [], 1);
            R3 = reshape(data_wheatstone.arduino_f3, [], 1);
            R4 = reshape(data_wheatstone.arduino_f4, [], 1);
            R5 = reshape(data_wheatstone.arduino_f5, [], 1);
            R6 = reshape(data_wheatstone.arduino_f6, [], 1);

            obj.resistanceMode = 'absolute';

            if loadAbsolute
                obj.resistanceMode = 'absolute';
            else
                obj.resistanceMode = 'delta';
            end

            l1 = reshape(data_wheatstone.l1, [], 1);
            l2 = reshape(data_wheatstone.l2, [], 1);
            l3 = reshape(data_wheatstone.l3, [], 1);

            validCableIndices = find(isfinite(l1));
            if isempty(validCableIndices)
                error('No valid l1 samples were found.');
            end

            wheatstoneStartIdx = validCableIndices(1);
            t0_wheatstone = t_wheatstone(wheatstoneStartIdx);

            %% ================================================================
            %  LOAD MOCAP DATA
            % ================================================================

            opts = detectImportOptions(mocap_file);
            opts.VariableNamesLine = 7;
            opts.DataLines = [8, Inf];

            data_mocap = readtable(mocap_file, opts);

            %% ================================================================
            %  KEEP ONLY VALID REQUIRED MOCAP ROWS
            % ================================================================

            if width(data_mocap) < 23
                error('Mocap file must contain at least 23 columns.');
            end

            if ~ismember('Time_Seconds_', data_mocap.Properties.VariableNames)
                error('Mocap file does not contain the expected Time_Seconds_ column.');
            end

            requiredNumeric = data_mocap{:,3:23};

            validRequiredRows = ...
                all(isfinite(requiredNumeric), 2) & ...
                isfinite(data_mocap.Time_Seconds_);

            numRemovedMocap = sum(~validRequiredRows);
            data_mocap = data_mocap(validRequiredRows,:);

            numFrames = height(data_mocap);
            if numFrames < 2
                error('Not enough valid Mocap frames remain.');
            end

            time_mocap = reshape(data_mocap.Time_Seconds_, [], 1);

            fprintf('\n========================================\n');
            fprintf('MOCAP DATA\n');
            fprintf('========================================\n');
            fprintf('Valid Mocap frames   : %d\n', numFrames);
            fprintf('Removed Mocap frames : %d\n', numRemovedMocap);

            %% ================================================================
            %  EXTRACT RAW MOCAP POSITION DATA
            % ================================================================

            p_base_raw = data_mocap{:,7:9};
            p_body_raw = data_mocap{:,14:16};
            p_top_raw  = data_mocap{:,21:23};

            %% ================================================================
            %  AUTOMATIC MOCAP T0 ESTIMATION
            % ================================================================
            % Search for motion start only inside 5 s < t < 15 s.

            t0WindowMask = (time_mocap > 5) & (time_mocap < 25);
            t0WindowIdx = find(t0WindowMask);

            if numel(t0WindowIdx) < 5
                error(['Not enough Mocap samples exist between 5 s and 15 s ' ...
                    'to estimate t0.']);
            end

            time_subset = time_mocap(t0WindowIdx);

            dist_subset = vecnorm( ...
                p_top_raw(t0WindowIdx,:) - p_base_raw(t0WindowIdx,:), ...
                2, 2);

            % Differentiate distance using actual Mocap timestamps.
            distanceGradient = gradient(dist_subset, time_subset);

            % Savitzky-Golay filtering. Choose a legal odd frame length if
            % fewer than 45 samples exist in the search window.
            sgOrder = 2;
            sgFrame = min(45, numel(distanceGradient));

            if mod(sgFrame,2) == 0
                sgFrame = sgFrame - 1;
            end

            if sgFrame > sgOrder
                filteredGradient = ...
                    sgolayfilt(distanceGradient, sgOrder, sgFrame);
            else
                filteredGradient = distanceGradient;
            end

            [peakSlope, max_idx] = max(filteredGradient);

            if ~isfinite(peakSlope)
                error(['Unable to estimate Mocap t0 because the distance ' ...
                    'gradient is invalid.']);
            end

            % Backtrack from maximum positive slope to the preceding
            % non-positive -> positive zero crossing.
            t0SubsetIdx = [];

            for i = max_idx:-1:2
                if filteredGradient(i) > 0 && ...
                        filteredGradient(i-1) <= 0

                    t0SubsetIdx = i;
                    break;
                end
            end

            % Fallback if smoothing/noise leaves no clean zero crossing.
            if isempty(t0SubsetIdx)

                if peakSlope > 0
                    threshold = 0.05 * peakSlope;

                    candidate = find( ...
                        filteredGradient(1:max_idx) >= threshold, ...
                        1, ...
                        'first');
                else
                    candidate = [];
                end

                if isempty(candidate)
                    t0SubsetIdx = max_idx;
                else
                    t0SubsetIdx = candidate;
                end
            end

            t0_mocap = time_subset(t0SubsetIdx);

            fprintf('Estimated Mocap t0    : %.6f s\n', t0_mocap);

            %% ================================================================
            %  OPTIONAL GLOBAL +Z CORRECTION
            % ================================================================
            % forceBasePositiveZ = true:
            % If Top is below Base in WORLD Z at t0, rotate the entire
            % Mocap configuration 180 degrees about WORLD X.
            % This is one proper rigid transformation applied to Base,
            % Body, and Top for EVERY frame. No single-axis reflection.
            % NOTE: This is a world-frame correction, NOT a calibration of
            % each rigid body's local X/Y/Z axes.

            [~, baseOrientationCheckIdx] = min(abs(time_mocap - t0_mocap));
            p_base0 = p_base_raw(baseOrientationCheckIdx,:)';
            initialBaseToBody = ...
                (p_body_raw(baseOrientationCheckIdx,:) - ...
                 p_base_raw(baseOrientationCheckIdx,:))';
            if norm(initialBaseToBody) < 1e-6
                error('Base and Body marker origins coincide at t0.');
            end
            initialBaseToBody = initialBaseToBody / norm(initialBaseToBody);

            q_base_check = [data_mocap{baseOrientationCheckIdx,6}, ...
                            data_mocap{baseOrientationCheckIdx,3:5}];
            q_base_check = q_base_check / norm(q_base_check);
            R_base_check = quat2rotm(q_base_check);
            initialBaseZDotBody = dot(R_base_check(:,3), initialBaseToBody);

            R_world_flip = diag([1, -1, -1]);
            T_world_flip = eye(4);
            T_world_flip(1:3,1:3) = R_world_flip;
            T_world_flip(1:3,4) = p_base0 - R_world_flip*p_base0;

            % Determine whether WORLD Z is reversed, using initial
            % Top-vs-Base vertical ordering (not Base local +Z).
            baseZFlipped = forceBasePositiveZ && ...
                (p_top_raw(baseOrientationCheckIdx,3) < ...
                 p_base_raw(baseOrientationCheckIdx,3));

            fprintf('Initial Base local +Z dot Base-to-Body: %.4f\n', ...
                initialBaseZDotBody);
            fprintf('Global world-X 180-degree rotation applied: %d\n', ...
                baseZFlipped);

            %% ================================================================
            %  OPTIONAL INITIAL XY CENTERING
            % ================================================================
            % Calculate offsets in the ORIGINAL Base local frame. A common
            % world rotation preserves all Base-relative coordinates.
            % These fixed translations center Body and Top at initial XY=0
            % in the Base frame, but are not rotating marker-offset models.
            body_xy_correction_base = [0, 0];
            top_xy_correction_base = [0, 0];
            if alignInitialXY
                R_base_initial = R_base_check;
                body_local_initial = R_base_initial' * ...
                    (p_body_raw(baseOrientationCheckIdx,:)' - p_base0);
                top_local_initial = R_base_initial' * ...
                    (p_top_raw(baseOrientationCheckIdx,:)' - p_base0);
                body_xy_correction_base = -body_local_initial(1:2)';
                top_xy_correction_base = -top_local_initial(1:2)';

                body_offset_world = R_base_initial * ...
                    [body_xy_correction_base(:); 0];
                top_offset_world = R_base_initial * ...
                    [top_xy_correction_base(:); 0];
                p_body_raw = p_body_raw + body_offset_world';
                p_top_raw = p_top_raw + top_offset_world';
                data_mocap{:,14:16} = p_body_raw;
                data_mocap{:,21:23} = p_top_raw;
                fprintf('Initial Body XY correction (Base frame): [%.3f, %.3f] mm\n', ...
                    body_xy_correction_base);
                fprintf('Initial Top XY correction  (Base frame): [%.3f, %.3f] mm\n', ...
                    top_xy_correction_base);
            end
            body_xy_correction = body_xy_correction_base;
            top_xy_correction = top_xy_correction_base;

            %% ================================================================
            %  BUILD TRANSFORMATION MATRICES: SAME WORLD FLIP FOR ALL FRAMES
            % ================================================================
            T_base = zeros(4,4,numFrames);
            T_body = zeros(4,4,numFrames);
            T_top  = zeros(4,4,numFrames);

            for i = 1:numFrames
                % Motive [X Y Z W] -> MATLAB [W X Y Z]
                q_b = [data_mocap{i,6}, data_mocap{i,3:5}];
                q_body = [data_mocap{i,13}, data_mocap{i,10:12}];
                q_t = [data_mocap{i,20}, data_mocap{i,17:19}];
                q_b = q_b / norm(q_b);
                q_body = q_body / norm(q_body);
                q_t = q_t / norm(q_t);

                Tb = [quat2rotm(q_b), data_mocap{i,7:9}'; 0 0 0 1];
                Tm = [quat2rotm(q_body), data_mocap{i,14:16}'; 0 0 0 1];
                Tt = [quat2rotm(q_t), data_mocap{i,21:23}'; 0 0 0 1];

                if baseZFlipped
                    % LEFT multiplication changes the world reference frame.
                    % It transforms both position and orientation, and keeps
                    % every rigid-body rotation right-handed (det = +1).
                    Tb = T_world_flip * Tb;
                    Tm = T_world_flip * Tm;
                    Tt = T_world_flip * Tt;
                end
                T_base(:,:,i) = Tb;
                T_body(:,:,i) = Tm;
                T_top(:,:,i) = Tt;
            end

            % Keep diagnostic/plot position arrays consistent with output
            % transforms. Their 'raw' label means before interpolation.
            p_base_raw = reshape(T_base(1:3,4,:), 3, [])';
            p_body_raw = reshape(T_body(1:3,4,:), 3, [])';
            p_top_raw  = reshape(T_top(1:3,4,:), 3, [])';

            %% ================================================================
            %  BASE-TO-TOP DISTANCE / POSITION ARRAYS
            % ================================================================

            p_base_all = ...
                squeeze(T_base(1:3,4,:))';

            p_body_all = ...
                squeeze(T_body(1:3,4,:))';

            p_top_all = ...
                squeeze(T_top(1:3,4,:))';

            dist = ...
                vecnorm(p_top_all - p_base_all, 2, 2);

            %% ================================================================
            %  RELATIVE TIME
            % ================================================================

            t_mocap_rel = ...
                time_mocap - t0_mocap;

            t_wheat_rel = ...
                t_wheatstone - t0_wheatstone;

            maxAllowedGap = ...
                maxInterpolationFrames / fs_mocap;

            expectedDt = ...
                1 / fs_mocap;

            %% ================================================================
            %  MOCAP TIMESTAMP / GAP CHECK
            % ================================================================

            dt_mocap = diff(t_mocap_rel);

            if any(dt_mocap <= 0)
                error( ...
                    ['Mocap timestamps are not strictly increasing. ' ...
                    'Cannot safely interpolate.']);
            end

            largeGapIdx = ...
                find(dt_mocap > maxAllowedGap);

            fprintf('\n========================================\n');
            fprintf('MOCAP TIMESTAMP CHECK\n');
            fprintf('========================================\n');

            fprintf( ...
                'Expected dt             : %.8f s\n', ...
                expectedDt);

            fprintf( ...
                'Minimum measured dt     : %.8f s\n', ...
                min(dt_mocap));

            fprintf( ...
                'Maximum measured dt     : %.8f s\n', ...
                max(dt_mocap));

            fprintf( ...
                'Mean measured dt        : %.8f s\n', ...
                mean(dt_mocap));

            fprintf( ...
                'Median measured dt      : %.8f s\n', ...
                median(dt_mocap));

            fprintf( ...
                'Maximum allowed gap     : %.8f s\n', ...
                maxAllowedGap);

            fprintf( ...
                'Number of large gaps    : %d\n', ...
                numel(largeGapIdx));

            %% ================================================================
            %  FIND COMMON TIME RANGE
            % ================================================================

            mocap_t_min = min(t_mocap_rel);
            mocap_t_max = max(t_mocap_rel);

            wheat_t_min = min(t_wheat_rel);
            wheat_t_max = max(t_wheat_rel);

            % Keep only data at/after the automatically detected Mocap t0.
            % This removes all pre-t0 samples from the class output.
            commonStart = ...
                max([0, mocap_t_min, wheat_t_min]);

            commonEnd = ...
                min([mocap_t_max, wheat_t_max]);

            if commonEnd <= commonStart
                error('No common Mocap/Wheatstone time range.');
            end

            %% ================================================================
            %  INITIAL WHEATSTONE TARGET TIMES
            % ================================================================

            mask_sync_initial = ...
                (t_wheat_rel >= commonStart) & ...
                (t_wheat_rel <= commonEnd);

            t_target_original = ...
                t_wheat_rel(mask_sync_initial);

            wheatstoneIndicesOriginal = ...
                find(mask_sync_initial);

            numTargetOriginal = ...
                numel(t_target_original);

            if numTargetOriginal == 0
                error('No synchronization target samples found.');
            end

            %% ================================================================
            %  GAP-SAFE TARGET SELECTION
            % ================================================================

            safeTarget = ...
                false(numTargetOriginal,1);

            targetLocalGap = ...
                NaN(numTargetOriginal,1);

            leftMocapIndex = ...
                NaN(numTargetOriginal,1);

            rightMocapIndex = ...
                NaN(numTargetOriginal,1);

            for k = 1:numTargetOriginal

                tk = ...
                    t_target_original(k);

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

                leftMocapIndex(k) = i1;
                rightMocapIndex(k) = i2;

                if i1 == i2

                    targetLocalGap(k) = 0;
                    safeTarget(k) = true;

                else

                    localGap = ...
                        t_mocap_rel(i2) - t_mocap_rel(i1);

                    targetLocalGap(k) = localGap;

                    safeTarget(k) = ...
                        localGap <= maxAllowedGap;
                end
            end

            %% ================================================================
            %  KEEP ONLY SAFE TARGETS
            % ================================================================

            t_target = ...
                t_target_original(safeTarget);

            wheatstoneIndices = ...
                wheatstoneIndicesOriginal(safeTarget);

            numTarget = ...
                numel(t_target);

            numRejected = ...
                sum(~safeTarget);

            if numTarget == 0
                error('No safe synchronization samples remain.');
            end

            % ---------------------------------------------------------------
            % OUTPUT TIME REFERENCE
            % ---------------------------------------------------------------
            % t_target remains unchanged internally so all Mocap interpolation
            % is performed at the correct synchronized timestamps.  t_output
            % is the class-facing time vector.  Its first retained sample is
            % forced to exactly zero after all pre-t0 samples have been removed.
            outputTimeOffset = t_target(1);
            t_output = t_target - outputTimeOffset;

            fprintf('\n========================================\n');
            fprintf('GAP-SAFE SYNCHRONIZATION\n');
            fprintf('========================================\n');

            fprintf( ...
                'Original target samples : %d\n', ...
                numTargetOriginal);

            fprintf( ...
                'Accepted samples        : %d\n', ...
                numTarget);

            fprintf( ...
                'Rejected samples        : %d\n', ...
                numRejected);

            %% ================================================================
            %  GAP-SAFE POSITION INTERPOLATION
            % ================================================================

            p_base_interp = ...
                interp1( ...
                t_mocap_rel, ...
                p_base_all, ...
                t_target, ...
                'linear');

            p_body_interp = ...
                interp1( ...
                t_mocap_rel, ...
                p_body_all, ...
                t_target, ...
                'linear');

            p_top_interp = ...
                interp1( ...
                t_mocap_rel, ...
                p_top_all, ...
                t_target, ...
                'linear');

            %% ================================================================
            %  VERIFY POSITION INTERPOLATION
            % ================================================================

            interp_error_top = ...
                NaN(numTarget,1);

            local_time_gap = ...
                NaN(numTarget,1);

            local_segment_length = ...
                NaN(numTarget,1);

            for k = 1:numTarget

                tk = ...
                    t_target(k);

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

                    p_expected = ...
                        p_top_all(i1,:);

                    local_time_gap(k) = 0;
                    local_segment_length(k) = 0;

                else

                    t1 = t_mocap_rel(i1);
                    t2 = t_mocap_rel(i2);

                    p1 = p_top_all(i1,:);
                    p2 = p_top_all(i2,:);

                    alpha = ...
                        (tk - t1) / (t2 - t1);

                    p_expected = ...
                        (1-alpha)*p1 + alpha*p2;

                    local_time_gap(k) = ...
                        t2 - t1;

                    local_segment_length(k) = ...
                        norm(p2-p1);
                end

                interp_error_top(k) = ...
                    norm( ...
                    p_top_interp(k,:) - p_expected);
            end

            %% ================================================================
            %  PREPARE QUATERNIONS
            % ================================================================

            q_base_all = zeros(numFrames,4);
            q_body_all = zeros(numFrames,4);
            q_top_all = zeros(numFrames,4);

            for i = 1:numFrames

                q_base_all(i,:) = ...
                    rotm2quat( ...
                    T_base(1:3,1:3,i));

                q_body_all(i,:) = ...
                    rotm2quat( ...
                    T_body(1:3,1:3,i));

                q_top_all(i,:) = ...
                    rotm2quat( ...
                    T_top(1:3,1:3,i));
            end

            %% ================================================================
            %  QUATERNION SIGN CONTINUITY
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
            %  QUATERNION SLERP
            % ================================================================

            q_base_obj = ...
                quaternion(q_base_all);

            q_body_obj = ...
                quaternion(q_body_all);

            q_top_obj = ...
                quaternion(q_top_all);

            q_base_interp = ...
                interp1( ...
                t_mocap_rel, ...
                q_base_obj, ...
                t_target, ...
                'slerp-short');

            q_body_interp = ...
                interp1( ...
                t_mocap_rel, ...
                q_body_obj, ...
                t_target, ...
                'slerp-short');

            q_top_interp = ...
                interp1( ...
                t_mocap_rel, ...
                q_top_obj, ...
                t_target, ...
                'slerp-short');

            %% ================================================================
            %  RECONSTRUCT SYNCHRONIZED SE(3)
            % ================================================================

            T_base_synced = ...
                zeros(4,4,numTarget);

            T_body_synced = ...
                zeros(4,4,numTarget);

            T_top_synced = ...
                zeros(4,4,numTarget);

            for k = 1:numTarget

                q_b = ...
                    compact(q_base_interp(k));

                q_body = ...
                    compact(q_body_interp(k));

                q_t = ...
                    compact(q_top_interp(k));

                T_base_synced(:,:,k) = [ ...
                    quat2rotm(q_b), ...
                    p_base_interp(k,:)';
                    0 0 0 1];

                T_body_synced(:,:,k) = [ ...
                    quat2rotm(q_body), ...
                    p_body_interp(k,:)';
                    0 0 0 1];

                T_top_synced(:,:,k) = [ ...
                    quat2rotm(q_t), ...
                    p_top_interp(k,:)';
                    0 0 0 1];
            end

            %% ================================================================
            %  SYNCHRONIZED WHEATSTONE DATA
            % ================================================================
            
            %% ================================================================
            %  SYNCHRONIZED RESISTANCE
            % ================================================================
            %
            % Processing pipeline:
            %
            %   Raw absolute resistance
            %           |
            %           v
            %   Synchronization
            %           |
            %           v
            %   R0 = first synchronized sample
            %           |
            %           v
            %   Normalization:
            %
            %       DeltaR/R0 = -(R - R0)/R0
            %
            %           |
            %           v
            %   Fill missing values
            %           |
            %           v
            %   Moving median filter (3 samples)
            %           |
            %           v
            %   Moving average filter (20 samples)
            %
            %
            % OUTPUT:
            %
            % loadAbsolute == true
            %       Data.Resistances = synchronized absolute resistance
            %
            % loadAbsolute == false
            %       Data.Resistances = FILTERED normalized resistance
            %
            %
            % The class also keeps:
            %
            %       Data.AbsoluteResistances
            %       Data.NormalizedResistances
            %       Data.FilteredResistances
            %       Data.R0
            %
            % ================================================================
            
            
            %% ---------------------------------------------------------------
            % FILTER PARAMETERS
            % ---------------------------------------------------------------
            
            MEDIAN_WINDOW = 3;
            MEAN_WINDOW   = 20;
            
            
            %% ---------------------------------------------------------------
            % SYNCHRONIZED ABSOLUTE RESISTANCE
            % ---------------------------------------------------------------
            
            R1_absolute = R1(wheatstoneIndices);
            R2_absolute = R2(wheatstoneIndices);
            R3_absolute = R3(wheatstoneIndices);
            
            R4_absolute = R4(wheatstoneIndices);
            R5_absolute = R5(wheatstoneIndices);
            R6_absolute = R6(wheatstoneIndices);
            
            
            %% ---------------------------------------------------------------
            % REFERENCE RESISTANCE R0
            %
            % First synchronized resistance sample.
            % ---------------------------------------------------------------
            
            R0_1 = R1_absolute(1);
            R0_2 = R2_absolute(1);
            R0_3 = R3_absolute(1);
            
            R0_4 = R4_absolute(1);
            R0_5 = R5_absolute(1);
            R0_6 = R6_absolute(1);
            
            
            R0_all = [ ...
                R0_1, ...
                R0_2, ...
                R0_3, ...
                R0_4, ...
                R0_5, ...
                R0_6];
            
            
            %% ---------------------------------------------------------------
            % VALIDATE R0
            % ---------------------------------------------------------------
            
            if any(~isfinite(R0_all))
            
                error( ...
                    'At least one synchronized reference resistance R0 is not finite.');
            
            end
            
            
            if any(R0_all == 0)
            
                error( ...
                    'At least one synchronized reference resistance R0 is zero.');
            
            end
            
            
            fprintf('\n');
            fprintf('========================================\n');
            fprintf('REFERENCE RESISTANCE R0\n');
            fprintf('========================================\n');
            
            fprintf('R0_1 = %.10f Ohm\n', R0_1);
            fprintf('R0_2 = %.10f Ohm\n', R0_2);
            fprintf('R0_3 = %.10f Ohm\n', R0_3);
            
            fprintf('R0_4 = %.10f Ohm\n', R0_4);
            fprintf('R0_5 = %.10f Ohm\n', R0_5);
            fprintf('R0_6 = %.10f Ohm\n', R0_6);
            
            fprintf('========================================\n');
            
            
            %% ---------------------------------------------------------------
            % NORMALIZED RESISTANCE CHANGE
            %
            % Same normalization as your characterization script:
            %
            %           -(R - R0)
            % dR/R0 = -----------
            %               R0
            %
            % NOTE:
            %
            % This is NOT:
            %
            %       -abs(R-R0)/R0
            %
            % The sign of R-R0 is retained and then inverted.
            % ---------------------------------------------------------------
            
            dR1_R01 = abs((R1_absolute - R0_1) ./ R0_1);
            dR2_R02 = abs((R2_absolute - R0_2) ./ R0_2);
            dR3_R03 = abs((R3_absolute - R0_3) ./ R0_3);
            
            dR4_R04 = abs((R4_absolute - R0_4) ./ R0_4);
            dR5_R05 = abs((R5_absolute - R0_5) ./ R0_5);
            dR6_R06 = abs((R6_absolute - R0_6) ./ R0_6);
            
            
            %% ---------------------------------------------------------------
            % COMBINE NORMALIZED SENSOR SIGNALS
            % ---------------------------------------------------------------
            
            R_normalized = [ ...
                dR1_R01, ...
                dR2_R02, ...
                dR3_R03, ...
                dR4_R04, ...
                dR5_R05, ...
                dR6_R06];
            
            
            %% ================================================================
            % SENSOR POST-PROCESSING
            %
            % Step 1:
            %       Fill missing values
            %
            % Step 2:
            %       Moving median
            %       Removes isolated spikes
            %
            % Step 3:
            %       Moving average
            %       Smooths remaining high-frequency noise
            % ================================================================
            
            R_filtered = zeros(size(R_normalized));
            
            
            for sensorIdx = 1:6
            
                signal = ...
                    R_normalized(:,sensorIdx);
            
            
                % ------------------------------------------------------------
                % Fill missing sensor measurements
                % ------------------------------------------------------------
            
                signal = ...
                    fillmissing( ...
                        signal, ...
                        'linear', ...
                        'EndValues','nearest');
            
            
                % ------------------------------------------------------------
                % Validate signal
                % ------------------------------------------------------------
            
                if any(~isfinite(signal))
            
                    error( ...
                        'Sensor R%d contains invalid values after fillmissing.', ...
                        sensorIdx);
            
                end
            
            
                % ------------------------------------------------------------
                % Step 1:
                % Moving median to remove isolated spikes
                % ------------------------------------------------------------
            
                signal_median = ...
                    movmedian( ...
                        signal, ...
                        MEDIAN_WINDOW);
            
            
                % ------------------------------------------------------------
                % Step 2:
                % Moving average to smooth remaining noise
                % ------------------------------------------------------------
            
                R_filtered(:,sensorIdx) = ...
                    movmean( ...
                        signal_median, ...
                        MEAN_WINDOW);
            
            end
            
            
            fprintf('\n');
            fprintf('========================================\n');
            fprintf('SENSOR POST-PROCESSING\n');
            fprintf('========================================\n');
            
            fprintf( ...
                'Median window : %d samples\n', ...
                MEDIAN_WINDOW);
            
            fprintf( ...
                'Mean window   : %d samples\n', ...
                MEAN_WINDOW);
            
            fprintf('Sensor filtering completed.\n');
            
            fprintf('========================================\n');
            
            
            %% ---------------------------------------------------------------
            % EXTRACT FILTERED SIGNALS
            % ---------------------------------------------------------------
            
            dR1_R01_filtered = R_filtered(:,1);
            dR2_R02_filtered = R_filtered(:,2);
            dR3_R03_filtered = R_filtered(:,3);
            
            dR4_R04_filtered = R_filtered(:,4);
            dR5_R05_filtered = R_filtered(:,5);
            dR6_R06_filtered = R_filtered(:,6);
            
            
            %% ---------------------------------------------------------------
            % SELECT PRIMARY OUTPUT
            %
            % Data.Resistances will be the signal used by downstream code.
            %
            % absolute mode:
            %       raw synchronized absolute resistance
            %
            % normalized mode:
            %       FILTERED DeltaR/R0
            % ---------------------------------------------------------------
            
            if loadAbsolute
            
                obj.resistanceMode = ...
                    'absolute';
            
                R1_sync = R1_absolute;
                R2_sync = R2_absolute;
                R3_sync = R3_absolute;
            
                R4_sync = R4_absolute;
                R5_sync = R5_absolute;
                R6_sync = R6_absolute;
            
            else
            
                obj.resistanceMode = ...
                    'normalized_filtered';
            
                R1_sync = dR1_R01_filtered;
                R2_sync = dR2_R02_filtered;
                R3_sync = dR3_R03_filtered;
            
                R4_sync = dR4_R04_filtered;
                R5_sync = dR5_R05_filtered;
                R6_sync = dR6_R06_filtered;
            
            end
            
            
            %% ---------------------------------------------------------------
            % SYNCHRONIZED CABLE LENGTHS
            % ---------------------------------------------------------------
            
            l1_sync = l1(wheatstoneIndices);
            l2_sync = l2(wheatstoneIndices);
            l3_sync = l3(wheatstoneIndices);
            
            
            %% ================================================================
            % PACKAGE OUTPUT
            % ================================================================
            
            data = struct();
            
            
            %% ---------------------------------------------------------------
            % TIME / MOCAP
            % ---------------------------------------------------------------
            
            data.t = t_output;
            
            data.t0_mocap = t0_mocap;
            
            data.t0_wheatstone = t0_wheatstone;
            
            data.wheatstone_indices = wheatstoneIndices;
            
            data.T_base = T_base_synced;
            
            data.T_body = T_body_synced;
            
            data.T_top = T_top_synced;
            
            data.p_base = p_base_interp;
            
            data.p_body = p_body_interp;
            
            data.p_top = p_top_interp;
            
            data.q_base = compact(q_base_interp); % includes optional global rotation
            
            data.q_body = compact(q_body_interp);
            
            data.q_top = compact(q_top_interp);
            
            
            %% ---------------------------------------------------------------
            % PRIMARY RESISTANCE SIGNAL
            %
            % THIS is what downstream code should normally use.
            %
            % loadAbsolute = false:
            %
            %       filtered DeltaR/R0
            % ---------------------------------------------------------------
            
            resistances = struct();
            
            resistances.R1 = R1_sync;
            resistances.R2 = R2_sync;
            resistances.R3 = R3_sync;
            
            resistances.R4 = R4_sync;
            resistances.R5 = R5_sync;
            resistances.R6 = R6_sync;
            
            data.Resistances = resistances;
            
            
            %% ---------------------------------------------------------------
            % ABSOLUTE SYNCHRONIZED RESISTANCE
            %
            % Units: Ohm
            % ---------------------------------------------------------------
            
            absoluteResistances = struct();
            
            absoluteResistances.R1 = R1_absolute;
            absoluteResistances.R2 = R2_absolute;
            absoluteResistances.R3 = R3_absolute;
            
            absoluteResistances.R4 = R4_absolute;
            absoluteResistances.R5 = R5_absolute;
            absoluteResistances.R6 = R6_absolute;
            
            data.AbsoluteResistances = absoluteResistances;
            
            
            %% ---------------------------------------------------------------
            % REFERENCE RESISTANCE
            % ---------------------------------------------------------------
            
            R0_struct = struct();
            
            R0_struct.R1 = R0_1;
            R0_struct.R2 = R0_2;
            R0_struct.R3 = R0_3;
            
            R0_struct.R4 = R0_4;
            R0_struct.R5 = R0_5;
            R0_struct.R6 = R0_6;
            
            data.R0 = R0_struct;
            
            
            %% ---------------------------------------------------------------
            % UNFILTERED NORMALIZED RESISTANCE
            %
            %       -(R-R0)/R0
            %
            % This lets you compare before vs after filtering.
            % ---------------------------------------------------------------
            
            normalizedResistances = struct();
            
            normalizedResistances.R1 = dR1_R01;
            normalizedResistances.R2 = dR2_R02;
            normalizedResistances.R3 = dR3_R03;
            
            normalizedResistances.R4 = dR4_R04;
            normalizedResistances.R5 = dR5_R05;
            normalizedResistances.R6 = dR6_R06;
            
            data.NormalizedResistances = normalizedResistances;
            
            
            %% ---------------------------------------------------------------
            % FILTERED NORMALIZED RESISTANCE
            %
            %       normalized
            %           ->
            %       moving median
            %           ->
            %       moving average
            % ---------------------------------------------------------------
            
            filteredResistances = struct();
            
            filteredResistances.R1 = dR1_R01_filtered;
            filteredResistances.R2 = dR2_R02_filtered;
            filteredResistances.R3 = dR3_R03_filtered;
            
            filteredResistances.R4 = dR4_R04_filtered;
            filteredResistances.R5 = dR5_R05_filtered;
            filteredResistances.R6 = dR6_R06_filtered;
            
            data.FilteredResistances = filteredResistances;
            
            
            %% ---------------------------------------------------------------
            % FILTER INFORMATION
            % ---------------------------------------------------------------
            
            data.resistance_filter = struct();
            
            data.resistance_filter.median_window = ...
                MEDIAN_WINDOW;
            
            data.resistance_filter.mean_window = ...
                MEAN_WINDOW;
            
            data.resistance_filter.description = ...
                'fillmissing -> movmedian -> movmean';
            
            
            %% ---------------------------------------------------------------
            % CABLE LENGTHS
            % ---------------------------------------------------------------
            
            cables = struct();
            
            cables.l1 = l1_sync;
            cables.l2 = l2_sync;
            cables.l3 = l3_sync;
            
            data.Cables = cables;
            
            
            %% ---------------------------------------------------------------
            % REMAINING ORIGINAL DATA
            % ---------------------------------------------------------------
            
            data.base_to_top_distance_raw = dist;

            %% ------------------------------------------------
            % Diagnostics
            % ------------------------------------------------

            data.diagnostics.num_mocap_frames = ...
                numFrames;

            data.diagnostics.num_removed_mocap_frames = ...
                numRemovedMocap;

            data.diagnostics.expected_mocap_dt = ...
                expectedDt;

            data.diagnostics.max_measured_mocap_dt = ...
                max(dt_mocap);

            data.diagnostics.max_allowed_gap = ...
                maxAllowedGap;

            data.diagnostics.large_gap_indices = ...
                largeGapIdx;

            data.diagnostics.num_original_targets = ...
                numTargetOriginal;

            data.diagnostics.num_accepted_targets = ...
                numTarget;

            data.diagnostics.num_rejected_targets = ...
                numRejected;

            data.diagnostics.max_top_interp_error = ...
                max(interp_error_top,[],'omitnan');

            data.diagnostics.mean_top_interp_error = ...
                mean(interp_error_top,'omitnan');

            data.diagnostics.largest_accepted_mocap_dt = ...
                max(local_time_gap,[],'omitnan');

            data.diagnostics.largest_accepted_segment = ...
                max(local_segment_length,[],'omitnan');

            data.diagnostics.align_initial_xy = alignInitialXY;
            data.diagnostics.force_base_positive_z = forceBasePositiveZ;
            data.diagnostics.base_z_flipped = baseZFlipped; % global world flip
            data.diagnostics.initial_base_z_dot_body = initialBaseZDotBody;
            data.diagnostics.global_world_flip_applied = baseZFlipped;
            data.diagnostics.T_world_flip = T_world_flip;

            data.diagnostics.body_xy_correction = ...
                body_xy_correction;

            data.diagnostics.top_xy_correction = ...
                top_xy_correction;

            data.diagnostics.target_local_gap_original = ...
                targetLocalGap;

            data.diagnostics.left_mocap_index_original = ...
                leftMocapIndex;

            data.diagnostics.right_mocap_index_original = ...
                rightMocapIndex;

            data.plot = struct();

            rawCommonMask = (t_mocap_rel >= commonStart) & ...
                (t_mocap_rel <= commonEnd);

            data.plot.time_mocap = time_mocap;
            data.plot.t_mocap_common = t_mocap_rel(rawCommonMask) - outputTimeOffset;
            data.plot.p_base_raw = p_base_raw;
            data.plot.p_body_raw = p_body_raw;
            data.plot.p_top_raw = p_top_raw;
            data.plot.p_base_common = p_base_all(rawCommonMask,:);
            data.plot.p_body_common = p_body_all(rawCommonMask,:);
            data.plot.p_top_common = p_top_all(rawCommonMask,:);
            data.plot.dt_mocap = dt_mocap;
            data.plot.base_to_top_distance_raw = dist;
            data.diagnostics.mocap_rate = fs_mocap;

            %% ================================================================
            %  FINAL SUMMARY
            % ================================================================

            fprintf('\n========================================\n');
            fprintf('FINAL SYNCHRONIZATION SUMMARY\n');
            fprintf('========================================\n');

            fprintf( ...
                'Original Mocap samples        : %d\n', ...
                numFrames);

            fprintf( ...
                'Mocap rate                    : %.2f Hz\n', ...
                fs_mocap);

            fprintf( ...
                'Expected Mocap dt             : %.8f s\n', ...
                expectedDt);

            fprintf( ...
                'Maximum measured Mocap dt     : %.8f s\n', ...
                max(dt_mocap));

            fprintf( ...
                'Maximum allowed interpolation : %.8f s\n', ...
                maxAllowedGap);

            fprintf( ...
                'Number of large Mocap gaps    : %d\n', ...
                numel(largeGapIdx));

            fprintf( ...
                'Original Wheatstone targets   : %d\n', ...
                numTargetOriginal);

            fprintf( ...
                'Accepted synchronized samples : %d\n', ...
                numTarget);

            fprintf( ...
                'Rejected synchronized samples : %d\n', ...
                numRejected);

            fprintf( ...
                'Synchronized time range       : %.4f -> %.4f s\n', ...
                t_output(1), ...
                t_output(end));

            fprintf( ...
                'Position interpolation        : LINEAR, GAP-SAFE\n');

            fprintf( ...
                'Orientation interpolation     : Quaternion SLERP\n');

            fprintf( ...
                'Top max interpolation error   : %.12f mm\n', ...
                max(interp_error_top,[],'omitnan'));

            fprintf( ...
                'Top mean interpolation error  : %.12f mm\n', ...
                mean(interp_error_top,'omitnan'));

            fprintf( ...
                'Largest accepted Mocap dt     : %.8f s\n', ...
                max(local_time_gap,[],'omitnan'));

            fprintf( ...
                'Largest accepted segment      : %.6f mm\n', ...
                max(local_segment_length,[],'omitnan'));

            fprintf('========================================\n');
            fprintf('ANALYSIS COMPLETE\n');
            fprintf('========================================\n');

            obj.Data = data;
        end

       %% =================================================================
       % GRAPHING AND THEN MORE GRAPHING
       % ==================================================================
        
        function fig = plotBaseTopDistance(obj)
            fig = figure('Color','w','Name','Base-to-Top Distance');
            ax = axes(fig);
            plot(ax,obj.Data.plot.time_mocap, obj.Data.plot.base_to_top_distance_raw, ...
                'LineWidth',1.5);grid(ax,'on');
            xlabel(ax,'Time (s)');
            ylabel(ax,'Base-Top Distance (mm)');
            title(ax,'Base-to-Top Distance');
        end

        function fig = plotMocapGaps(obj)
            t = obj.Data.plot.time_mocap;
            dt=obj.Data.plot.dt_mocap;

            fig = figure('Color','w','Name','Mocap Sampling Interval / Missing Frame Check');
            ax=axes(fig);
            plot(ax,t(2:end),dt,'LineWidth',1.5,'DisplayName','Measured \Deltat');
            hold(ax,'on');

            yline(ax,obj.Data.diagnostics.expected_mocap_dt,...
                '--','Expected 1/fs','LineWidth',1.5);
            yline(ax,obj.Data.diagnostics.max_allowed_gap,...
                '--','Maximum Allowed Gap','LineWidth',1.5);
            grid(ax,'on'); ...
                xlabel(ax,'Relative Mocap Time (s)'); ...
                ylabel(ax,'\Delta t (s)'); ...
                title(ax,'Mocap Sampling Interval / Missing Frame Check');legend(ax,'Location','best');
        end

        function fig = plotRawPlane(obj,plane,opts)
            if nargin<3
                opts=struct;
            end

            if ~isfield(opts,'plotBodyFrame')
                opts.plotBodyFrame=true;
            end
            if ~isfield(opts,'rawSampleStep')
                opts.rawSampleStep=1;
            end

            switch lower(plane)
                case 'xy',a=1;b=2;xl='Mocap X (mm)';yl='Mocap Y (mm)';nm='XY';
                case 'xz',a=1;b=3;xl='Mocap X (mm)';yl='Mocap Z (mm)';nm='XZ';
                case 'yz',a=2;b=3;xl='Mocap Y (mm)';yl='Mocap Z (mm)';nm='YZ';
                otherwise,error('plane must be xy, xz, or yz.');
            end
            idx = 1:opts.rawSampleStep:size(obj.Data.plot.p_base_raw,1);
            p = obj.Data.plot;
            fig = figure('Color','w','Name',['Raw Mocap ' nm ' Plane']);
            ax = axes(fig);
            hold(ax,'on');
            grid(ax,'on');
            axis(ax,'equal');
            plot(ax,p.p_base_raw(idx,a),p.p_base_raw(idx,b), ...
                '.','MarkerSize',5,'DisplayName','Base');
            if opts.plotBodyFrame
                plot(ax,p.p_body_raw(idx,a),p.p_body_raw(idx,b), ...
                    '.','MarkerSize',5,'DisplayName','Body');
            end
            plot(ax,p.p_top_raw(idx,a),p.p_top_raw(idx,b), ...
                '.','MarkerSize',5,'DisplayName','Top');

            xlabel(ax,xl);
            ylabel(ax,yl);
            title(ax,['Raw Mocap ' nm ' Plane']);
            legend(ax,'Location','best');
        end

        function fig = plotRawRelativeDifferences(obj,opts)
            if nargin<2
                opts = struct;
            end
            if ~isfield(opts,'plotBodyFrame')
                opts.plotBodyFrame = true;
            end

            p = obj.Data.plot;
            t = p.time_mocap;
            db = p.p_body_raw-p.p_base_raw;
            dt = p.p_top_raw-p.p_base_raw;
            fig = figure('Color','w','Name','Raw Position Differences');
            tl = tiledlayout(fig,3,1);
            labs = {'\DeltaX (mm)','\DeltaY (mm)','\DeltaZ (mm)'};

            for j = 1:3
                ax = nexttile(tl,j);
                hold(ax,'on');
                grid(ax,'on');
                if opts.plotBodyFrame
                    plot(ax,t,db(:,j),'LineWidth',1.5,'DisplayName','Body - Base');
                end
                plot(ax,t,dt(:,j),'LineWidth',1.5,'DisplayName','Top - Base');
                ylabel(ax,labs{j});
                legend(ax,'Location','best');
            end
            xlabel(tl,'Time (s)');
        end

        function fig = plotRawTrajectory3D(obj,opts)
            if nargin<2,opts=struct;end
            if ~isfield(opts,'plotBodyFrame')
                opts.plotBodyFrame=true;
            end
            if ~isfield(opts,'rawSampleStep')
                opts.rawSampleStep=1;
            end
            idx = 1:opts.rawSampleStep:size(obj.Data.plot.p_base_raw,1);
            p = obj.Data.plot;
            fig = figure('Color','w','Name','Raw Mocap 3D Position');
            ax = axes(fig);hold(ax,'on');
            grid(ax,'on');
            axis(ax,'equal');
            view(ax,3);
            plot3(ax,p.p_base_raw(idx,1),p.p_base_raw(idx,2),p.p_base_raw(idx,3), ...
                '.','MarkerSize',5,'DisplayName','Base raw');
            if opts.plotBodyFrame
                plot3(ax,p.p_body_raw(idx,1),p.p_body_raw(idx,2),p.p_body_raw(idx,3), ...
                    '.','MarkerSize',5,'DisplayName','Body raw');
            end
            plot3(ax,p.p_top_raw(idx,1),p.p_top_raw(idx,2),p.p_top_raw(idx,3), ...
                '.','MarkerSize',5,'DisplayName','Top raw');
            xlabel(ax,'X (mm)');
            ylabel(ax,'Y (mm)');
            zlabel(ax,'Z (mm)');
            title(ax,'Raw Mocap 3D Position');
            legend(ax,'Location','best');
        end

        function fig=plotRawXYZ(obj,opts)
            if nargin<2
                opts = struct;
            end
            if ~isfield(opts,'plotBodyFrame')
                opts.plotBodyFrame = true;
            end
            t = obj.Data.plot.time_mocap;
            p=obj.Data.plot;
            fig = figure('Color','w','Name','Raw Mocap XYZ vs Time');
            tl = tiledlayout(fig,3,1,'TileSpacing','compact','Padding','compact');
            labs = {'X (mm)','Y (mm)','Z (mm)'};
            for j=1:3
                ax = nexttile(tl,j);
                plot(ax,t,p.p_base_raw(:,j),'LineWidth',1.5,'DisplayName','Base');
                hold(ax,'on');
                if opts.plotBodyFrame
                    plot(ax,t,p.p_body_raw(:,j),'LineWidth',1.5,'DisplayName','Body');
                end
                plot(ax,t,p.p_top_raw(:,j),'LineWidth',1.5,'DisplayName','Top');
                grid(ax,'on');ylabel(ax,labs{j});legend(ax,'Location','best');
            end
            xlabel(tl,'Time (s)');
            title(tl,'Raw Mocap Position');
        end

        function fig=plotSynchronizedCableLengths(obj)
            fig = figure('Color','w','Name','Synchronized Cable Lengths');
            ax = axes(fig);
            plot(ax,obj.Data.t,[obj.Data.Cables.l1 ...
                obj.Data.Cables.l2 ...
                obj.Data.Cables.l3],'LineWidth',1.5);
            grid(ax,'on');
            xlabel(ax,'Relative Time (s)');
            ylabel(ax,'Cable Length');
            title(ax,'Synchronized Cable Lengths');
            legend(ax,{'l1','l2','l3'},'Location','best');
        end

        function fig=plotSynchronizedResistance(obj)
            
            R=[obj.Data.Resistances.R1 obj.Data.Resistances.R2 ...
                obj.Data.Resistances.R3 obj.Data.Resistances.R4 ...
                obj.Data.Resistances.R5 obj.Data.Resistances.R6];

            if strcmpi(obj.resistanceMode, 'absolute')

                yl = 'Resistance (\Omega)';
                plotTitle = 'Synchronized Absolute Resistance';
        
            elseif strcmpi(obj.resistanceMode, 'delta')
        
                yl = '\DeltaR/R_0';
                % plotTitle = 'Synchronized Resistance Change';
        
            else
        
                yl = '|\DeltaR/R_0|';
                plotTitle = 'Synchronized Resistance Readings';
        
            end
            fig = figure('Color','w','Name','Synchronized Resistance Sensors');
            ax = axes(fig);
            plot(ax,obj.Data.t,R,'LineWidth',1.5);
            grid(ax,'on');
            xlabel(ax,'Relative Time (s)');
            ylabel(ax,yl);
            title(ax,plotTitle);
            legend(ax,{'R1','R2','R3','R4','R5','R6'},'Location','best');
            xlim([0,max(obj.Data.t) + 10]);
            set(gca, 'FontName', 'CMU Serif', 'fontSize', 11)
        end

        function fig = plotTopInterpolation3D(obj)
            p = obj.Data.plot;
            fig = figure('Color','w','Name','Top Position Interpolation Check', ...
                'Position',[100 100 1000 800]);
            ax = axes(fig);
            hold(ax,'on');
            grid(ax,'on');
            axis(ax,'equal');
            view(ax,3);
            plot3(ax,p.p_top_common(:,1),p.p_top_common(:,2),p.p_top_common(:,3), ...
                'LineWidth',1.5,'DisplayName','Original Mocap Trajectory');
            plot3(ax,p.p_top_common(:,1),p.p_top_common(:,2),p.p_top_common(:,3), ...
                '.','MarkerSize',6,'HandleVisibility','off');
            plot3(ax,obj.Data.p_top(:,1),obj.Data.p_top(:,2),obj.Data.p_top(:,3), ...
                'o','MarkerSize',4,'LineWidth',1,'DisplayName','Gap-Safe Interpolated Samples');
            xlabel(ax,'X (mm)');
            ylabel(ax,'Y (mm)');
            zlabel(ax,'Z (mm)');
            title(ax,'Original vs Gap-Safe Interpolated Top Trajectory');
            legend(ax,'Location','best');
        end

        function fig=plotTopInterpolationPlane(obj,plane)
            switch lower(plane)
                case 'xy'
                    a = 1;
                    b = 2;
                    xl = 'X (mm)';
                    yl = 'Y (mm)';
                    nm = 'XY';
                case 'xz'
                    a=1;
                    b=3;
                    xl='X (mm)';
                    yl='Z (mm)';
                    nm='XZ';
                case 'yz'
                    a=2;
                    b=3;
                    xl='Y (mm)';
                    yl='Z (mm)';
                    nm='YZ';
                otherwise
                    error('plane must be xy, xz, or yz.');
            end
            p = obj.Data.plot;
            fig = figure('Color','w','Name',[nm ' Interpolation Check']);
            ax = axes(fig);
            hold(ax,'on');
            grid(ax,'on');
            axis(ax,'equal');
            plot(ax,p.p_top_common(:,a),p.p_top_common(:,b), ...
                'LineWidth',1.5,'DisplayName','Original');
            plot(ax,obj.Data.p_top(:,a),obj.Data.p_top(:,b), ...
                'o','MarkerSize',4,'DisplayName','Interpolated');
            xlabel(ax,xl);
            ylabel(ax,yl);
            title(ax,[nm ': Original vs Gap-Safe Interpolated']);
            legend(ax,'Location','best');
        end

        function fig=plotTopInterpolationXYZ(obj)
            p = obj.Data.plot;
            fig = figure('Color','w','Name','Top XYZ Interpolation Check');
            tl = tiledlayout(fig,3,1);
            labs = {'X (mm)','Y (mm)','Z (mm)'};
            for j = 1:3
                ax = nexttile(tl,j);
                plot(ax,p.t_mocap_common,p.p_top_common(:,j), ...
                    'LineWidth',1.5,'DisplayName','Original');
                hold(ax,'on');
                plot(ax,obj.Data.t,obj.Data.p_top(:,j), ...
                    '.','MarkerSize',8,'DisplayName','Interpolated');
                grid(ax,'on');
                ylabel(ax,labs{j});
                title(ax,['Top ' char('X'+j-1)]);
                legend(ax,'Location','best');
            end
            xlabel(tl,'Relative Time (s)');
        end

        function fig=plotTrajectoryComparison(obj,opts)
            if nargin<2
                opts=struct;
            end
            if ~isfield(opts,'plotBodyFrame')
                opts.plotBodyFrame=true;
            end
            p = obj.Data.plot;
            fig = figure('Color','w','Name','Trajectory Synchronization Comparison');
            ax = axes(fig);
            hold(ax,'on');
            grid(ax,'on');
            axis(ax,'equal');
            view(ax,3);
            plot3(ax,p.p_top_common(:,1),p.p_top_common(:,2),p.p_top_common(:,3), ...
                'LineWidth',1.5,'DisplayName',sprintf('Original Top Mocap (%.0f Hz)',obj.Data.diagnostics.mocap_rate));
            plot3(ax,obj.Data.p_top(:,1),obj.Data.p_top(:,2),obj.Data.p_top(:,3), ...
                'o','MarkerSize',4,'DisplayName','Synchronized Top');
            if opts.plotBodyFrame
                plot3(ax,p.p_body_common(:,1),p.p_body_common(:,2),p.p_body_common(:,3), ...
                    'LineWidth',1.5,'DisplayName','Original Body');
                plot3(ax,obj.Data.p_body(:,1),obj.Data.p_body(:,2),obj.Data.p_body(:,3), ...
                    'o','MarkerSize',4,'DisplayName','Synchronized Body');
            end
            [~,i0] = min(abs(obj.Data.t));
            q = obj.Data.p_top(i0,:);
            plot3(ax,q(1),q(2),q(3), ...
                'o','MarkerSize',12,'LineWidth',2,'DisplayName','Motion Start');
            xlabel(ax,'X (mm)');
            ylabel(ax,'Y (mm)');
            zlabel(ax,'Z (mm)');
            title(ax,'Original Mocap vs Gap-Safe Synchronized Trajectory');
            legend(ax,'Location','best');
        end

        function figs = plotSynchronizationDiagnostics(obj,opts)
            if nargin<2
                opts = struct;
            end
            if ~isfield(opts,'plotBodyFrame')
                opts.plotBodyFrame = true;
            end
            if ~isfield(opts,'rawSampleStep')
                opts.rawSampleStep = 1;
            end
            figs.rawXYZ = plotRawXYZ(obj,opts);
            figs.raw3D = plotRawTrajectory3D(obj,opts);
            figs.rawXY = plotRawPlane(obj,'xy',opts);
            figs.rawXZ = plotRawPlane(obj,'xz',opts);
            figs.rawYZ = plotRawPlane(obj,'yz',opts);
            figs.rawRelative = plotRawRelativeDifferences(obj,opts);
            figs.baseTopDistance = plotBaseTopDistance(obj);
            figs.mocapGaps = plotMocapGaps(obj);
            figs.topInterpolation3D = plotTopInterpolation3D(obj);
            figs.topInterpolationXYZ = plotTopInterpolationXYZ(obj);
            figs.topXY = plotTopInterpolationPlane(obj,'xy');
            figs.topXZ = plotTopInterpolationPlane(obj,'xz');
            figs.topYZ = plotTopInterpolationPlane(obj,'yz');
            figs.trajectoryComparison = plotTrajectoryComparison(obj,opts);
            figs.resistance = plotSynchronizedResistance(obj);
            figs.cableLengths = plotSynchronizedCableLengths(obj);
        end

        function animateSynchronizedData(obj, opts)

            %% ================================================================
            %  SYNCHRONIZED MOCAP + RESISTANCE ANIMATION
            % ================================================================

            % ------------------------------------------------
            % Options
            % ------------------------------------------------

            if nargin < 2
                opts = struct();
            end

            if ~isfield(opts,'axisLen')
                opts.axisLen = 80;
            end

            if ~isfield(opts,'animationStep')
                opts.animationStep = 1;
            end

            if ~isfield(opts,'playbackSpeed')
                opts.playbackSpeed = 2;
            end

            if ~isfield(opts,'plotBodyFrame')
                opts.plotBodyFrame = true;
            end


            axisLen = opts.axisLen;
            animationStep = opts.animationStep;
            playbackSpeed = opts.playbackSpeed;
            plotBodyFrame = opts.plotBodyFrame;


            %% ================================================================
            %  PULL SYNCHRONIZED DATA FROM obj.Data
            % ================================================================

            t = obj.Data.t;

            pBase = obj.Data.p_base;
            pTop  = obj.Data.p_top;

            TBase = obj.Data.T_base;
            TTop  = obj.Data.T_top;

            if plotBodyFrame
                pBody = obj.Data.p_body;
                TBody = obj.Data.T_body;
            end


            %% ================================================================
            %  RESISTANCE DATA
            % ================================================================

            R = [ ...
                obj.Data.Resistances.R1, ...
                obj.Data.Resistances.R2, ...
                obj.Data.Resistances.R3, ...
                obj.Data.Resistances.R4, ...
                obj.Data.Resistances.R5, ...
                obj.Data.Resistances.R6 ...
                ];

           

            R1 = R(:,1);
            R2 = R(:,2);
            R3 = R(:,3);
            R4 = R(:,4);
            R5 = R(:,5);
            R6 = R(:,6);


            %% ================================================================
            %  BASIC VALIDATION
            % ================================================================

            numSamples = numel(t);

            if size(pBase,1) ~= numSamples || ...
                    size(pTop,1) ~= numSamples

                error( ...
                    'Position arrays in obj.Data do not match obj.Data.t.');

            end

            if size(TBase,3) ~= numSamples || ...
                    size(TTop,3) ~= numSamples

                error( ...
                    'Transformation arrays in obj.Data do not match obj.Data.t.');

            end

            if plotBodyFrame

                if size(pBody,1) ~= numSamples
                    error( ...
                        'obj.Data.p_body does not match obj.Data.t.');
                end

                if size(TBody,3) ~= numSamples
                    error( ...
                        'obj.Data.T_body does not match obj.Data.t.');
                end

            end


            %% ================================================================
            %  FIGURE
            % ================================================================

            fig = figure( ...
                'Color','w', ...
                'Name','Synchronized Mocap + Resistance Animation', ...
                'Position',[100 100 1400 750]);


            tl = tiledlayout( ...
                fig, ...
                1, ...
                2, ...
                'TileSpacing','compact', ...
                'Padding','compact');


            %% ================================================================
            %  MOCAP AXES
            % ================================================================

            axMocap = nexttile(tl,1);

            hold(axMocap,'on');
            grid(axMocap,'on');
            axis(axMocap,'equal');

            daspect(axMocap,[1 1 1]);
            pbaspect(axMocap,[1 1 1]);
            view(axMocap,3);


            % ------------------------------------------------
            % Determine plotting limits
            % ------------------------------------------------

            allXYZ = [
                pBase;
                pTop
                ];

            if plotBodyFrame

                allXYZ = [
                    allXYZ;
                    pBody
                    ];

            end

            xyzMin = min(allXYZ,[],1);
            xyzMax = max(allXYZ,[],1);

            xyzCenter = (xyzMin + xyzMax) / 2;

            xyzRange = max(xyzMax - xyzMin);

            if xyzRange == 0
                xyzRange = 100;
            end

            xyzHalfRange = 0.6 * xyzRange;


            xlim(axMocap,[ ...
                xyzCenter(1)-xyzHalfRange, ...
                xyzCenter(1)+xyzHalfRange]);

            ylim(axMocap,[ ...
                xyzCenter(2)-xyzHalfRange, ...
                xyzCenter(2)+xyzHalfRange]);

            zlim(axMocap,[ ...
                xyzCenter(3)-xyzHalfRange, ...
                xyzCenter(3)+xyzHalfRange]);


            xlabel(axMocap,'X (mm)');
            ylabel(axMocap,'Y (mm)');
            zlabel(axMocap,'Z (mm)');

            title(axMocap,'Mocap Motion');


            %% ================================================================
            %  CREATE COORDINATE FRAME TRANSFORMS
            % ================================================================

            tBase = hgtransform('Parent',axMocap);

            tTop = hgtransform('Parent',axMocap);

            if plotBodyFrame
                tBody = hgtransform('Parent',axMocap);
            end


            %% ================================================================
            %  BASE COORDINATE AXES
            % ================================================================

            quiver3( ...
                0,0,0, ...
                axisLen,0,0, ...
                'r', ...
                'LineWidth',2, ...
                'Parent',tBase);

            quiver3( ...
                0,0,0, ...
                0,axisLen,0, ...
                'g', ...
                'LineWidth',2, ...
                'Parent',tBase);

            quiver3( ...
                0,0,0, ...
                0,0,axisLen, ...
                'b', ...
                'LineWidth',2, ...
                'Parent',tBase);


            %% ================================================================
            %  BODY COORDINATE AXES
            % ================================================================

            if plotBodyFrame

                quiver3( ...
                    0,0,0, ...
                    axisLen,0,0, ...
                    'r', ...
                    'LineWidth',2, ...
                    'Parent',tBody);

                quiver3( ...
                    0,0,0, ...
                    0,axisLen,0, ...
                    'g', ...
                    'LineWidth',2, ...
                    'Parent',tBody);

                quiver3( ...
                    0,0,0, ...
                    0,0,axisLen, ...
                    'b', ...
                    'LineWidth',2, ...
                    'Parent',tBody);

            end


            %% ================================================================
            %  TOP COORDINATE AXES
            % ================================================================

            quiver3( ...
                0,0,0, ...
                axisLen,0,0, ...
                'r', ...
                'LineWidth',2, ...
                'Parent',tTop);

            quiver3( ...
                0,0,0, ...
                0,axisLen,0, ...
                'g', ...
                'LineWidth',2, ...
                'Parent',tTop);

            quiver3( ...
                0,0,0, ...
                0,0,axisLen, ...
                'b', ...
                'LineWidth',2, ...
                'Parent',tTop);


            %% ================================================================
            %  INITIAL ROBOT CONNECTION
            % ================================================================

            if plotBodyFrame

                hRobot = plot3( ...
                    axMocap, ...
                    [pBase(1,1), pBody(1,1), pTop(1,1)], ...
                    [pBase(1,2), pBody(1,2), pTop(1,2)], ...
                    [pBase(1,3), pBody(1,3), pTop(1,3)], ...
                    'k-', ...
                    'LineWidth',3);

            else

                hRobot = plot3( ...
                    axMocap, ...
                    [pBase(1,1), pTop(1,1)], ...
                    [pBase(1,2), pTop(1,2)], ...
                    [pBase(1,3), pTop(1,3)], ...
                    'k-', ...
                    'LineWidth',3);

            end


            %% ================================================================
            %  INITIAL TRANSFORMS
            % ================================================================

            set(tBase,'Matrix',TBase(:,:,1));
            set(tTop,'Matrix',TTop(:,:,1));

            if plotBodyFrame
                set(tBody,'Matrix',TBody(:,:,1));
            end


            %% ================================================================
            %  RESISTANCE AXES
            % ================================================================

            axResistance = nexttile(tl,2);

            hold(axResistance,'on');
            grid(axResistance,'on');

            hR1 = plot( ...
                axResistance,t,R1, ...
                'LineWidth',1.5);

            hR2 = plot( ...
                axResistance,t,R2, ...
                'LineWidth',1.5);

            hR3 = plot( ...
                axResistance,t,R3, ...
                'LineWidth',1.5);

            hR4 = plot( ...
                axResistance,t,R4, ...
                'LineWidth',1.5);

            hR5 = plot( ...
                axResistance,t,R5, ...
                'LineWidth',1.5);

            hR6 = plot( ...
                axResistance,t,R6, ...
                'LineWidth',1.5);


            xlabel(axResistance,'Relative Time (s)');
            ylabel(axResistance,'Resistance (\Omega)');

            title(axResistance,'Synchronized Resistance');

            legend( ...
                axResistance, ...
                {'R1','R2','R3','R4','R5','R6'}, ...
                'Location','best');


            xlim(axResistance,[t(1),t(end)]);


            %% ================================================================
            %  CURRENT-TIME CURSOR
            % ================================================================

            hCursor = xline( ...
                axResistance, ...
                t(1), ...
                'k--', ...
                'LineWidth',1.5);


            %% ================================================================
            %  CURRENT RESISTANCE POINTS
            % ================================================================

            hP1 = plot( ...
                axResistance, ...
                t(1), ...
                R1(1), ...
                'o', ...
                'Color',hR1.Color, ...
                'MarkerFaceColor',hR1.Color, ...
                'MarkerSize',8, ...
                'HandleVisibility','off');

            hP2 = plot( ...
                axResistance, ...
                t(1), ...
                R2(1), ...
                'o', ...
                'Color',hR2.Color, ...
                'MarkerFaceColor',hR2.Color, ...
                'MarkerSize',8, ...
                'HandleVisibility','off');

            hP3 = plot( ...
                axResistance, ...
                t(1), ...
                R3(1), ...
                'o', ...
                'Color',hR3.Color, ...
                'MarkerFaceColor',hR3.Color, ...
                'MarkerSize',8, ...
                'HandleVisibility','off');

            hP4 = plot( ...
                axResistance, ...
                t(1), ...
                R4(1), ...
                'o', ...
                'Color',hR4.Color, ...
                'MarkerFaceColor',hR4.Color, ...
                'MarkerSize',8, ...
                'HandleVisibility','off');

            hP5 = plot( ...
                axResistance, ...
                t(1), ...
                R5(1), ...
                'o', ...
                'Color',hR5.Color, ...
                'MarkerFaceColor',hR5.Color, ...
                'MarkerSize',8, ...
                'HandleVisibility','off');

            hP6 = plot( ...
                axResistance, ...
                t(1), ...
                R6(1), ...
                'o', ...
                'Color',hR6.Color, ...
                'MarkerFaceColor',hR6.Color, ...
                'MarkerSize',8, ...
                'HandleVisibility','off');


            %% ================================================================
            %  ANIMATION LOOP
            % ================================================================

            fprintf('\nStarting synchronized animation...\n');

            for k = 1:animationStep:numSamples

                if ~ishandle(fig)
                    break;
                end


                currentTime = t(k);


                %% ------------------------------------------------------------
                % Update coordinate frames
                % ------------------------------------------------------------

                set( ...
                    tBase, ...
                    'Matrix', ...
                    TBase(:,:,k));

                set( ...
                    tTop, ...
                    'Matrix', ...
                    TTop(:,:,k));

                if plotBodyFrame

                    set( ...
                        tBody, ...
                        'Matrix', ...
                        TBody(:,:,k));

                end


                %% ------------------------------------------------------------
                % Update robot connection
                % ------------------------------------------------------------

                if plotBodyFrame

                    set( ...
                        hRobot, ...
                        'XData',[ ...
                        pBase(k,1), ...
                        pBody(k,1), ...
                        pTop(k,1)], ...
                        'YData',[ ...
                        pBase(k,2), ...
                        pBody(k,2), ...
                        pTop(k,2)], ...
                        'ZData',[ ...
                        pBase(k,3), ...
                        pBody(k,3), ...
                        pTop(k,3)]);

                else

                    set( ...
                        hRobot, ...
                        'XData',[ ...
                        pBase(k,1), ...
                        pTop(k,1)], ...
                        'YData',[ ...
                        pBase(k,2), ...
                        pTop(k,2)], ...
                        'ZData',[ ...
                        pBase(k,3), ...
                        pTop(k,3)]);

                end


                %% ------------------------------------------------------------
                % Update resistance cursor
                % ------------------------------------------------------------

                hCursor.Value = currentTime;


                %% ------------------------------------------------------------
                % Update resistance markers
                % ------------------------------------------------------------

                set( ...
                    hP1, ...
                    'XData',currentTime, ...
                    'YData',R1(k));

                set( ...
                    hP2, ...
                    'XData',currentTime, ...
                    'YData',R2(k));

                set( ...
                    hP3, ...
                    'XData',currentTime, ...
                    'YData',R3(k));

                set( ...
                    hP4, ...
                    'XData',currentTime, ...
                    'YData',R4(k));

                set( ...
                    hP5, ...
                    'XData',currentTime, ...
                    'YData',R5(k));

                set( ...
                    hP6, ...
                    'XData',currentTime, ...
                    'YData',R6(k));


                %% ------------------------------------------------------------
                % Update titles
                % ------------------------------------------------------------

                title( ...
                    axMocap, ...
                    sprintf( 'Mocap Motion — t = %.3f s', ...
                    currentTime));

                if strcmpi(obj.resistanceMode,'delta')

                    title( ...
                        axResistance, ...
                        sprintf('Mocap Sensors — DeltaR — t = %.3f s', ...
                        currentTime));

                else

                    title( ...
                        axResistance, ...
                        sprintf('Mocap Sensors — t = %.3f s', ...
                        currentTime));

                end


                %% ------------------------------------------------------------
                % Draw
                % ------------------------------------------------------------

                drawnow;


                %% ------------------------------------------------------------
                % Playback timing
                % ------------------------------------------------------------

                nextK = k + animationStep;

                if nextK <= numSamples

                    dtAnimation = ...
                        t(nextK) - t(k);

                    if dtAnimation > 0

                        pause( ...
                            dtAnimation / playbackSpeed);

                    end

                end

            end


            fprintf('Synchronized animation complete.\n');

        end

    end

end