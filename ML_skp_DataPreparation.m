clear; clc; close all;

%% ========================================================================
% 1. CONFIGURATION
% ========================================================================

data_path = pwd;

dataset_file = fullfile(data_path, ...
    'ML_Data', 'Protocol2_Dataset.mat');

output_dir = fullfile(data_path, 'ML_SKP_Data');

if ~exist(output_dir,'dir')
    mkdir(output_dir);
end

assert(isfile(dataset_file), ...
    'Original dataset not found. Run ML_DataPreparation.m first.');

assert(exist('lsqnonlin','file')~=0, ...
    'Optimization Toolbox is required.');

%% ------------------------------------------------------------------------
% Inverse kinematics configuration
% -------------------------------------------------------------------------

% Reference length for normalizing position errors (mm).
config.positionScale = 80;

% Relative orientation loss weight.
%
% 0   = position-only fitting
% 0.1 = prioritize position
% 1.0 = position and orientation fitting
%
config.rotationWeight = 1.0;

% Arc length bounds for each segment (mm).
config.sMin = 1;
config.sMax = 200;

% Bounds on individual bending-angle components (rad).
config.thetaComponentMax = pi;

% Curvature tolerance (1/mm).
config.kappaTolerance = 1e-8;

% Number of optimization iterations per frame.
config.maxIterations = 100;

config.maxFunctionEvaluations = 500;

config.functionTolerance = 1e-10;

config.stepTolerance = 1e-10;

% Use previous fitted frame as an additional initial guess.
config.usePreviousSolution = true;

% Evaluation interval.
% All valid frames are retained in the dataset.
% These settings only affect the reported fitting errors.

IGNORE_FIRST_SECONDS = 0;
IGNORE_LAST_SECONDS = 0;

% Visualization settings.
SAVE_FIGURES = true;
SHOW_FIGURES = true;

if SHOW_FIGURES
    figure_visibility = 'on';
else
    figure_visibility = 'off';
end

%% ========================================================================
% 2. LOAD EXISTING SYNCHRONIZED DATASET
% ========================================================================

D = load(dataset_file);

experiments = D.experiments;

experiment_indices = 1:numel(experiments);

fprintf('\n========================================\n');
fprintf('SKP DATA PREPARATION\n');
fprintf('========================================\n');

fprintf('Number of experiments: %d\n', ...
    numel(experiment_indices));

fprintf('Position scale: %.2f mm\n', ...
    config.positionScale);

fprintf('Orientation weight: %.4f\n', ...
    config.rotationWeight);

%% ========================================================================
% 3. OPTIMIZATION OPTIONS
% ========================================================================

options = optimoptions('lsqnonlin', ...
    'Display','off', ...
    'MaxIterations',config.maxIterations, ...
    'MaxFunctionEvaluations',config.maxFunctionEvaluations, ...
    'FunctionTolerance',config.functionTolerance, ...
    'StepTolerance',config.stepTolerance, ...
    'OptimalityTolerance',1e-9, ...
    'FiniteDifferenceType','central', ...
    'TypicalX',[config.positionScale,1,1]);

% Optimization variables:
%
% u(1) = s
% u(2) = theta_x = s*kappa*cos(phi)
% u(3) = theta_y = s*kappa*sin(phi)

lb = [
    config.sMin
    -config.thetaComponentMax
    -config.thetaComponentMax
].';

ub = [
    config.sMax
    config.thetaComponentMax
    config.thetaComponentMax
].';

%% ========================================================================
% 4. EXTRACT SKP FROM MOCAP FOR EACH EXPERIMENT
% ========================================================================

fit_summary = table();

for i = experiment_indices

    fprintf('\n========================================\n');
    fprintf('EXPERIMENT %d\n',i);
    fprintf('========================================\n');

    fprintf('Subset: %s\n', ...
        char(string(experiments(i).subset)));

    fprintf('Mocap: %s\n', ...
        char(string(experiments(i).mocap)));

    %% --------------------------------------------------------------------
    % 4.1 Read existing synchronized data
    % ---------------------------------------------------------------------

    X = double(experiments(i).X);

    t = experiments(i).t(:);

    T1_GT = double(experiments(i).T1_GT);

    T2_GT = double(experiments(i).T2_GT);

    N = size(X,1);

    assert(size(X,2)==6);

    assert(numel(t)==N);

    assert(size(T1_GT,3)==N);

    assert(size(T2_GT,3)==N);

    assert(all(isfinite(X(:))));

    assert(all(isfinite(t)));

    fprintf('Number of samples: %d\n',N);

    %% --------------------------------------------------------------------
    % 4.2 Initialize storage
    % ---------------------------------------------------------------------

    % Physical parameters:
    % [s, kappa, phi]

    SKP_bottom = nan(N,3);
    SKP_top = nan(N,3);

    % ML parameters:
    % [s, kappa_x, kappa_y]

    curvature_bottom = nan(N,3);
    curvature_top = nan(N,3);

    % Internal optimization parameters:
    % [s, theta_x, theta_y]

    bending_bottom = nan(N,3);
    bending_top = nan(N,3);

    % Fitted transformation matrices.

    T1_fit = nan(4,4,N);
    T2_fit = nan(4,4,N);

    T_body_fit = nan(4,4,N);
    T_top_fit = nan(4,4,N);

    % Optimization diagnostics.

    objective_bottom = nan(N,1);
    objective_top = nan(N,1);

    exitflag_bottom = nan(N,1);
    exitflag_top = nan(N,1);

    iterations_bottom = nan(N,1);
    iterations_top = nan(N,1);

    previous_bottom = [];
    previous_top = [];

    experiment_timer = tic;

    %% --------------------------------------------------------------------
    % 4.3 Fit each Mocap frame
    % ---------------------------------------------------------------------

    for k = 1:N

        %% Bottom segment

        T_GT = T1_GT(:,:,k);

        if all(isfinite(T_GT(:)))

            [u_bottom,T_bottom,info_bottom] = ...
                fitConstantCurvature( ...
                    T_GT, ...
                    previous_bottom, ...
                    config, ...
                    lb,ub,options);

            [skp_bottom,curv_bottom] = ...
                convertBendingParameters( ...
                    u_bottom,config.kappaTolerance);

            SKP_bottom(k,:) = skp_bottom;

            curvature_bottom(k,:) = curv_bottom;

            bending_bottom(k,:) = u_bottom;

            T1_fit(:,:,k) = T_bottom;

            T_body_fit(:,:,k) = T_bottom;

            objective_bottom(k) = info_bottom.resnorm;

            exitflag_bottom(k) = info_bottom.exitflag;

            iterations_bottom(k) = info_bottom.iterations;

            if info_bottom.exitflag > 0
                previous_bottom = u_bottom;
            end

        end

        %% Top segment relative to bottom segment

        T_GT = T2_GT(:,:,k);

        if all(isfinite(T_GT(:)))

            [u_top,T_top_local,info_top] = ...
                fitConstantCurvature( ...
                    T_GT, ...
                    previous_top, ...
                    config, ...
                    lb,ub,options);

            [skp_top,curv_top] = ...
                convertBendingParameters( ...
                    u_top,config.kappaTolerance);

            SKP_top(k,:) = skp_top;

            curvature_top(k,:) = curv_top;

            bending_top(k,:) = u_top;

            T2_fit(:,:,k) = T_top_local;

            objective_top(k) = info_top.resnorm;

            exitflag_top(k) = info_top.exitflag;

            iterations_top(k) = info_top.iterations;

            if info_top.exitflag > 0
                previous_top = u_top;
            end

        end

        %% Global top transformation relative to base

        A = T1_fit(:,:,k);
        B = T2_fit(:,:,k);

        if all(isfinite(A(:))) && all(isfinite(B(:)))

            T_top_fit(:,:,k) = A*B;

        end

        %% Progress information

        if mod(k,100)==0 || k==N

            fprintf(['Frame %5d / %5d | ', ...
                'Progress: %6.2f%% | ', ...
                'Elapsed: %.1f s\n'], ...
                k,N,100*k/N,toc(experiment_timer));

        end

    end

    %% --------------------------------------------------------------------
    % 4.4 Combine bottom and top parameters
    % ---------------------------------------------------------------------

    % Physical SKP representation:
    %
    % Column 1: Bottom s
    % Column 2: Bottom kappa
    % Column 3: Bottom phi
    % Column 4: Top s
    % Column 5: Top kappa
    % Column 6: Top phi

    Y_skp = [
        SKP_bottom,SKP_top
    ];

    % ML training representation:
    %
    % Column 1: Bottom s
    % Column 2: Bottom kappa_x
    % Column 3: Bottom kappa_y
    % Column 4: Top s
    % Column 5: Top kappa_x
    % Column 6: Top kappa_y

    Y_curvature = [
        curvature_bottom,curvature_top
    ];

    % Alternative bending-angle representation.

    Y_bending = [
        bending_bottom,bending_top
    ];

    %% --------------------------------------------------------------------
    % 4.5 Original Mocap transformations
    % ---------------------------------------------------------------------

    T_body_GT = T1_GT;

    T_top_GT = nan(4,4,N);

    for k = 1:N

        T_top_GT(:,:,k) = ...
            T1_GT(:,:,k)*T2_GT(:,:,k);

    end

    %% --------------------------------------------------------------------
    % 4.6 Identify valid fitting results
    % ---------------------------------------------------------------------

    valid = ...
        all(isfinite(Y_skp),2) ...
        & all(isfinite(Y_curvature),2) ...
        & all(isfinite(Y_bending),2) ...
        & all(isfinite(X),2) ...
        & isfinite(t) ...
        & exitflag_bottom>0 ...
        & exitflag_top>0;

    num_valid = sum(valid);

    fprintf('\nValid fitted samples: %d / %d\n', ...
        num_valid,N);

    fprintf('Excluded samples: %d\n',N-num_valid);

    assert(num_valid>0, ...
        'No valid fitted samples in experiment %d.',i);

    %% --------------------------------------------------------------------
    % 4.7 Evaluation mask
    % ---------------------------------------------------------------------

    eval_mask = valid ...
        & t>=t(1)+IGNORE_FIRST_SECONDS ...
        & t<=t(end)-IGNORE_LAST_SECONDS;

    assert(any(eval_mask), ...
        'No samples remain in the evaluation interval.');

    %% --------------------------------------------------------------------
    % 4.8 Calculate fitting errors
    % ---------------------------------------------------------------------

    body_error = calculateTransformError( ...
        T_body_fit,T_body_GT,eval_mask);

    top_local_error = calculateTransformError( ...
        T2_fit,T2_GT,eval_mask);

    top_error = calculateTransformError( ...
        T_top_fit,T_top_GT,eval_mask);

    fprintf('\n----------------------------------------\n');
    fprintf('CONSTANT-CURVATURE FITTING ERROR\n');
    fprintf('----------------------------------------\n');

    fprintf('Bottom position RMSE: %.4f mm\n', ...
        body_error.positionRMSE);

    fprintf('Bottom X RMSE: %.4f mm\n', ...
        body_error.xyzRMSE(1));

    fprintf('Bottom Y RMSE: %.4f mm\n', ...
        body_error.xyzRMSE(2));

    fprintf('Bottom Z RMSE: %.4f mm\n', ...
        body_error.xyzRMSE(3));

    fprintf('Bottom orientation RMSE: %.4f deg\n', ...
        body_error.rotationRMSE);

    fprintf('\nTop local position RMSE: %.4f mm\n', ...
        top_local_error.positionRMSE);

    fprintf('Top local X RMSE: %.4f mm\n', ...
        top_local_error.xyzRMSE(1));

    fprintf('Top local Y RMSE: %.4f mm\n', ...
        top_local_error.xyzRMSE(2));

    fprintf('Top local Z RMSE: %.4f mm\n', ...
        top_local_error.xyzRMSE(3));

    fprintf('Top local orientation RMSE: %.4f deg\n', ...
        top_local_error.rotationRMSE);

    fprintf('\nGlobal top position RMSE: %.4f mm\n', ...
        top_error.positionRMSE);

    fprintf('Global top X RMSE: %.4f mm\n', ...
        top_error.xyzRMSE(1));

    fprintf('Global top Y RMSE: %.4f mm\n', ...
        top_error.xyzRMSE(2));

    fprintf('Global top Z RMSE: %.4f mm\n', ...
        top_error.xyzRMSE(3));

    fprintf('Global top orientation RMSE: %.4f deg\n', ...
        top_error.rotationRMSE);

    %% --------------------------------------------------------------------
    % 4.9 Store experiment results
    %
    % Preserve original fields from the synchronized dataset.
    % ---------------------------------------------------------------------

    experiments(i).Y_pose = experiments(i).Y;

    experiments(i).Y_skp = Y_skp;

    experiments(i).Y_curvature = Y_curvature;

    experiments(i).Y_bending = Y_bending;

    experiments(i).SKP_bottom = SKP_bottom;

    experiments(i).SKP_top = SKP_top;

    experiments(i).curvature_bottom = curvature_bottom;

    experiments(i).curvature_top = curvature_top;

    experiments(i).bending_bottom = bending_bottom;

    experiments(i).bending_top = bending_top;

    experiments(i).T1_fit = T1_fit;

    experiments(i).T2_fit = T2_fit;

    experiments(i).T_body_fit = T_body_fit;

    experiments(i).T_top_fit = T_top_fit;

    experiments(i).T_body_GT = T_body_GT;

    experiments(i).T_top_GT = T_top_GT;

    experiments(i).objective_bottom = objective_bottom;

    experiments(i).objective_top = objective_top;

    experiments(i).exitflag_bottom = exitflag_bottom;

    experiments(i).exitflag_top = exitflag_top;

    experiments(i).iterations_bottom = iterations_bottom;

    experiments(i).iterations_top = iterations_top;

    experiments(i).valid_skp = valid;

    experiments(i).eval_mask_skp = eval_mask;

    experiments(i).body_fit_error = body_error;

    experiments(i).top_local_fit_error = top_local_error;

    experiments(i).top_fit_error = top_error;

    experiments(i).N_skp = num_valid;

    experiments(i).fitting_time = toc(experiment_timer);

    %% --------------------------------------------------------------------
    % 4.10 Summary table
    % ---------------------------------------------------------------------

    new_row = table( ...
        i, ...
        string(experiments(i).subset), ...
        N, ...
        num_valid, ...
        sum(eval_mask), ...
        body_error.positionRMSE, ...
        body_error.xyzRMSE(1), ...
        body_error.xyzRMSE(2), ...
        body_error.xyzRMSE(3), ...
        body_error.rotationRMSE, ...
        top_local_error.positionRMSE, ...
        top_local_error.xyzRMSE(1), ...
        top_local_error.xyzRMSE(2), ...
        top_local_error.xyzRMSE(3), ...
        top_local_error.rotationRMSE, ...
        top_error.positionRMSE, ...
        top_error.xyzRMSE(1), ...
        top_error.xyzRMSE(2), ...
        top_error.xyzRMSE(3), ...
        top_error.rotationRMSE, ...
        mean(objective_bottom(valid)), ...
        mean(objective_top(valid)), ...
        toc(experiment_timer), ...
        'VariableNames',{ ...
            'Experiment', ...
            'Subset', ...
            'Total_Samples', ...
            'Valid_Samples', ...
            'Evaluation_Samples', ...
            'Body_RMSE_mm', ...
            'Body_X_RMSE_mm', ...
            'Body_Y_RMSE_mm', ...
            'Body_Z_RMSE_mm', ...
            'Body_Rotation_RMSE_deg', ...
            'Top_Local_RMSE_mm', ...
            'Top_Local_X_RMSE_mm', ...
            'Top_Local_Y_RMSE_mm', ...
            'Top_Local_Z_RMSE_mm', ...
            'Top_Local_Rotation_RMSE_deg', ...
            'Top_Global_RMSE_mm', ...
            'Top_Global_X_RMSE_mm', ...
            'Top_Global_Y_RMSE_mm', ...
            'Top_Global_Z_RMSE_mm', ...
            'Top_Global_Rotation_RMSE_deg', ...
            'Bottom_Mean_Objective', ...
            'Top_Mean_Objective', ...
            'Fitting_Time_sec'});

    fit_summary = [fit_summary;new_row];

    fprintf('\nExperiment %d completed in %.2f seconds.\n', ...
        i,toc(experiment_timer));

end

%% ========================================================================
% 5. CREATE TRAINING, VALIDATION AND TEST DATASETS
%
% Preserve original experiment-level splitting.
% ========================================================================

X_train = zeros(0,6);
X_val = zeros(0,6);
X_test = zeros(0,6);

Y_train = zeros(0,6);
Y_val = zeros(0,6);
Y_test = zeros(0,6);

Y_skp_train = zeros(0,6);
Y_skp_val = zeros(0,6);
Y_skp_test = zeros(0,6);

Y_bending_train = zeros(0,6);
Y_bending_val = zeros(0,6);
Y_bending_test = zeros(0,6);

Y_pose_train = zeros(0,14);
Y_pose_val = zeros(0,14);
Y_pose_test = zeros(0,14);

ID_train = zeros(0,1);
ID_val = zeros(0,1);
ID_test = zeros(0,1);

Frame_train = zeros(0,1);
Frame_val = zeros(0,1);
Frame_test = zeros(0,1);

for i = experiment_indices

    valid = experiments(i).valid_skp;

    X = experiments(i).X(valid,:);

    Y = experiments(i).Y_curvature(valid,:);

    Y_skp = experiments(i).Y_skp(valid,:);

    Y_bending = experiments(i).Y_bending(valid,:);

    Y_pose = experiments(i).Y_pose(valid,:);

    N = size(X,1);

    IDs = repmat(i,N,1);

    frames = find(valid);

    subset = lower(string(experiments(i).subset));

    switch subset

        case "train"

            X_train = [X_train;X];

            Y_train = [Y_train;Y];

            Y_skp_train = [Y_skp_train;Y_skp];

            Y_bending_train = [Y_bending_train;Y_bending];

            Y_pose_train = [Y_pose_train;Y_pose];

            ID_train = [ID_train;IDs];

            Frame_train = [Frame_train;frames];

        case {"validation","val"}

            X_val = [X_val;X];

            Y_val = [Y_val;Y];

            Y_skp_val = [Y_skp_val;Y_skp];

            Y_bending_val = [Y_bending_val;Y_bending];

            Y_pose_val = [Y_pose_val;Y_pose];

            ID_val = [ID_val;IDs];

            Frame_val = [Frame_val;frames];

        case "test"

            X_test = [X_test;X];

            Y_test = [Y_test;Y];

            Y_skp_test = [Y_skp_test;Y_skp];

            Y_bending_test = [Y_bending_test;Y_bending];

            Y_pose_test = [Y_pose_test;Y_pose];

            ID_test = [ID_test;IDs];

            Frame_test = [Frame_test;frames];

        otherwise

            error('Unknown subset for experiment %d.',i);

    end

end

assert(~isempty(X_train));
assert(~isempty(X_val));
assert(~isempty(X_test));

assert(size(X_train,1)==size(Y_train,1));
assert(size(X_val,1)==size(Y_val,1));
assert(size(X_test,1)==size(Y_test,1));

assert(isempty(intersect(unique(ID_train),unique(ID_val))));
assert(isempty(intersect(unique(ID_train),unique(ID_test))));
assert(isempty(intersect(unique(ID_val),unique(ID_test))));

%% ========================================================================
% 6. DATASET SUMMARY
% ========================================================================

fprintf('\n========================================\n');
fprintf('FINAL SKP DATASET\n');
fprintf('========================================\n');

fprintf('Training samples:   %d\n',size(X_train,1));

fprintf('Validation samples: %d\n',size(X_val,1));

fprintf('Test samples:       %d\n',size(X_test,1));

fprintf('Input dimension:    %d\n',size(X_train,2));

fprintf('Output dimension:   %d\n',size(Y_train,2));

fprintf('\nTraining experiments:\n');
disp(unique(ID_train).');

fprintf('Validation experiments:\n');
disp(unique(ID_val).');

fprintf('Test experiments:\n');
disp(unique(ID_test).');

%% ========================================================================
% 7. PARAMETER STATISTICS
% ========================================================================

parameter_names = [
    "Bottom s"
    "Bottom kappa_x"
    "Bottom kappa_y"
    "Top s"
    "Top kappa_x"
    "Top kappa_y"
];

parameter_units = [
    "mm"
    "1/mm"
    "1/mm"
    "mm"
    "1/mm"
    "1/mm"
];

parameter_summary = table();

subset_names = [
    "Training"
    "Validation"
    "Test"
];

target_sets = {
    Y_train
    Y_val
    Y_test
};

for j = 1:3

    Y = target_sets{j};

    new_table = table( ...
        repmat(subset_names(j),6,1), ...
        parameter_names, ...
        parameter_units, ...
        mean(Y,1).', ...
        std(Y,0,1).', ...
        min(Y,[],1).', ...
        max(Y,[],1).', ...
        (max(Y,[],1)-min(Y,[],1)).', ...
        'VariableNames',{ ...
            'Subset', ...
            'Parameter', ...
            'Unit', ...
            'Mean', ...
            'Std', ...
            'Min', ...
            'Max', ...
            'Range'});

    parameter_summary = [
        parameter_summary
        new_table
    ];

end

fprintf('\n========================================\n');
fprintf('TRAINING PARAMETER STATISTICS\n');
fprintf('========================================\n');

disp(parameter_summary( ...
    parameter_summary.Subset=="Training",:));

%% ========================================================================
% 8. SAVE DATASET BEFORE GENERATING FIGURES
% ========================================================================

input_names = [
    "R1","R2","R3","R4","R5","R6"
];

output_names = [
    "s_bottom"
    "kappa_x_bottom"
    "kappa_y_bottom"
    "s_top"
    "kappa_x_top"
    "kappa_y_top"
];

skp_output_names = [
    "s_bottom"
    "kappa_bottom"
    "phi_bottom"
    "s_top"
    "kappa_top"
    "phi_top"
];

bending_output_names = [
    "s_bottom"
    "theta_x_bottom"
    "theta_y_bottom"
    "s_top"
    "theta_x_top"
    "theta_y_top"
];

target_representation = 'curvature_components';

output_file = fullfile(output_dir, ...
    'Protocol2_SKP_Dataset.mat');

save(output_file, ...
    'experiments', ...
    'X_train','X_val','X_test', ...
    'Y_train','Y_val','Y_test', ...
    'Y_skp_train','Y_skp_val','Y_skp_test', ...
    'Y_bending_train','Y_bending_val','Y_bending_test', ...
    'Y_pose_train','Y_pose_val','Y_pose_test', ...
    'ID_train','ID_val','ID_test', ...
    'Frame_train','Frame_val','Frame_test', ...
    'input_names', ...
    'output_names', ...
    'skp_output_names', ...
    'bending_output_names', ...
    'target_representation', ...
    'fit_summary', ...
    'parameter_summary', ...
    'config', ...
    'IGNORE_FIRST_SECONDS', ...
    'IGNORE_LAST_SECONDS', ...
    '-v7.3');

writetable(fit_summary, ...
    fullfile(output_dir,'Mocap_SKP_Fitting_Summary.csv'));

writetable(parameter_summary, ...
    fullfile(output_dir,'SKP_Parameter_Summary.csv'));

fprintf('\nDataset saved to:\n%s\n',output_file);

%% ========================================================================
% 9. VISUALIZATION FOR EACH EXPERIMENT
% ========================================================================

colors = [
    0.0000,0.4470,0.7410
    0.8500,0.3250,0.0980
    0.4660,0.6740,0.1880
];

axis_names = {'X','Y','Z'};

for i = experiment_indices

    E = experiments(i);

    t = E.t(:);

    valid = E.valid_skp;

    subset_name = string(E.subset);

    SKP_bottom = E.SKP_bottom;

    SKP_top = E.SKP_top;

    curvature_bottom = E.curvature_bottom;

    curvature_top = E.curvature_top;

    % Hide unsuccessful fitting frames in visualization.

    SKP_bottom(~valid,:) = NaN;
    SKP_top(~valid,:) = NaN;

    curvature_bottom(~valid,:) = NaN;
    curvature_top(~valid,:) = NaN;

    P_body_GT = extractPosition(E.T_body_GT);

    P_body_fit = extractPosition(E.T_body_fit);

    P_top_GT = extractPosition(E.T_top_GT);

    P_top_fit = extractPosition(E.T_top_fit);

    P_top_local_GT = extractPosition(E.T2_GT);

    P_top_local_fit = extractPosition(E.T2_fit);

    P_body_fit(~valid,:) = NaN;
    P_top_fit(~valid,:) = NaN;
    P_top_local_fit(~valid,:) = NaN;

    %% ====================================================================
    % FIGURE 1: RAW SKP PARAMETERS
    % =====================================================================

    fig = figure( ...
        'Color','w', ...
        'Name',sprintf('Experiment %d SKP',i), ...
        'Visible',figure_visibility, ...
        'Position',[100,100,1300,850]);

    tl = tiledlayout(3,2, ...
        'TileSpacing','compact', ...
        'Padding','compact');

    title(tl,sprintf( ...
        'Experiment %d (%s): Mocap-Derived SKP', ...
        i,char(subset_name)));

    skp_names = {
        'Arc Length s'
        'Curvature \kappa'
        'Bending Direction \phi'
    };

    skp_units = {
        's (mm)'
        '\kappa (mm^{-1})'
        '\phi (deg)'
    };

    for j = 1:3

        bottom_data = SKP_bottom(:,j);

        top_data = SKP_top(:,j);

        if j==3

            bottom_data = rad2deg(bottom_data);

            top_data = rad2deg(top_data);

            % Bending direction is undefined near zero curvature.

            bottom_data( ...
                SKP_bottom(:,2)<config.kappaTolerance) = NaN;

            top_data( ...
                SKP_top(:,2)<config.kappaTolerance) = NaN;

        end

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,bottom_data, ...
            'Color',colors(j,:), ...
            'LineWidth',1.5);

        title(ax,['Bottom: ',skp_names{j}]);

        ylabel(ax,skp_units{j});

        if j==3
            xlabel(ax,'Time (s)');
            ylim(ax,[-180,180]);
        end

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,top_data, ...
            'Color',colors(j,:), ...
            'LineWidth',1.5);

        title(ax,['Top: ',skp_names{j}]);

        ylabel(ax,skp_units{j});

        if j==3
            xlabel(ax,'Time (s)');
            ylim(ax,[-180,180]);
        end

    end

    saveResultFigure(fig,output_dir, ...
        sprintf('Experiment_%d_SKP',i), ...
        SAVE_FIGURES);

    %% ====================================================================
    % FIGURE 2: ML TRAINING TARGETS
    % =====================================================================

    fig = figure( ...
        'Color','w', ...
        'Name',sprintf('Experiment %d Curvature Targets',i), ...
        'Visible',figure_visibility, ...
        'Position',[100,100,1300,850]);

    tl = tiledlayout(3,2, ...
        'TileSpacing','compact', ...
        'Padding','compact');

    title(tl,sprintf( ...
        'Experiment %d: ML Training Targets',i));

    target_labels = {
        'Arc Length s (mm)'
        '\kappa_x (mm^{-1})'
        '\kappa_y (mm^{-1})'
    };

    for j = 1:3

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,curvature_bottom(:,j), ...
            'Color',colors(j,:), ...
            'LineWidth',1.5);

        title(ax,['Bottom: ',target_labels{j}]);

        ylabel(ax,target_labels{j});

        if j==3
            xlabel(ax,'Time (s)');
        end

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,curvature_top(:,j), ...
            'Color',colors(j,:), ...
            'LineWidth',1.5);

        title(ax,['Top: ',target_labels{j}]);

        ylabel(ax,target_labels{j});

        if j==3
            xlabel(ax,'Time (s)');
        end

    end

    saveResultFigure(fig,output_dir, ...
        sprintf('Experiment_%d_Curvature_Targets',i), ...
        SAVE_FIGURES);

    %% ====================================================================
    % FIGURE 3: MOCAP VS FITTED CONSTANT-CURVATURE XYZ
    %
    % Both positions relative to base.
    % =====================================================================

    fig = figure( ...
        'Color','w', ...
        'Name',sprintf('Experiment %d XYZ Fitting',i), ...
        'Visible',figure_visibility, ...
        'Position',[100,100,1400,850]);

    tl = tiledlayout(3,2, ...
        'TileSpacing','compact', ...
        'Padding','compact');

    title(tl,sprintf( ...
        'Experiment %d: Mocap vs Constant-Curvature Fit',i));

    for j = 1:3

        % Bottom segment.

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,P_body_GT(:,j), ...
            'k','LineWidth',2);

        plot(ax,t,P_body_fit(:,j), ...
            'Color',colors(1,:), ...
            'LineWidth',1.5);

        title(ax,sprintf( ...
            'Body %s | RMSE = %.3f mm', ...
            axis_names{j}, ...
            E.body_fit_error.xyzRMSE(j)));

        ylabel(ax,[axis_names{j},' (mm)']);

        if j==1

            legend(ax,{'Mocap','SKP Fit'}, ...
                'Location','best');

        end

        if j==3
            xlabel(ax,'Time (s)');
        end

        % Global top segment.

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,P_top_GT(:,j), ...
            'k','LineWidth',2);

        plot(ax,t,P_top_fit(:,j), ...
            'Color',colors(2,:), ...
            'LineWidth',1.5);

        title(ax,sprintf( ...
            'Top %s | RMSE = %.3f mm', ...
            axis_names{j}, ...
            E.top_fit_error.xyzRMSE(j)));

        ylabel(ax,[axis_names{j},' (mm)']);

        if j==1

            legend(ax,{'Mocap','SKP Fit'}, ...
                'Location','best');

        end

        if j==3
            xlabel(ax,'Time (s)');
        end

    end

    saveResultFigure(fig,output_dir, ...
        sprintf('Experiment_%d_XYZ_Fitting',i), ...
        SAVE_FIGURES);

    %% ====================================================================
    % FIGURE 4: TOP LOCAL XYZ FITTING
    %
    % Top relative to bottom.
    % =====================================================================

    fig = figure( ...
        'Color','w', ...
        'Name',sprintf('Experiment %d Top Local Fitting',i), ...
        'Visible',figure_visibility, ...
        'Position',[100,100,1200,850]);

    tl = tiledlayout(3,1, ...
        'TileSpacing','compact', ...
        'Padding','compact');

    title(tl,sprintf( ...
        'Experiment %d: Top Local Constant-Curvature Fit',i));

    for j = 1:3

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,P_top_local_GT(:,j), ...
            'k','LineWidth',2);

        plot(ax,t,P_top_local_fit(:,j), ...
            'Color',colors(2,:), ...
            'LineWidth',1.5);

        title(ax,sprintf( ...
            'Top Local %s | RMSE = %.3f mm', ...
            axis_names{j}, ...
            E.top_local_fit_error.xyzRMSE(j)));

        ylabel(ax,[axis_names{j},' (mm)']);

        if j==1

            legend(ax,{'Mocap','SKP Fit'}, ...
                'Location','best');

        end

        if j==3
            xlabel(ax,'Time (s)');
        end

    end

    saveResultFigure(fig,output_dir, ...
        sprintf('Experiment_%d_Top_Local_Fitting',i), ...
        SAVE_FIGURES);

    %% ====================================================================
    % FIGURE 5: POSITION AND ORIENTATION FITTING ERRORS
    % =====================================================================

    fig = figure( ...
        'Color','w', ...
        'Name',sprintf('Experiment %d Fitting Errors',i), ...
        'Visible',figure_visibility, ...
        'Position',[100,100,1500,800]);

    tl = tiledlayout(2,3, ...
        'TileSpacing','compact', ...
        'Padding','compact');

    title(tl,sprintf( ...
        'Experiment %d: Constant-Curvature Fitting Errors',i));

    error_sets = {
        E.body_fit_error
        E.top_local_fit_error
        E.top_fit_error
    };

    segment_names = {
        'Bottom'
        'Top Local'
        'Top Global'
    };

    for j = 1:3

        M = error_sets{j};

        ax = nexttile(j);

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,M.positionError, ...
            'Color',colors(j,:), ...
            'LineWidth',1.4);

        title(ax,sprintf( ...
            '%s Position | RMSE %.3f mm', ...
            segment_names{j},M.positionRMSE));

        ylabel(ax,'Position Error (mm)');

        ax = nexttile(j+3);

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,M.rotationError, ...
            'Color',colors(j,:), ...
            'LineWidth',1.4);

        title(ax,sprintf( ...
            '%s Orientation | RMSE %.3f deg', ...
            segment_names{j},M.rotationRMSE));

        xlabel(ax,'Time (s)');

        ylabel(ax,'Orientation Error (deg)');

    end

    saveResultFigure(fig,output_dir, ...
        sprintf('Experiment_%d_Fitting_Errors',i), ...
        SAVE_FIGURES);

    %% ====================================================================
    % FIGURE 6: 3D TRAJECTORY COMPARISON
    % =====================================================================

    fig = figure( ...
        'Color','w', ...
        'Name',sprintf('Experiment %d 3D Trajectory',i), ...
        'Visible',figure_visibility, ...
        'Position',[100,100,1300,600]);

    tl = tiledlayout(1,2, ...
        'TileSpacing','compact', ...
        'Padding','compact');

    title(tl,sprintf( ...
        'Experiment %d: 3D Trajectory Fitting',i));

    ax = nexttile;

    hold(ax,'on');
    grid(ax,'on');
    box(ax,'on');

    plot3(ax, ...
        P_body_GT(:,1), ...
        P_body_GT(:,2), ...
        P_body_GT(:,3), ...
        'k','LineWidth',2);

    plot3(ax, ...
        P_body_fit(:,1), ...
        P_body_fit(:,2), ...
        P_body_fit(:,3), ...
        'Color',colors(1,:), ...
        'LineWidth',1.5);

    axis(ax,'equal');

    view(ax,3);

    xlabel(ax,'X (mm)');
    ylabel(ax,'Y (mm)');
    zlabel(ax,'Z (mm)');

    title(ax,'Bottom Segment');

    legend(ax,{'Mocap','SKP Fit'}, ...
        'Location','best');

    ax = nexttile;

    hold(ax,'on');
    grid(ax,'on');
    box(ax,'on');

    plot3(ax, ...
        P_top_GT(:,1), ...
        P_top_GT(:,2), ...
        P_top_GT(:,3), ...
        'k','LineWidth',2);

    plot3(ax, ...
        P_top_fit(:,1), ...
        P_top_fit(:,2), ...
        P_top_fit(:,3), ...
        'Color',colors(2,:), ...
        'LineWidth',1.5);

    axis(ax,'equal');

    view(ax,3);

    xlabel(ax,'X (mm)');
    ylabel(ax,'Y (mm)');
    zlabel(ax,'Z (mm)');

    title(ax,'Global Top Segment');

    legend(ax,{'Mocap','SKP Fit'}, ...
        'Location','best');

    saveResultFigure(fig,output_dir, ...
        sprintf('Experiment_%d_3D_Trajectory',i), ...
        SAVE_FIGURES);

    %% ====================================================================
    % FIGURE 7: RESISTANCE AND SKP RELATIONSHIP
    % =====================================================================

    fig = figure( ...
        'Color','w', ...
        'Name',sprintf('Experiment %d Sensor Targets',i), ...
        'Visible',figure_visibility, ...
        'Position',[100,100,1400,1000]);

    tl = tiledlayout(4,2, ...
        'TileSpacing','compact', ...
        'Padding','compact');

    title(tl,sprintf( ...
        'Experiment %d: Resistance and ML Targets',i));

    ax = nexttile;

    hold(ax,'on');
    grid(ax,'on');
    box(ax,'on');

    for j = 1:3

        plot(ax,t,E.X(:,j), ...
            'Color',colors(j,:), ...
            'LineWidth',1.4);

    end

    title(ax,'Bottom Resistance');

    ylabel(ax,'Sensor Response');

    legend(ax,{'R1','R2','R3'}, ...
        'Location','best');

    ax = nexttile;

    hold(ax,'on');
    grid(ax,'on');
    box(ax,'on');

    for j = 1:3

        plot(ax,t,E.X(:,j+3), ...
            'Color',colors(j,:), ...
            'LineWidth',1.4);

    end

    title(ax,'Top Resistance');

    ylabel(ax,'Sensor Response');

    legend(ax,{'R4','R5','R6'}, ...
        'Location','best');

    for j = 1:3

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,curvature_bottom(:,j), ...
            'Color',colors(j,:), ...
            'LineWidth',1.5);

        title(ax,['Bottom ',target_labels{j}]);

        ylabel(ax,target_labels{j});

        if j==3
            xlabel(ax,'Time (s)');
        end

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        plot(ax,t,curvature_top(:,j), ...
            'Color',colors(j,:), ...
            'LineWidth',1.5);

        title(ax,['Top ',target_labels{j}]);

        ylabel(ax,target_labels{j});

        if j==3
            xlabel(ax,'Time (s)');
        end

    end

    saveResultFigure(fig,output_dir, ...
        sprintf('Experiment_%d_Resistance_Targets',i), ...
        SAVE_FIGURES);

end

%% ========================================================================
% 10. OVERALL CONSTANT-CURVATURE FITTING PERFORMANCE
% ========================================================================

fig = figure( ...
    'Color','w', ...
    'Name','Overall SKP Fitting Performance', ...
    'Visible',figure_visibility, ...
    'Position',[100,100,1500,850]);

tl = tiledlayout(2,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

title(tl,'Mocap-Derived Constant-Curvature Fitting Performance');

%% Position RMSE

ax = nexttile;

bar(ax,[ ...
    fit_summary.Body_RMSE_mm, ...
    fit_summary.Top_Local_RMSE_mm, ...
    fit_summary.Top_Global_RMSE_mm], ...
    'grouped');

grid(ax,'on');
box(ax,'on');

xticks(ax,1:height(fit_summary));

xticklabels(ax,string(fit_summary.Experiment));

xlabel(ax,'Experiment');

ylabel(ax,'Position RMSE (mm)');

title(ax,'3D Position Fitting Error');

legend(ax,{'Bottom','Top Local','Top Global'}, ...
    'Location','best');

%% Orientation RMSE

ax = nexttile;

bar(ax,[ ...
    fit_summary.Body_Rotation_RMSE_deg, ...
    fit_summary.Top_Local_Rotation_RMSE_deg, ...
    fit_summary.Top_Global_Rotation_RMSE_deg], ...
    'grouped');

grid(ax,'on');
box(ax,'on');

xticks(ax,1:height(fit_summary));

xticklabels(ax,string(fit_summary.Experiment));

xlabel(ax,'Experiment');

ylabel(ax,'Orientation RMSE (deg)');

title(ax,'Orientation Fitting Error');

legend(ax,{'Bottom','Top Local','Top Global'}, ...
    'Location','best');

%% Bottom XYZ RMSE

ax = nexttile;

bar(ax,[ ...
    fit_summary.Body_X_RMSE_mm, ...
    fit_summary.Body_Y_RMSE_mm, ...
    fit_summary.Body_Z_RMSE_mm], ...
    'grouped');

grid(ax,'on');
box(ax,'on');

xticks(ax,1:height(fit_summary));

xticklabels(ax,string(fit_summary.Experiment));

xlabel(ax,'Experiment');

ylabel(ax,'RMSE (mm)');

title(ax,'Bottom XYZ Fitting Error');

legend(ax,{'X','Y','Z'}, ...
    'Location','best');

%% Global top XYZ RMSE

ax = nexttile;

bar(ax,[ ...
    fit_summary.Top_Global_X_RMSE_mm, ...
    fit_summary.Top_Global_Y_RMSE_mm, ...
    fit_summary.Top_Global_Z_RMSE_mm], ...
    'grouped');

grid(ax,'on');
box(ax,'on');

xticks(ax,1:height(fit_summary));

xticklabels(ax,string(fit_summary.Experiment));

xlabel(ax,'Experiment');

ylabel(ax,'RMSE (mm)');

title(ax,'Global Top XYZ Fitting Error');

legend(ax,{'X','Y','Z'}, ...
    'Location','best');

saveResultFigure(fig,output_dir, ...
    'Overall_SKP_Fitting_Performance', ...
    SAVE_FIGURES);

%% ========================================================================
% 11. TRAINING AND VALIDATION TARGET DISTRIBUTIONS
% ========================================================================

fig = figure( ...
    'Color','w', ...
    'Name','SKP Target Distribution', ...
    'Visible',figure_visibility, ...
    'Position',[100,100,1400,850]);

tl = tiledlayout(3,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

title(tl,'Training and Validation Target Distributions');

for j = 1:3

    for segment = 1:2

        col = (segment-1)*3+j;

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        combined = [
            Y_train(:,col)
            Y_val(:,col)
        ];

        lo = min(combined);

        hi = max(combined);

        if hi<=lo

            delta = max(abs(lo)*0.01,1e-8);

            lo = lo-delta;
            hi = hi+delta;

        end

        edges = linspace(lo,hi,40);

        histogram(ax,Y_train(:,col),edges, ...
            'Normalization','probability', ...
            'FaceAlpha',0.5);

        histogram(ax,Y_val(:,col),edges, ...
            'Normalization','probability', ...
            'FaceAlpha',0.5);

        title(ax,parameter_names(col));

        xlabel(ax,parameter_units(col));

        ylabel(ax,'Probability');

        legend(ax,{'Training','Validation'}, ...
            'Location','best');

    end

end

saveResultFigure(fig,output_dir, ...
    'Training_Validation_Target_Distribution', ...
    SAVE_FIGURES);

%% ========================================================================
% 12. FINAL SUMMARY
% ========================================================================

fprintf('\n========================================\n');
fprintf('SKP DATA PREPARATION COMPLETED\n');
fprintf('========================================\n');

disp(fit_summary);

fprintf('\nTraining samples: %d\n',size(X_train,1));

fprintf('Validation samples: %d\n',size(X_val,1));

fprintf('Test samples: %d\n',size(X_test,1));

fprintf('\nInput variables:\n');

disp(input_names);

fprintf('\nML output variables:\n');

disp(output_names);

fprintf('\nDataset saved to:\n%s\n',output_file);

fprintf('\nOriginal pose dataset remains unchanged.\n');

fprintf('\nNo ML model has been trained yet.\n');

%% ========================================================================
% LOCAL FUNCTION 1: FIT CONSTANT-CURVATURE PARAMETERS
%
% Internal optimization variables:
%
% u = [s, theta_x, theta_y]
%
% theta_x = s*kappa*cos(phi)
% theta_y = s*kappa*sin(phi)
%
% Multiple initial guesses:
% 1. Position-derived
% 2. Orientation-derived
% 3. Previous frame
% 4. Straight configuration
% ========================================================================

function [u_best,T_best,info] = ...
    fitConstantCurvature( ...
        T_GT,previous_solution,config,lb,ub,options)

    p = T_GT(1:3,4);

    R = T_GT(1:3,1:3);

    %% --------------------------------------------------------------------
    % Initial guess 1: Position-derived parameters
    % ---------------------------------------------------------------------

    rho = hypot(p(1),p(2));

    chord = norm(p);

    phi_position = atan2(p(2),p(1));

    theta_position = 2*atan2(rho,p(3));

    if abs(theta_position)<1e-8

        s_position = chord;

    else

        denominator = 2*sin(theta_position/2);

        if abs(denominator)>1e-8

            s_position = ...
                chord*theta_position/denominator;

        else

            s_position = chord;

        end

    end

    u_position = [
        s_position, ...
        theta_position*cos(phi_position), ...
        theta_position*sin(phi_position)
    ];

    %% --------------------------------------------------------------------
    % Initial guess 2: Orientation-derived parameters
    %
    % From the existing FK convention:
    %
    % R13 = cos(phi)*sin(theta)
    % R23 = sin(phi)*sin(theta)
    % R33 = cos(theta)
    % ---------------------------------------------------------------------

    sin_theta = hypot(R(1,3),R(2,3));

    cos_theta = min(max(R(3,3),-1),1);

    theta_rotation = atan2(sin_theta,cos_theta);

    if sin_theta>1e-8

        phi_rotation = atan2(R(2,3),R(1,3));

    else

        phi_rotation = phi_position;

    end

    % Position per unit arc length for this bending configuration.

    if theta_rotation<1e-8

        direction = [0;0;1];

    else

        a = 2*sin(theta_rotation/2)^2 ...
            /theta_rotation;

        b = sin(theta_rotation)/theta_rotation;

        direction = [
            a*cos(phi_rotation)
            a*sin(phi_rotation)
            b
        ];

    end

    s_rotation = ...
        dot(p,direction)/dot(direction,direction);

    u_rotation = [
        s_rotation, ...
        theta_rotation*cos(phi_rotation), ...
        theta_rotation*sin(phi_rotation)
    ];

    %% --------------------------------------------------------------------
    % Initial guess 3: Straight configuration
    % ---------------------------------------------------------------------

    u_straight = [
        chord,0,0
    ];

    %% --------------------------------------------------------------------
    % Combine initial guesses
    % ---------------------------------------------------------------------

    initial_guesses = [
        u_position
        u_rotation
        u_straight
    ];

    if config.usePreviousSolution && ...
            ~isempty(previous_solution) && ...
            all(isfinite(previous_solution))

        initial_guesses = [
            previous_solution(:).'
            initial_guesses
        ];

    end

    % Enforce optimization bounds.

    initial_guesses = ...
        max(initial_guesses,lb);

    initial_guesses = ...
        min(initial_guesses,ub);

    initial_guesses = unique( ...
        initial_guesses,'rows','stable');

    %% --------------------------------------------------------------------
    % Multi-start nonlinear least squares
    % ---------------------------------------------------------------------

    best_resnorm = inf;

    best_converged = false;

    u_best = nan(1,3);

    info.resnorm = inf;

    info.exitflag = -999;

    info.iterations = NaN;

    residual_function = @(u) ...
        constantCurvatureResidual(u,T_GT,config);

    for j = 1:size(initial_guesses,1)

        u0 = initial_guesses(j,:);

        [u,resnorm,~,exitflag,output] = ...
            lsqnonlin( ...
                residual_function, ...
                u0,lb,ub,options);

        converged = exitflag>0;

        if ~all(isfinite(u)) || ~isfinite(resnorm)
            continue;
        end

        % Prefer converged solutions.
        % Among converged solutions, select the lowest objective.

        is_better = ...
            (converged && ~best_converged) ...
            || (converged==best_converged ...
                && resnorm<best_resnorm);

        if is_better

            best_resnorm = resnorm;

            best_converged = converged;

            u_best = u(:).';

            info.resnorm = resnorm;

            info.exitflag = exitflag;

            info.iterations = output.iterations;

        end

    end

    %% --------------------------------------------------------------------
    % Reconstruct transformation using selected solution
    % ---------------------------------------------------------------------

    if all(isfinite(u_best))

        T_best = bendingToTransformation(u_best);

    else

        T_best = nan(4,4);

    end

end

%% ========================================================================
% LOCAL FUNCTION 2: CONSTANT-CURVATURE RESIDUAL
%
% Position residual:
% (p_pred - p_GT)/positionScale
%
% Orientation residual:
% sqrt(rotationWeight/2)*(R_pred - R_GT)
%
% The squared residual norm is the optimization objective.
% ========================================================================

function residual = ...
    constantCurvatureResidual(u,T_GT,config)

    T_pred = bendingToTransformation(u);

    p_pred = T_pred(1:3,4);

    p_GT = T_GT(1:3,4);

    R_pred = T_pred(1:3,1:3);

    R_GT = T_GT(1:3,1:3);

    position_residual = ...
        (p_pred-p_GT)/config.positionScale;

    rotation_residual = ...
        sqrt(config.rotationWeight/2) ...
        *(R_pred-R_GT);

    residual = [
        position_residual(:)
        rotation_residual(:)
    ];

end

%% ========================================================================
% LOCAL FUNCTION 3: BENDING PARAMETERS TO TRANSFORMATION
%
% Reuses the existing origami forward kinematics.
% ========================================================================

function T = bendingToTransformation(u)

    s = u(1);

    theta_x = u(2);

    theta_y = u(3);

    theta = hypot(theta_x,theta_y);

    kappa = theta/s;

    phi = atan2(theta_y,theta_x);

    % Numerically stable evaluation near the straight configuration.
    %
    % This is algebraically equivalent to the existing FK convention
    % and avoids cancellation in 1-cos(theta).

    if theta<1e-4

        if theta<1e-10

            sinc_theta = 1-theta^2/6;

            cosc_theta2 = 0.5-theta^2/24;

        else

            sinc_theta = sin(theta)/theta;

            cosc_theta2 = ...
                2*(sin(theta/2)/theta)^2;

        end

        a = theta_x;
        b = theta_y;

        R = [
            1-a^2*cosc_theta2, ...
            -a*b*cosc_theta2, ...
            a*sinc_theta;

            -a*b*cosc_theta2, ...
            1-b^2*cosc_theta2, ...
            b*sinc_theta;

            -a*sinc_theta, ...
            -b*sinc_theta, ...
            cos(theta)
        ];

        p = s*[
            a*cosc_theta2
            b*cosc_theta2
            sinc_theta
        ];

        T = eye(4);

        T(1:3,1:3) = R;

        T(1:3,4) = p;

    else

        T = OrigamiKinematics_phiPrime.continuum_fk_arc( ...
            s,kappa,phi,1);

    end

end

%% ========================================================================
% LOCAL FUNCTION 4: CONVERT BENDING PARAMETERS
%
% Optimization representation:
% [s, theta_x, theta_y]
%
% Physical representation:
% [s, kappa, phi]
%
% ML representation:
% [s, kappa_x, kappa_y]
% ========================================================================

function [SKP,curvature] = ...
    convertBendingParameters(u,kappaTolerance)

    s = u(1);

    theta_x = u(2);

    theta_y = u(3);

    kappa_x = theta_x/s;

    kappa_y = theta_y/s;

    kappa = hypot(kappa_x,kappa_y);

    phi = atan2(kappa_y,kappa_x);

    if kappa<kappaTolerance

        % Bending direction is not meaningful near zero curvature.
        % Keep the curvature components unchanged for ML training.

        phi = atan2(kappa_y,kappa_x);

        if kappa==0
            phi = 0;
        end

    end

    SKP = [
        s,kappa,phi
    ];

    curvature = [
        s,kappa_x,kappa_y
    ];

end

%% ========================================================================
% LOCAL FUNCTION 5: EXTRACT POSITION FROM TRANSFORMATION MATRICES
% ========================================================================

function P = extractPosition(T)

    N = size(T,3);

    P = reshape(T(1:3,4,:),3,N).';

end

%% ========================================================================
% LOCAL FUNCTION 6: CALCULATE TRANSFORMATION FITTING ERRORS
% ========================================================================

function metrics = ...
    calculateTransformError(T_pred,T_GT,eval_mask)

    N = size(T_GT,3);

    P_pred = extractPosition(T_pred);

    P_GT = extractPosition(T_GT);

    xyzError = P_pred-P_GT;

    positionError = vecnorm(xyzError,2,2);

    rotationError = nan(N,1);

    for k = 1:N

        R_pred = T_pred(1:3,1:3,k);

        R_GT = T_GT(1:3,1:3,k);

        if ~all(isfinite(R_pred(:))) || ...
                ~all(isfinite(R_GT(:)))

            continue;

        end

        R_error = R_pred.'*R_GT;

        cos_angle = (trace(R_error)-1)/2;

        cos_angle = min(max(cos_angle,-1),1);

        rotationError(k) = acosd(cos_angle);

    end

    %% Valid evaluation samples

    mask = eval_mask(:) ...
        & all(isfinite(xyzError),2) ...
        & isfinite(rotationError);

    assert(any(mask), ...
        'No valid frames for calculating fitting error.');

    %% Position metrics

    metrics.positionRMSE = ...
        sqrt(mean(positionError(mask).^2));

    metrics.positionMAE = ...
        mean(positionError(mask));

    metrics.positionStd = ...
        std(positionError(mask));

    metrics.positionMax = ...
        max(positionError(mask));

    %% Coordinate-specific metrics

    metrics.xyzRMSE = ...
        sqrt(mean(xyzError(mask,:).^2,1));

    metrics.xyzMAE = ...
        mean(abs(xyzError(mask,:)),1);

    metrics.xyzBias = ...
        mean(xyzError(mask,:),1);

    %% Orientation metrics

    metrics.rotationRMSE = ...
        sqrt(mean(rotationError(mask).^2));

    metrics.rotationMean = ...
        mean(rotationError(mask));

    metrics.rotationMax = ...
        max(rotationError(mask));

    %% Relative position RMSE

    referenceDistance = sqrt(mean( ...
        sum(P_GT(mask,:).^2,2)));

    if referenceDistance>1e-8

        metrics.relativeRMSE = ...
            100*metrics.positionRMSE/referenceDistance;

    else

        metrics.relativeRMSE = NaN;

    end

    %% Error histories

    metrics.positionError = positionError;

    metrics.rotationError = rotationError;

    metrics.xyzError = xyzError;

    metrics.eval_mask = mask;

    metrics.referenceDistance = referenceDistance;

    metrics.numSamples = sum(mask);

end

%% ========================================================================
% LOCAL FUNCTION 7: SAVE FIGURES
% ========================================================================

function saveResultFigure( ...
    fig,output_dir,filename,save_figures)

    if save_figures

        savefig(fig,fullfile( ...
            output_dir,[filename,'.fig']));

        exportgraphics(fig,fullfile( ...
            output_dir,[filename,'.png']), ...
            'Resolution',300);

    end

    if strcmp(fig.Visible,'off')

        close(fig);

    end

end