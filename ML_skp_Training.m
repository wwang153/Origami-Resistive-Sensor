clear; clc; close all;

%% ========================================================================
% 1. CONFIGURATION
% ========================================================================

data_path = pwd;

dataset_file = fullfile(data_path, ...
    'ML_SKP_Data', ...
    'Protocol2_SKP_Dataset.mat');

output_dir = fullfile(data_path, 'ML_SKP_Models');

if ~exist(output_dir,'dir')
    mkdir(output_dir);
end

assert(isfile(dataset_file), ...
    'Run ML_SKP_DataPreparation.m first.');

%% ------------------------------------------------------------------------
% Training configuration
% -------------------------------------------------------------------------

config.seed = 42;

config.hiddenSizes = [64,33];

config.learningRate = 1e-3;

config.batchSize = 64;

config.maxEpochs = 200;

config.patience = 20;

config.minDelta = 1e-6;

config.weightDecay = 1e-4;

% Minimum normalization scales:
% [s, kappa_x, kappa_y]

config.minOutputStd = [1.0,1e-6,1e-6];

% Additional loss weights for:
% [s, kappa_x, kappa_y]

config.bottomLossWeights = [1,1,1];

config.topLossWeights = [1,1,1];

% Minimum positive arc length for FK reconstruction.
config.minPredictedArcLength = 1.0;

% Evaluation interval.
IGNORE_FIRST_SECONDS = 0;
IGNORE_LAST_SECONDS = 0;

% Visualization.
SAVE_FIGURES = true;
SHOW_FIGURES = true;

if SHOW_FIGURES
    figure_visibility = 'on';
else
    figure_visibility = 'off';
end

rng(config.seed,'twister');

%% ========================================================================
% 2. LOAD SKP DATASET
% ========================================================================

D = load(dataset_file);

X_train = double(D.X_train);
X_val = double(D.X_val);

Y_train = double(D.Y_train);
Y_val = double(D.Y_val);

experiments = D.experiments;

ID_train = D.ID_train(:);
ID_val = D.ID_val(:);

Frame_train = D.Frame_train(:);
Frame_val = D.Frame_val(:);

assert(size(X_train,2)==6);
assert(size(X_val,2)==6);

assert(size(Y_train,2)==6);
assert(size(Y_val,2)==6);

assert(size(X_train,1)==size(Y_train,1));
assert(size(X_val,1)==size(Y_val,1));

assert(all(isfinite(X_train(:))));
assert(all(isfinite(X_val(:))));

assert(all(isfinite(Y_train(:))));
assert(all(isfinite(Y_val(:))));

assert(~isempty(X_train));
assert(~isempty(X_val));

assert(isempty(intersect(unique(ID_train),unique(ID_val))));

assert(strcmp(string(D.target_representation), ...
    "curvature_components"), ...
    'Unexpected target representation.');

fprintf('\n========================================\n');
fprintf('INDEPENDENT SKP MLP TRAINING\n');
fprintf('========================================\n');

fprintf('Training samples:   %d\n',size(X_train,1));

fprintf('Validation samples: %d\n',size(X_val,1));

fprintf('Test samples:       %d (not used)\n', ...
    size(D.X_test,1));

fprintf('\nTraining experiments:\n');
disp(unique(ID_train).');

fprintf('Validation experiments:\n');
disp(unique(ID_val).');

%% ========================================================================
% 3. TRAINING-SET NORMALIZATION
%
% Input:
% [R1 R2 R3 R4 R5 R6]
%
% Output:
% [s1 kappa_x1 kappa_y1 s2 kappa_x2 kappa_y2]
% ========================================================================

normalization.muX = mean(X_train,1);

normalization.sigmaX = std(X_train,0,1);

normalization.sigmaX( ...
    normalization.sigmaX<1e-8) = 1;

normalization.muY = mean(Y_train,1);

normalization.rawSigmaY = std(Y_train,0,1);

normalization.minSigmaY = ...
    repmat(config.minOutputStd,1,2);

normalization.sigmaY = max( ...
    normalization.rawSigmaY, ...
    normalization.minSigmaY);

normalization.targetRepresentation = ...
    'curvature_components';

%% Normalize inputs

X_train_norm = ...
    (X_train-normalization.muX) ...
    ./normalization.sigmaX;

X_val_norm = ...
    (X_val-normalization.muX) ...
    ./normalization.sigmaX;

%% Normalize outputs

Y_train_norm = ...
    (Y_train-normalization.muY) ...
    ./normalization.sigmaY;

Y_val_norm = ...
    (Y_val-normalization.muY) ...
    ./normalization.sigmaY;

%% Normalization summary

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

normalization_summary = table( ...
    parameter_names, ...
    parameter_units, ...
    normalization.muY.', ...
    normalization.rawSigmaY.', ...
    normalization.sigmaY.', ...
    'VariableNames',{ ...
        'Parameter', ...
        'Unit', ...
        'Training_Mean', ...
        'Training_Std', ...
        'Normalization_Scale'});

fprintf('\n========================================\n');
fprintf('OUTPUT NORMALIZATION\n');
fprintf('========================================\n');

disp(normalization_summary);

%% ========================================================================
% 4. SEPARATE BOTTOM AND TOP DATA
% ========================================================================

%% Bottom segment

X_bottom_train = X_train_norm(:,1:3);

X_bottom_val = X_val_norm(:,1:3);

Y_bottom_train = Y_train_norm(:,1:3);

Y_bottom_val = Y_val_norm(:,1:3);

%% Top segment

X_top_train = X_train_norm(:,4:6);

X_top_val = X_val_norm(:,4:6);

Y_top_train = Y_train_norm(:,4:6);

Y_top_val = Y_val_norm(:,4:6);

fprintf('\nBottom network input:  R1 R2 R3\n');

fprintf('Bottom network output: s1 kappa_x1 kappa_y1\n');

fprintf('\nTop network input:     R4 R5 R6\n');

fprintf('Top network output:    s2 kappa_x2 kappa_y2\n');

%% ========================================================================
% 5. INDEPENDENT LINEAR REGRESSION BASELINE
%
% Bottom: R1 R2 R3 -> s1 kappa_x1 kappa_y1
% Top:    R4 R5 R6 -> s2 kappa_x2 kappa_y2
% ========================================================================

fprintf('\n========================================\n');
fprintf('TRAINING LINEAR REGRESSION BASELINE\n');
fprintf('========================================\n');

A_bottom = [
    ones(size(X_bottom_train,1),1), ...
    X_bottom_train
];

A_top = [
    ones(size(X_top_train,1),1), ...
    X_top_train
];

linear.W_bottom = ...
    pinv(A_bottom)*Y_bottom_train;

linear.W_top = ...
    pinv(A_top)*Y_top_train;

linear.numParameters_bottom = ...
    numel(linear.W_bottom);

linear.numParameters_top = ...
    numel(linear.W_top);

linear.numParameters = ...
    linear.numParameters_bottom ...
    +linear.numParameters_top;

%% Linear training predictions

Y_linear_bottom_train_norm = ...
    [ones(size(X_bottom_train,1),1), ...
    X_bottom_train]*linear.W_bottom;

Y_linear_top_train_norm = ...
    [ones(size(X_top_train,1),1), ...
    X_top_train]*linear.W_top;

Y_linear_train_norm = [
    Y_linear_bottom_train_norm, ...
    Y_linear_top_train_norm
];

%% Linear validation predictions

Y_linear_bottom_val_norm = ...
    [ones(size(X_bottom_val,1),1), ...
    X_bottom_val]*linear.W_bottom;

Y_linear_top_val_norm = ...
    [ones(size(X_top_val,1),1), ...
    X_top_val]*linear.W_top;

Y_linear_val_norm = [
    Y_linear_bottom_val_norm, ...
    Y_linear_top_val_norm
];

%% Restore physical units

Y_linear_train = restoreOutput( ...
    Y_linear_train_norm,normalization);

Y_linear_val = restoreOutput( ...
    Y_linear_val_norm,normalization);

fprintf('Linear baseline parameters: %d\n', ...
    linear.numParameters);

%% ========================================================================
% 6. TRAIN INDEPENDENT BOTTOM MLP
%
% Architecture:
% 3 -> 64 -> 33 -> 3
% ========================================================================

fprintf('\n========================================\n');
fprintf('TRAINING BOTTOM MLP\n');
fprintf('========================================\n');

rng(config.seed,'twister');

net_bottom = createMLP( ...
    3,config.hiddenSizes,3);

config_bottom = config;

config_bottom.lossWeights = ...
    config.bottomLossWeights;

[net_bottom,history_bottom] = ...
    trainSKPNetwork( ...
        net_bottom, ...
        X_bottom_train, ...
        Y_bottom_train, ...
        X_bottom_val, ...
        Y_bottom_val, ...
        config_bottom, ...
        'Bottom MLP');

numParameters_bottom = ...
    countParameters(net_bottom);

fprintf('\nBottom MLP parameters: %d\n', ...
    numParameters_bottom);

%% ========================================================================
% 7. TRAIN INDEPENDENT TOP MLP
% ========================================================================

fprintf('\n========================================\n');
fprintf('TRAINING TOP MLP\n');
fprintf('========================================\n');

rng(config.seed+1,'twister');

net_top = createMLP( ...
    3,config.hiddenSizes,3);

config_top = config;

config_top.lossWeights = ...
    config.topLossWeights;

[net_top,history_top] = ...
    trainSKPNetwork( ...
        net_top, ...
        X_top_train, ...
        Y_top_train, ...
        X_top_val, ...
        Y_top_val, ...
        config_top, ...
        'Top MLP');

numParameters_top = ...
    countParameters(net_top);

fprintf('\nTop MLP parameters: %d\n', ...
    numParameters_top);

%% ========================================================================
% 8. GENERATE MLP TRAINING AND VALIDATION PREDICTIONS
% ========================================================================

%% Training predictions

Y_mlp_bottom_train_norm = predictNetwork( ...
    net_bottom,X_bottom_train);

Y_mlp_top_train_norm = predictNetwork( ...
    net_top,X_top_train);

Y_mlp_train_norm = [
    Y_mlp_bottom_train_norm, ...
    Y_mlp_top_train_norm
];

%% Validation predictions

Y_mlp_bottom_val_norm = predictNetwork( ...
    net_bottom,X_bottom_val);

Y_mlp_top_val_norm = predictNetwork( ...
    net_top,X_top_val);

Y_mlp_val_norm = [
    Y_mlp_bottom_val_norm, ...
    Y_mlp_top_val_norm
];

%% Restore physical units

Y_mlp_train = restoreOutput( ...
    Y_mlp_train_norm,normalization);

Y_mlp_val = restoreOutput( ...
    Y_mlp_val_norm,normalization);

%% ========================================================================
% 9. SAVE TRAINED MODEL STRUCTURE
% ========================================================================

models.linear = linear;

models.independent.net_bottom = net_bottom;

models.independent.net_top = net_top;

models.independent.history_bottom = ...
    history_bottom;

models.independent.history_top = ...
    history_top;

models.independent.numParameters_bottom = ...
    numParameters_bottom;

models.independent.numParameters_top = ...
    numParameters_top;

models.independent.numParameters = ...
    numParameters_bottom+numParameters_top;

models.independent.inputColumns_bottom = 1:3;

models.independent.inputColumns_top = 4:6;

models.independent.outputColumns_bottom = 1:3;

models.independent.outputColumns_top = 4:6;

models.independent.architecture = ...
    [3,config.hiddenSizes,3];

%% ========================================================================
% 10. PARAMETER COUNT SUMMARY
% ========================================================================

parameter_count_summary = table( ...
    [
        "Linear Bottom"
        "Linear Top"
        "Linear Combined"
        "MLP Bottom"
        "MLP Top"
        "MLP Combined"
    ], ...
    [
        linear.numParameters_bottom
        linear.numParameters_top
        linear.numParameters
        numParameters_bottom
        numParameters_top
        models.independent.numParameters
    ], ...
    'VariableNames',{ ...
        'Model','Trainable_Parameters'});

fprintf('\n========================================\n');
fprintf('MODEL PARAMETER COUNTS\n');
fprintf('========================================\n');

disp(parameter_count_summary);

%% ========================================================================
% 11. DEFORMATION PARAMETER PERFORMANCE
% ========================================================================

model_names = [
    "Independent Linear"
    "Independent MLP"
];

subset_names = [
    "Training"
    "Validation"
];

prediction_sets = {
    Y_linear_train,Y_linear_val
    Y_mlp_train,Y_mlp_val
};

ground_truth_sets = {
    Y_train
    Y_val
};

parameter_performance = table();

for m = 1:numel(model_names)

    for d = 1:numel(subset_names)

        Y_pred = prediction_sets{m,d};

        Y_GT = ground_truth_sets{d};

        for j = 1:6

            M = calculateScalarMetrics( ...
                Y_pred(:,j),Y_GT(:,j));

            new_row = table( ...
                model_names(m), ...
                subset_names(d), ...
                parameter_names(j), ...
                parameter_units(j), ...
                M.RMSE, ...
                M.MAE, ...
                M.Bias, ...
                M.GT_Std, ...
                M.Predicted_Std, ...
                M.Amplitude_Ratio, ...
                M.Normalized_RMSE, ...
                M.Pearson_r, ...
                M.R_squared, ...
                'VariableNames',{ ...
                    'Model', ...
                    'Subset', ...
                    'Parameter', ...
                    'Unit', ...
                    'RMSE', ...
                    'MAE', ...
                    'Bias', ...
                    'GT_Std', ...
                    'Predicted_Std', ...
                    'Amplitude_Ratio', ...
                    'Normalized_RMSE', ...
                    'Pearson_r', ...
                    'R_squared'});

            parameter_performance = [
                parameter_performance
                new_row
            ];

        end

    end

end

fprintf('\n========================================\n');
fprintf('VALIDATION PARAMETER PERFORMANCE\n');
fprintf('========================================\n');

disp(parameter_performance( ...
    parameter_performance.Subset=="Validation",:));

%% ========================================================================
% 12. RECONSTRUCT TRAINING AND VALIDATION TRANSFORMATIONS
%
% The model predicts:
%
% [s1 kappa_x1 kappa_y1 s2 kappa_x2 kappa_y2]
%
% Convert to:
%
% [s1 kappa1 phi1 s2 kappa2 phi2]
%
% Then:
%
% T_body = T1
% T_top  = T1*T2
% ========================================================================

fprintf('\n========================================\n');
fprintf('RECONSTRUCTING TRANSFORMATIONS\n');
fprintf('========================================\n');

%% Original Mocap transformations

GT_train = collectGroundTruth( ...
    experiments,ID_train,Frame_train);

GT_val = collectGroundTruth( ...
    experiments,ID_val,Frame_val);

%% Mocap-derived SKP fitting reference
%
% This is not an ML model.
% It reconstructs the constant-curvature parameters
% obtained directly from Mocap during data preparation.

SKP_fit_train = reconstructTransformations( ...
    Y_train,config);

SKP_fit_val = reconstructTransformations( ...
    Y_val,config);

%% Linear regression

linear_train = reconstructTransformations( ...
    Y_linear_train,config);

linear_val = reconstructTransformations( ...
    Y_linear_val,config);

%% Independent MLP

mlp_train = reconstructTransformations( ...
    Y_mlp_train,config);

mlp_val = reconstructTransformations( ...
    Y_mlp_val,config);

%% ========================================================================
% 13. CALCULATE POSE RECONSTRUCTION PERFORMANCE
%
% All reconstruction errors are calculated against
% the ORIGINAL Mocap transformation matrices.
% ========================================================================

pose_model_names = [
    "Mocap SKP Fit"
    "Independent Linear"
    "Independent MLP"
];

pose_prediction_sets = {
    SKP_fit_train,SKP_fit_val
    linear_train,linear_val
    mlp_train,mlp_val
};

pose_GT_sets = {
    GT_train
    GT_val
};

ID_sets = {
    ID_train
    ID_val
};

pose_performance = table();

coordinate_performance = table();

pose_metrics = cell(3,2);

coordinate_names = [
    "Body X"
    "Body Y"
    "Body Z"
    "Top Local X"
    "Top Local Y"
    "Top Local Z"
    "Top Global X"
    "Top Global Y"
    "Top Global Z"
];

for m = 1:3

    for d = 1:2

        P = pose_prediction_sets{m,d};

        G = pose_GT_sets{d};

        IDs = ID_sets{d};

        eval_mask = createEvaluationMask( ...
            G.t,IDs, ...
            IGNORE_FIRST_SECONDS, ...
            IGNORE_LAST_SECONDS);

        % Use identical evaluation samples for all models.
        % Invalid FK outputs cause an error rather than
        % silently removing difficult prediction samples.

        assert(all(isfinite(P.T_body(:))));
        assert(all(isfinite(P.T_top_local(:))));
        assert(all(isfinite(P.T_top(:))));

        %% Body frame

        M_body = calculateTransformError( ...
            P.T_body,G.T_body,eval_mask);

        %% Top frame relative to body

        M_top_local = calculateTransformError( ...
            P.T_top_local,G.T_top_local,eval_mask);

        %% Top frame relative to base

        M_top = calculateTransformError( ...
            P.T_top,G.T_top,eval_mask);

        pose_metrics{m,d}.body = M_body;

        pose_metrics{m,d}.top_local = M_top_local;

        pose_metrics{m,d}.top = M_top;

        %% Pose performance table

        new_row = table( ...
            pose_model_names(m), ...
            subset_names(d), ...
            sum(eval_mask), ...
            M_body.positionRMSE, ...
            M_body.positionMAE, ...
            M_body.xyzRMSE(1), ...
            M_body.xyzRMSE(2), ...
            M_body.xyzRMSE(3), ...
            M_body.rotationRMSE, ...
            M_top_local.positionRMSE, ...
            M_top_local.xyzRMSE(1), ...
            M_top_local.xyzRMSE(2), ...
            M_top_local.xyzRMSE(3), ...
            M_top_local.rotationRMSE, ...
            M_top.positionRMSE, ...
            M_top.positionMAE, ...
            M_top.xyzRMSE(1), ...
            M_top.xyzRMSE(2), ...
            M_top.xyzRMSE(3), ...
            M_top.rotationRMSE, ...
            sum(P.arcLengthClipped(eval_mask)), ...
            'VariableNames',{ ...
                'Model', ...
                'Subset', ...
                'Samples', ...
                'Body_RMSE_mm', ...
                'Body_MAE_mm', ...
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
                'Top_Global_MAE_mm', ...
                'Top_Global_X_RMSE_mm', ...
                'Top_Global_Y_RMSE_mm', ...
                'Top_Global_Z_RMSE_mm', ...
                'Top_Global_Rotation_RMSE_deg', ...
                'Clipped_Arc_Length_Samples'});

        pose_performance = [
            pose_performance
            new_row
        ];

        %% Coordinate-specific performance
        %
        % Useful for investigating regression toward the mean.

        P_all = [
            P.P_body, ...
            P.P_top_local, ...
            P.P_top
        ];

        G_all = [
            G.P_body, ...
            G.P_top_local, ...
            G.P_top
        ];

        for j = 1:9

            M = calculateScalarMetrics( ...
                P_all(eval_mask,j), ...
                G_all(eval_mask,j));

            new_row = table( ...
                pose_model_names(m), ...
                subset_names(d), ...
                coordinate_names(j), ...
                M.RMSE, ...
                M.MAE, ...
                M.Bias, ...
                M.GT_Std, ...
                M.Predicted_Std, ...
                M.Amplitude_Ratio, ...
                M.Normalized_RMSE, ...
                M.Pearson_r, ...
                M.R_squared, ...
                'VariableNames',{ ...
                    'Model', ...
                    'Subset', ...
                    'Coordinate', ...
                    'RMSE_mm', ...
                    'MAE_mm', ...
                    'Bias_mm', ...
                    'GT_Std_mm', ...
                    'Predicted_Std_mm', ...
                    'Amplitude_Ratio', ...
                    'Normalized_RMSE', ...
                    'Pearson_r', ...
                    'R_squared'});

            coordinate_performance = [
                coordinate_performance
                new_row
            ];

        end

    end

end

%% Training and validation summary

training_summary = pose_performance( ...
    pose_performance.Subset=="Training",:);

validation_summary = pose_performance( ...
    pose_performance.Subset=="Validation",:);

fprintf('\n========================================\n');
fprintf('TRAINING POSE PERFORMANCE\n');
fprintf('========================================\n');

disp(training_summary);

fprintf('\n========================================\n');
fprintf('VALIDATION POSE PERFORMANCE\n');
fprintf('========================================\n');

disp(validation_summary);

%% Specifically display Y performance

fprintf('\n========================================\n');
fprintf('Y COORDINATE VALIDATION PERFORMANCE\n');
fprintf('========================================\n');

Y_summary = coordinate_performance( ...
    coordinate_performance.Subset=="Validation" ...
    & endsWith(coordinate_performance.Coordinate,"Y"),:);

disp(Y_summary);

%% ========================================================================
% 14. STORE TRAINING AND VALIDATION RESULTS
% ========================================================================

results.train.ID = ID_train;

results.train.Frame = Frame_train;

results.train.GT = GT_train;

results.train.Y_GT = Y_train;

results.train.Y_linear = Y_linear_train;

results.train.Y_mlp = Y_mlp_train;

results.train.SKP_fit = SKP_fit_train;

results.train.linear = linear_train;

results.train.mlp = mlp_train;

results.validation.ID = ID_val;

results.validation.Frame = Frame_val;

results.validation.GT = GT_val;

results.validation.Y_GT = Y_val;

results.validation.Y_linear = Y_linear_val;

results.validation.Y_mlp = Y_mlp_val;

results.validation.SKP_fit = SKP_fit_val;

results.validation.linear = linear_val;

results.validation.mlp = mlp_val;

%% ========================================================================
% 15. SAVE MODELS AND PERFORMANCE TABLES
% ========================================================================

model_file = fullfile(output_dir, ...
    'Protocol2_SKP_Models.mat');

% Preserve the previous model if retraining.

if isfile(model_file)

    timestamp = char(datetime('now', ...
        'Format','yyyyMMdd_HHmmss_SSS'));

    backup_file = fullfile(output_dir, ...
        ['Protocol2_SKP_Models_Backup_', ...
        timestamp,'.mat']);

    copyfile(model_file,backup_file);

end

save(model_file, ...
    'models', ...
    'normalization', ...
    'config', ...
    'parameter_count_summary', ...
    'normalization_summary', ...
    'parameter_performance', ...
    'coordinate_performance', ...
    'pose_performance', ...
    'training_summary', ...
    'validation_summary', ...
    'IGNORE_FIRST_SECONDS', ...
    'IGNORE_LAST_SECONDS', ...
    '-v7.3');

save(fullfile(output_dir, ...
    'Protocol2_SKP_Training_Results.mat'), ...
    'results', ...
    'pose_metrics', ...
    'pose_model_names', ...
    'parameter_performance', ...
    'coordinate_performance', ...
    'pose_performance', ...
    '-v7.3');

writetable(parameter_count_summary, ...
    fullfile(output_dir,'Parameter_Count_Summary.csv'));

writetable(normalization_summary, ...
    fullfile(output_dir,'Normalization_Summary.csv'));

writetable(parameter_performance, ...
    fullfile(output_dir,'SKP_Parameter_Performance.csv'));

writetable(coordinate_performance, ...
    fullfile(output_dir,'Coordinate_Performance.csv'));

writetable(pose_performance, ...
    fullfile(output_dir,'Pose_Performance.csv'));

writetable(training_summary, ...
    fullfile(output_dir,'Training_Summary.csv'));

writetable(validation_summary, ...
    fullfile(output_dir,'Validation_Summary.csv'));

writetable(Y_summary, ...
    fullfile(output_dir,'Validation_Y_Performance.csv'));

fprintf('\nModels saved to:\n%s\n',model_file);

%% ========================================================================
% 16. VISUALIZATION CONFIGURATION
% ========================================================================

color_GT = [0,0,0];

color_fit = [0.4660,0.6740,0.1880];

color_linear = [0.0000,0.4470,0.7410];

color_mlp = [0.8500,0.3250,0.0980];

axis_names = {'X','Y','Z'};

legend_names = {
    'Mocap'
    'Mocap SKP Fit'
    'Independent Linear'
    'Independent MLP'
};

%% ========================================================================
% FIGURE 1: TRAINING AND VALIDATION LOSS
% ========================================================================

fig = figure( ...
    'Color','w', ...
    'Name','SKP Training Loss', ...
    'Visible',figure_visibility, ...
    'Position',[100,100,1300,550]);

tl = tiledlayout(1,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

title(tl,'Independent SKP MLP Training');

history_sets = {
    history_bottom
    history_top
};

segment_names = {
    'Bottom MLP'
    'Top MLP'
};

for j = 1:2

    H = history_sets{j};

    ax = nexttile;

    hold(ax,'on');
    grid(ax,'on');
    box(ax,'on');

    semilogy(ax,H.epoch, ...
        max(H.trainLoss,eps), ...
        'Color',color_linear, ...
        'LineWidth',1.6);

    semilogy(ax,H.epoch, ...
        max(H.valLoss,eps), ...
        'Color',color_mlp, ...
        'LineWidth',1.6);

    xline(ax,H.bestEpoch,'--k', ...
        'Best Epoch', ...
        'HandleVisibility','off');

    xlabel(ax,'Epoch');

    ylabel(ax,'Normalized MSE');

    title(ax,sprintf( ...
        '%s | Best Epoch = %d', ...
        segment_names{j},H.bestEpoch));

    legend(ax,{'Training','Validation'}, ...
        'Location','best');

end

saveResultFigure(fig,output_dir, ...
    'Training_Validation_Loss',SAVE_FIGURES);

%% ========================================================================
% FIGURE 2: INDIVIDUAL PARAMETER LOSS
% ========================================================================

fig = figure( ...
    'Color','w', ...
    'Name','Individual Parameter Loss', ...
    'Visible',figure_visibility, ...
    'Position',[100,100,1300,850]);

tl = tiledlayout(3,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

title(tl,'Individual Normalized Parameter Loss');

parameter_labels = {
    's'
    '\kappa_x'
    '\kappa_y'
};

for j = 1:3

    for segment = 1:2

        H = history_sets{segment};

        ax = nexttile;

        hold(ax,'on');
        grid(ax,'on');
        box(ax,'on');

        semilogy(ax,H.epoch, ...
            max(H.trainParameterLoss(:,j),eps), ...
            'Color',color_linear, ...
            'LineWidth',1.5);

        semilogy(ax,H.epoch, ...
            max(H.valParameterLoss(:,j),eps), ...
            'Color',color_mlp, ...
            'LineWidth',1.5);

        xline(ax,H.bestEpoch,'--k', ...
            'HandleVisibility','off');

        title(ax,[ ...
            segment_names{segment}, ...
            ': ',parameter_labels{j}]);

        ylabel(ax,'Normalized MSE');

        if j==3
            xlabel(ax,'Epoch');
        end

        if j==1

            legend(ax,{'Training','Validation'}, ...
                'Location','best');

        end

    end

end

saveResultFigure(fig,output_dir, ...
    'Individual_Parameter_Loss',SAVE_FIGURES);

%% ========================================================================
% 17. VISUALIZE EACH TRAINING AND VALIDATION EXPERIMENT
% ========================================================================

for d = 1:2

    if d==1

        R = results.train;

        subset_label = 'Training';

    else

        R = results.validation;

        subset_label = 'Validation';

    end

    experiment_ids = unique(R.ID).';

    for i = experiment_ids

        idx = R.ID==i;

        t = R.GT.t(idx);

        %% ----------------------------------------------------------------
        % FIGURE 3: DEFORMATION PARAMETER PREDICTION
        % -----------------------------------------------------------------

        fig = figure( ...
            'Color','w', ...
            'Name',sprintf('%s Experiment %d Parameters', ...
                subset_label,i), ...
            'Visible',figure_visibility, ...
            'Position',[100,100,1400,850]);

        tl = tiledlayout(3,2, ...
            'TileSpacing','compact', ...
            'Padding','compact');

        title(tl,sprintf( ...
            '%s Experiment %d: SKP Parameter Prediction', ...
            subset_label,i));

        for j = 1:3

            for segment = 1:2

                col = (segment-1)*3+j;

                ax = nexttile;

                hold(ax,'on');
                grid(ax,'on');
                box(ax,'on');

                plot(ax,t,R.Y_GT(idx,col), ...
                    'k','LineWidth',2);

                plot(ax,t,R.Y_linear(idx,col), ...
                    'Color',color_linear, ...
                    'LineWidth',1.4);

                plot(ax,t,R.Y_mlp(idx,col), ...
                    'Color',color_mlp, ...
                    'LineWidth',1.5);

                title(ax,parameter_names(col));

                ylabel(ax,parameter_units(col));

                if j==3
                    xlabel(ax,'Time (s)');
                end

                if j==1

                    legend(ax,{ ...
                        'Mocap-Derived Target', ...
                        'Linear Regression', ...
                        'Independent MLP'}, ...
                        'Location','best');

                end

            end

        end

        saveResultFigure(fig,output_dir, ...
            sprintf('%s_Experiment_%d_SKP', ...
                subset_label,i), ...
            SAVE_FIGURES);

        %% ----------------------------------------------------------------
        % FIGURE 4: BODY AND GLOBAL TOP XYZ
        % -----------------------------------------------------------------

        fig = figure( ...
            'Color','w', ...
            'Name',sprintf('%s Experiment %d XYZ', ...
                subset_label,i), ...
            'Visible',figure_visibility, ...
            'Position',[100,100,1400,850]);

        tl = tiledlayout(3,2, ...
            'TileSpacing','compact', ...
            'Padding','compact');

        title(tl,sprintf( ...
            '%s Experiment %d: Body and Top XYZ', ...
            subset_label,i));

        for j = 1:3

            %% Body frame

            ax = nexttile;

            hold(ax,'on');
            grid(ax,'on');
            box(ax,'on');

            plot(ax,t,R.GT.P_body(idx,j), ...
                'Color',color_GT, ...
                'LineWidth',2);

            plot(ax,t,R.SKP_fit.P_body(idx,j), ...
                '--','Color',color_fit, ...
                'LineWidth',1.5);

            plot(ax,t,R.linear.P_body(idx,j), ...
                'Color',color_linear, ...
                'LineWidth',1.4);

            plot(ax,t,R.mlp.P_body(idx,j), ...
                'Color',color_mlp, ...
                'LineWidth',1.6);

            title(ax,['Body ',axis_names{j}]);

            ylabel(ax,[axis_names{j},' (mm)']);

            if j==1
                legend(ax,legend_names,'Location','best');
            end

            if j==3
                xlabel(ax,'Time (s)');
            end

            %% Global top frame

            ax = nexttile;

            hold(ax,'on');
            grid(ax,'on');
            box(ax,'on');

            plot(ax,t,R.GT.P_top(idx,j), ...
                'Color',color_GT, ...
                'LineWidth',2);

            plot(ax,t,R.SKP_fit.P_top(idx,j), ...
                '--','Color',color_fit, ...
                'LineWidth',1.5);

            plot(ax,t,R.linear.P_top(idx,j), ...
                'Color',color_linear, ...
                'LineWidth',1.4);

            plot(ax,t,R.mlp.P_top(idx,j), ...
                'Color',color_mlp, ...
                'LineWidth',1.6);

            title(ax,['Top Global ',axis_names{j}]);

            ylabel(ax,[axis_names{j},' (mm)']);

            if j==1
                legend(ax,legend_names,'Location','best');
            end

            if j==3
                xlabel(ax,'Time (s)');
            end

        end

        saveResultFigure(fig,output_dir, ...
            sprintf('%s_Experiment_%d_XYZ', ...
                subset_label,i), ...
            SAVE_FIGURES);

        %% ----------------------------------------------------------------
        % FIGURE 5: TOP LOCAL XYZ
        % -----------------------------------------------------------------

        fig = figure( ...
            'Color','w', ...
            'Name',sprintf('%s Experiment %d Top Local', ...
                subset_label,i), ...
            'Visible',figure_visibility, ...
            'Position',[100,100,1200,850]);

        tl = tiledlayout(3,1, ...
            'TileSpacing','compact', ...
            'Padding','compact');

        title(tl,sprintf( ...
            '%s Experiment %d: Top Relative to Body', ...
            subset_label,i));

        for j = 1:3

            ax = nexttile;

            hold(ax,'on');
            grid(ax,'on');
            box(ax,'on');

            plot(ax,t,R.GT.P_top_local(idx,j), ...
                'Color',color_GT, ...
                'LineWidth',2);

            plot(ax,t,R.SKP_fit.P_top_local(idx,j), ...
                '--','Color',color_fit, ...
                'LineWidth',1.5);

            plot(ax,t,R.linear.P_top_local(idx,j), ...
                'Color',color_linear, ...
                'LineWidth',1.4);

            plot(ax,t,R.mlp.P_top_local(idx,j), ...
                'Color',color_mlp, ...
                'LineWidth',1.6);

            title(ax,['Top Local ',axis_names{j}]);

            ylabel(ax,[axis_names{j},' (mm)']);

            if j==1
                legend(ax,legend_names,'Location','best');
            end

            if j==3
                xlabel(ax,'Time (s)');
            end

        end

        saveResultFigure(fig,output_dir, ...
            sprintf('%s_Experiment_%d_Top_Local_XYZ', ...
                subset_label,i), ...
            SAVE_FIGURES);

        %% ----------------------------------------------------------------
        % FIGURE 6: 3D TRAJECTORY
        % -----------------------------------------------------------------

        fig = figure( ...
            'Color','w', ...
            'Name',sprintf('%s Experiment %d Trajectory', ...
                subset_label,i), ...
            'Visible',figure_visibility, ...
            'Position',[100,100,1400,600]);

        tl = tiledlayout(1,2, ...
            'TileSpacing','compact', ...
            'Padding','compact');

        title(tl,sprintf( ...
            '%s Experiment %d: 3D Trajectory', ...
            subset_label,i));

        trajectory_fields = {
            'P_body'
            'P_top'
        };

        trajectory_names = {
            'Body Frame'
            'Global Top Frame'
        };

        for j = 1:2

            field = trajectory_fields{j};

            P_GT = R.GT.(field);

            P_fit = R.SKP_fit.(field);

            P_linear = R.linear.(field);

            P_mlp = R.mlp.(field);

            ax = nexttile;

            hold(ax,'on');
            grid(ax,'on');
            box(ax,'on');

            plot3(ax, ...
                P_GT(idx,1), ...
                P_GT(idx,2), ...
                P_GT(idx,3), ...
                'k','LineWidth',2);

            plot3(ax, ...
                P_fit(idx,1), ...
                P_fit(idx,2), ...
                P_fit(idx,3), ...
                '--','Color',color_fit, ...
                'LineWidth',1.5);

            plot3(ax, ...
                P_linear(idx,1), ...
                P_linear(idx,2), ...
                P_linear(idx,3), ...
                'Color',color_linear, ...
                'LineWidth',1.4);

            plot3(ax, ...
                P_mlp(idx,1), ...
                P_mlp(idx,2), ...
                P_mlp(idx,3), ...
                'Color',color_mlp, ...
                'LineWidth',1.6);

            axis(ax,'equal');

            view(ax,3);

            xlabel(ax,'X (mm)');
            ylabel(ax,'Y (mm)');
            zlabel(ax,'Z (mm)');

            title(ax,trajectory_names{j});

            legend(ax,legend_names,'Location','best');

        end

        saveResultFigure(fig,output_dir, ...
            sprintf('%s_Experiment_%d_3D_Trajectory', ...
                subset_label,i), ...
            SAVE_FIGURES);

        %% ----------------------------------------------------------------
        % FIGURE 7: Y COORDINATE DIAGNOSTIC
        %
        % Specifically investigate regression toward the mean.
        % -----------------------------------------------------------------

        fig = figure( ...
            'Color','w', ...
            'Name',sprintf('%s Experiment %d Y Diagnostic', ...
                subset_label,i), ...
            'Visible',figure_visibility, ...
            'Position',[100,100,1300,850]);

        tl = tiledlayout(3,1, ...
            'TileSpacing','compact', ...
            'Padding','compact');

        title(tl,sprintf( ...
            '%s Experiment %d: Y Prediction Diagnostic', ...
            subset_label,i));

        Y_fields = {
            'P_body'
            'P_top_local'
            'P_top'
        };

        Y_names = {
            'Body Y'
            'Top Local Y'
            'Top Global Y'
        };

        for j = 1:3

            field = Y_fields{j};

            P_GT = R.GT.(field);

            P_fit = R.SKP_fit.(field);

            P_linear = R.linear.(field);

            P_mlp = R.mlp.(field);

            M = calculateScalarMetrics( ...
                P_mlp(idx,2),P_GT(idx,2));

            ax = nexttile;

            hold(ax,'on');
            grid(ax,'on');
            box(ax,'on');

            plot(ax,t,P_GT(idx,2), ...
                'k','LineWidth',2);

            plot(ax,t,P_fit(idx,2), ...
                '--','Color',color_fit, ...
                'LineWidth',1.5);

            plot(ax,t,P_linear(idx,2), ...
                'Color',color_linear, ...
                'LineWidth',1.4);

            plot(ax,t,P_mlp(idx,2), ...
                'Color',color_mlp, ...
                'LineWidth',1.6);

            title(ax,sprintf( ...
                ['%s | RMSE %.3f mm | ', ...
                'Amplitude Ratio %.3f | r %.3f'], ...
                Y_names{j}, ...
                M.RMSE, ...
                M.Amplitude_Ratio, ...
                M.Pearson_r));

            ylabel(ax,'Y (mm)');

            if j==1
                legend(ax,legend_names,'Location','best');
            end

            if j==3
                xlabel(ax,'Time (s)');
            end

        end

        saveResultFigure(fig,output_dir, ...
            sprintf('%s_Experiment_%d_Y_Diagnostic', ...
                subset_label,i), ...
            SAVE_FIGURES);

    end

end

%% ========================================================================
% 18. OVERALL TRAINING AND VALIDATION PERFORMANCE
% ========================================================================

fig = figure( ...
    'Color','w', ...
    'Name','Overall Pose Performance', ...
    'Visible',figure_visibility, ...
    'Position',[100,100,1500,850]);

tl = tiledlayout(2,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

title(tl,'SKP Model Pose Reconstruction Performance');

for d = 1:2

    T = pose_performance( ...
        pose_performance.Subset==subset_names(d),:);

    %% Position RMSE

    ax = nexttile(d);

    bar(ax,[
        T.Body_RMSE_mm, ...
        T.Top_Local_RMSE_mm, ...
        T.Top_Global_RMSE_mm
    ],'grouped');

    grid(ax,'on');
    box(ax,'on');

    xticks(ax,1:height(T));

    xticklabels(ax,T.Model);

    xtickangle(ax,15);

    ylabel(ax,'Position RMSE (mm)');

    title(ax,[char(subset_names(d)), ...
        ' Position RMSE']);

    legend(ax,{ ...
        'Body','Top Local','Top Global'}, ...
        'Location','best');

    %% Rotation RMSE

    ax = nexttile(d+2);

    bar(ax,[
        T.Body_Rotation_RMSE_deg, ...
        T.Top_Local_Rotation_RMSE_deg, ...
        T.Top_Global_Rotation_RMSE_deg
    ],'grouped');

    grid(ax,'on');
    box(ax,'on');

    xticks(ax,1:height(T));

    xticklabels(ax,T.Model);

    xtickangle(ax,15);

    ylabel(ax,'Orientation RMSE (deg)');

    title(ax,[char(subset_names(d)), ...
        ' Orientation RMSE']);

    legend(ax,{ ...
        'Body','Top Local','Top Global'}, ...
        'Location','best');

end

saveResultFigure(fig,output_dir, ...
    'Overall_Pose_Performance',SAVE_FIGURES);

%% ========================================================================
% 19. VALIDATION XYZ PERFORMANCE
% ========================================================================

T = validation_summary;

fig = figure( ...
    'Color','w', ...
    'Name','Validation XYZ RMSE', ...
    'Visible',figure_visibility, ...
    'Position',[100,100,1500,550]);

tl = tiledlayout(1,3, ...
    'TileSpacing','compact', ...
    'Padding','compact');

title(tl,'Validation Coordinate RMSE');

xyz_sets = {
    [T.Body_X_RMSE_mm, ...
     T.Body_Y_RMSE_mm, ...
     T.Body_Z_RMSE_mm]

    [T.Top_Local_X_RMSE_mm, ...
     T.Top_Local_Y_RMSE_mm, ...
     T.Top_Local_Z_RMSE_mm]

    [T.Top_Global_X_RMSE_mm, ...
     T.Top_Global_Y_RMSE_mm, ...
     T.Top_Global_Z_RMSE_mm]
};

xyz_titles = {
    'Body'
    'Top Local'
    'Top Global'
};

for j = 1:3

    ax = nexttile;

    bar(ax,xyz_sets{j},'grouped');

    grid(ax,'on');
    box(ax,'on');

    xticks(ax,1:height(T));

    xticklabels(ax,T.Model);

    xtickangle(ax,15);

    ylabel(ax,'RMSE (mm)');

    title(ax,xyz_titles{j});

    legend(ax,{'X','Y','Z'}, ...
        'Location','best');

end

saveResultFigure(fig,output_dir, ...
    'Validation_XYZ_RMSE',SAVE_FIGURES);

%% ========================================================================
% 20. REGRESSION TOWARD THE MEAN DIAGNOSTIC
% ========================================================================

fig = figure( ...
    'Color','w', ...
    'Name','Validation Amplitude Ratio', ...
    'Visible',figure_visibility, ...
    'Position',[100,100,1400,800]);

tl = tiledlayout(2,1, ...
    'TileSpacing','compact', ...
    'Padding','compact');

title(tl,'Validation Coordinate Prediction Diagnostic');

amplitude_matrix = nan(9,3);

correlation_matrix = nan(9,3);

for m = 1:3

    for j = 1:9

        row = coordinate_performance( ...
            coordinate_performance.Model ...
                ==pose_model_names(m) ...
            & coordinate_performance.Subset ...
                =="Validation" ...
            & coordinate_performance.Coordinate ...
                ==coordinate_names(j),:);

        amplitude_matrix(j,m) = ...
            row.Amplitude_Ratio;

        correlation_matrix(j,m) = ...
            row.Pearson_r;

    end

end

%% Amplitude ratio

ax = nexttile;

bar(ax,amplitude_matrix,'grouped');

hold(ax,'on');
grid(ax,'on');
box(ax,'on');

yline(ax,1,'--k','Ideal', ...
    'HandleVisibility','off');

xticks(ax,1:9);

xticklabels(ax,coordinate_names);

ylabel(ax,'Predicted Std / Mocap Std');

title(ax,'Amplitude Ratio');

legend(ax,pose_model_names,'Location','best');

%% Correlation

ax = nexttile;

bar(ax,correlation_matrix,'grouped');

grid(ax,'on');
box(ax,'on');

xticks(ax,1:9);

xticklabels(ax,coordinate_names);

ylim(ax,[-1,1]);

ylabel(ax,'Pearson Correlation');

title(ax,'Coordinate Correlation');

legend(ax,pose_model_names,'Location','best');

saveResultFigure(fig,output_dir, ...
    'Validation_Amplitude_Correlation',SAVE_FIGURES);

%% ========================================================================
% 21. FINAL SUMMARY
% ========================================================================

fprintf('\n========================================\n');
fprintf('SKP MLP TRAINING COMPLETED\n');
fprintf('========================================\n');

fprintf('Bottom MLP parameters: %d\n', ...
    numParameters_bottom);

fprintf('Top MLP parameters:    %d\n', ...
    numParameters_top);

fprintf('Combined parameters:   %d\n', ...
    models.independent.numParameters);

fprintf('\nBottom best epoch: %d\n', ...
    history_bottom.bestEpoch);

fprintf('Top best epoch:    %d\n', ...
    history_top.bestEpoch);

fprintf('\nBottom best validation loss: %.8f\n', ...
    history_bottom.bestValLoss);

fprintf('Top best validation loss:    %.8f\n', ...
    history_top.bestValLoss);

fprintf('\nValidation pose performance:\n');

disp(validation_summary);

fprintf('\nValidation Y performance:\n');

disp(Y_summary);

fprintf('\nOutput directory:\n%s\n',output_dir);

fprintf('\nNo joint MLP was trained.\n');

fprintf('No test samples were used for training or validation.\n');

%% ========================================================================
% LOCAL FUNCTION 1: CREATE MLP
% ========================================================================

function net = createMLP(inputDim,hiddenSizes,outputDim)

    layers = featureInputLayer( ...
        inputDim, ...
        'Normalization','none', ...
        'Name','input');

    for j = 1:numel(hiddenSizes)

        layers = [
            layers

            fullyConnectedLayer( ...
                hiddenSizes(j), ...
                'Name',sprintf('fc%d',j))

            reluLayer( ...
                'Name',sprintf('relu%d',j))
        ];

    end

    layers = [
        layers

        fullyConnectedLayer( ...
            outputDim, ...
            'Name','output')
    ];

    net = dlnetwork(layers);

end

%% ========================================================================
% LOCAL FUNCTION 2: TRAIN NETWORK
% ========================================================================

function [net,history] = trainSKPNetwork( ...
    net,X_train,Y_train,X_val,Y_val,config,network_name)

    N = size(X_train,1);

    maxEpochs = config.maxEpochs;

    averageGrad = [];

    averageSqGrad = [];

    iteration = 0;

    bestNet = net;

    bestValLoss = inf;

    bestEpoch = 0;

    epochsWithoutImprovement = 0;

    history.epoch = (1:maxEpochs).';

    history.trainLoss = nan(maxEpochs,1);

    history.valLoss = nan(maxEpochs,1);

    history.trainParameterLoss = nan(maxEpochs,3);

    history.valParameterLoss = nan(maxEpochs,3);

    timer = tic;

    for epoch = 1:maxEpochs

        %% Shuffle training samples

        indices = randperm(N);

        %% Mini-batch training

        for start_idx = 1:config.batchSize:N

            end_idx = min( ...
                start_idx+config.batchSize-1,N);

            batch_idx = indices(start_idx:end_idx);

            dlX = dlarray( ...
                single(X_train(batch_idx,:).'),'CB');

            dlY = dlarray( ...
                single(Y_train(batch_idx,:).'),'CB');

            %% Calculate gradients

            [loss,gradients] = dlfeval( ...
                @modelGradients, ...
                net,dlX,dlY,config);

            loss_value = double( ...
                gather(extractdata(loss)));

            assert(isfinite(loss_value), ...
                'Nonfinite loss in %s.',network_name);

            %% Adam update

            iteration = iteration+1;

            [net,averageGrad,averageSqGrad] = ...
                adamupdate( ...
                    net, ...
                    gradients, ...
                    averageGrad, ...
                    averageSqGrad, ...
                    iteration, ...
                    config.learningRate);

        end

        %% Evaluate full training and validation sets

        [trainLoss,trainParameterLoss] = ...
            evaluateNetwork( ...
                net,X_train,Y_train,config.lossWeights);

        [valLoss,valParameterLoss] = ...
            evaluateNetwork( ...
                net,X_val,Y_val,config.lossWeights);

        assert(isfinite(trainLoss));
        assert(isfinite(valLoss));

        history.trainLoss(epoch) = trainLoss;

        history.valLoss(epoch) = valLoss;

        history.trainParameterLoss(epoch,:) = ...
            trainParameterLoss;

        history.valParameterLoss(epoch,:) = ...
            valParameterLoss;

        %% Print progress

        fprintf(['%s | Epoch %3d/%3d | ', ...
            'Train %.8f | Val %.8f | ', ...
            'Val s %.5f | ', ...
            'Val kx %.5f | ', ...
            'Val ky %.5f\n'], ...
            network_name, ...
            epoch,maxEpochs, ...
            trainLoss,valLoss, ...
            valParameterLoss(1), ...
            valParameterLoss(2), ...
            valParameterLoss(3));

        %% Early stopping

        if valLoss<bestValLoss-config.minDelta

            bestValLoss = valLoss;

            bestEpoch = epoch;

            bestNet = net;

            epochsWithoutImprovement = 0;

        else

            epochsWithoutImprovement = ...
                epochsWithoutImprovement+1;

        end

        if epochsWithoutImprovement>=config.patience

            fprintf('\nEarly stopping at epoch %d.\n', ...
                epoch);

            break;

        end

    end

    %% Restore best network

    net = bestNet;

    history.epoch = history.epoch(1:epoch);

    history.trainLoss = history.trainLoss(1:epoch);

    history.valLoss = history.valLoss(1:epoch);

    history.trainParameterLoss = ...
        history.trainParameterLoss(1:epoch,:);

    history.valParameterLoss = ...
        history.valParameterLoss(1:epoch,:);

    history.bestEpoch = bestEpoch;

    history.bestValLoss = bestValLoss;

    history.totalEpochs = epoch;

    history.trainingTime = toc(timer);

    fprintf('\n%s training completed.\n',network_name);

    fprintf('Best epoch: %d\n',bestEpoch);

    fprintf('Best validation loss: %.8f\n',bestValLoss);

    fprintf('Training time: %.2f seconds\n', ...
        history.trainingTime);

end

%% ========================================================================
% LOCAL FUNCTION 3: LOSS AND GRADIENTS
% ========================================================================

function [loss,gradients] = ...
    modelGradients(net,dlX,dlY,config)

    dlY_pred = forward(net,dlX);

    error = dlY_pred-dlY;

    weights = dlarray( ...
        single(config.lossWeights(:)),'C');

    weighted_squared_error = ...
        weights.*error.^2;

    dataLoss = mean( ...
        weighted_squared_error,'all');

    %% L2 regularization

    L2 = 0;

    for j = 1:height(net.Learnables)

        parameter_name = ...
            string(net.Learnables.Parameter(j));

        if parameter_name=="Weights"

            W = net.Learnables.Value{j};

            L2 = L2+sum(W.^2,'all');

        end

    end

    loss = dataLoss+config.weightDecay*L2;

    gradients = dlgradient(loss,net.Learnables);

end

%% ========================================================================
% LOCAL FUNCTION 4: EVALUATE NETWORK
% ========================================================================

function [loss,parameterLoss] = ...
    evaluateNetwork(net,X,Y,weights)

    Y_pred = predictNetwork(net,X);

    squared_error = (Y_pred-Y).^2;

    parameterLoss = mean(squared_error,1);

    loss = mean(parameterLoss.*weights);

end

%% ========================================================================
% LOCAL FUNCTION 5: NETWORK PREDICTION
% ========================================================================

function Y = predictNetwork(net,X)

    N = size(X,1);

    batchSize = 1024;

    Y = zeros(N,3);

    for start_idx = 1:batchSize:N

        end_idx = min(start_idx+batchSize-1,N);

        idx = start_idx:end_idx;

        dlX = dlarray( ...
            single(X(idx,:).'),'CB');

        dlY = predict(net,dlX);

        Y(idx,:) = double( ...
            gather(extractdata(dlY))).';

    end

end

%% ========================================================================
% LOCAL FUNCTION 6: COUNT TRAINABLE PARAMETERS
% ========================================================================

function N = countParameters(net)

    N = sum(cellfun( ...
        @numel,net.Learnables.Value));

end

%% ========================================================================
% LOCAL FUNCTION 7: RESTORE PHYSICAL OUTPUT UNITS
% ========================================================================

function Y = restoreOutput(Y_norm,normalization)

    Y = Y_norm.*normalization.sigmaY ...
        +normalization.muY;

end

%% ========================================================================
% LOCAL FUNCTION 8: RECONSTRUCT TRANSFORMATION MATRICES
%
% Y:
% [s1 kappa_x1 kappa_y1 s2 kappa_x2 kappa_y2]
% ========================================================================

function R = reconstructTransformations(Y,config)

    N = size(Y,1);

    assert(size(Y,2)==6);

    assert(all(isfinite(Y(:))));

    %% Preserve raw predictions

    R.Y_raw = Y;

    %% Ensure positive arc lengths for FK

    clipped_bottom = ...
        Y(:,1)<config.minPredictedArcLength;

    clipped_top = ...
        Y(:,4)<config.minPredictedArcLength;

    R.arcLengthClipped = ...
        clipped_bottom | clipped_top;

    Y(:,1) = max( ...
        Y(:,1),config.minPredictedArcLength);

    Y(:,4) = max( ...
        Y(:,4),config.minPredictedArcLength);

    %% Bottom segment

    s1 = Y(:,1);

    kappa_x1 = Y(:,2);

    kappa_y1 = Y(:,3);

    kappa1 = hypot(kappa_x1,kappa_y1);

    phi1 = atan2(kappa_y1,kappa_x1);

    %% Top segment

    s2 = Y(:,4);

    kappa_x2 = Y(:,5);

    kappa_y2 = Y(:,6);

    kappa2 = hypot(kappa_x2,kappa_y2);

    phi2 = atan2(kappa_y2,kappa_x2);

    %% Store deformation parameters

    R.Y_curvature = Y;

    R.Y_skp = [
        s1,kappa1,phi1, ...
        s2,kappa2,phi2
    ];

    %% Initialize transformation matrices

    R.T1 = nan(4,4,N);

    R.T2 = nan(4,4,N);

    R.T_body = nan(4,4,N);

    R.T_top_local = nan(4,4,N);

    R.T_top = nan(4,4,N);

    %% Forward kinematics

    for k = 1:N

        T1 = stableFK( ...
            s1(k),kappa_x1(k),kappa_y1(k));

        T2 = stableFK( ...
            s2(k),kappa_x2(k),kappa_y2(k));

        R.T1(:,:,k) = T1;

        R.T2(:,:,k) = T2;

        R.T_body(:,:,k) = T1;

        R.T_top_local(:,:,k) = T2;

        R.T_top(:,:,k) = T1*T2;

    end

    %% Extract XYZ

    R.P_body = extractPosition(R.T_body);

    R.P_top_local = extractPosition(R.T_top_local);

    R.P_top = extractPosition(R.T_top);

end

%% ========================================================================
% LOCAL FUNCTION 9: NUMERICALLY STABLE FORWARD KINEMATICS
%
% Same convention as SKP data preparation.
% ========================================================================

function T = stableFK(s,kappa_x,kappa_y)

    theta_x = s*kappa_x;

    theta_y = s*kappa_y;

    theta = hypot(theta_x,theta_y);

    kappa = hypot(kappa_x,kappa_y);

    phi = atan2(kappa_y,kappa_x);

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
% LOCAL FUNCTION 10: COLLECT ORIGINAL MOCAP TRANSFORMATIONS
%
% Frame indices are preserved by SKP data preparation.
% ========================================================================

function G = collectGroundTruth(experiments,IDs,Frames)

    N = numel(IDs);

    assert(numel(Frames)==N);

    G.T_body = nan(4,4,N);

    G.T_top_local = nan(4,4,N);

    G.T_top = nan(4,4,N);

    G.t = nan(N,1);

    for i = unique(IDs).'

        idx = find(IDs==i);

        frame_idx = Frames(idx);

        E = experiments(i);

        assert(all(frame_idx>=1));

        assert(all(frame_idx<=numel(E.t)));

        G.T_body(:,:,idx) = ...
            E.T_body_GT(:,:,frame_idx);

        G.T_top_local(:,:,idx) = ...
            E.T2_GT(:,:,frame_idx);

        G.T_top(:,:,idx) = ...
            E.T_top_GT(:,:,frame_idx);

        G.t(idx) = E.t(frame_idx);

    end

    assert(all(isfinite(G.T_body(:))));
    assert(all(isfinite(G.T_top_local(:))));
    assert(all(isfinite(G.T_top(:))));

    G.P_body = extractPosition(G.T_body);

    G.P_top_local = extractPosition(G.T_top_local);

    G.P_top = extractPosition(G.T_top);

end

%% ========================================================================
% LOCAL FUNCTION 11: EXTRACT XYZ
% ========================================================================

function P = extractPosition(T)

    N = size(T,3);

    P = reshape(T(1:3,4,:),3,N).';

end

%% ========================================================================
% LOCAL FUNCTION 12: EVALUATION MASK
% ========================================================================

function mask = createEvaluationMask( ...
    t,IDs,ignoreFirst,ignoreLast)

    mask = false(numel(t),1);

    for i = unique(IDs).'

        idx = find(IDs==i);

        t_local = t(idx);

        mask(idx) = ...
            t_local>=min(t_local)+ignoreFirst ...
            & t_local<=max(t_local)-ignoreLast;

    end

    assert(any(mask), ...
        'No samples remain in evaluation interval.');

end

%% ========================================================================
% LOCAL FUNCTION 13: SCALAR REGRESSION METRICS
% ========================================================================

function M = calculateScalarMetrics(pred,GT)

    pred = pred(:);

    GT = GT(:);

    valid = isfinite(pred) & isfinite(GT);

    pred = pred(valid);

    GT = GT(valid);

    assert(~isempty(GT));

    error = pred-GT;

    M.RMSE = sqrt(mean(error.^2));

    M.MAE = mean(abs(error));

    M.Bias = mean(error);

    M.GT_Std = std(GT);

    M.Predicted_Std = std(pred);

    tolerance = 1e-12*max(1,max(abs(GT)));

    %% Regression toward the mean

    if M.GT_Std>tolerance

        M.Amplitude_Ratio = ...
            M.Predicted_Std/M.GT_Std;

        M.Normalized_RMSE = ...
            M.RMSE/M.GT_Std;

    else

        M.Amplitude_Ratio = NaN;

        M.Normalized_RMSE = NaN;

    end

    %% Pearson correlation

    if numel(GT)>1 ...
            && M.GT_Std>tolerance ...
            && M.Predicted_Std>tolerance

        C = corrcoef(pred,GT);

        M.Pearson_r = C(1,2);

    else

        M.Pearson_r = NaN;

    end

    %% R-squared

    SST = sum((GT-mean(GT)).^2);

    SSE = sum(error.^2);

    if M.GT_Std>tolerance && SST>0

        M.R_squared = 1-SSE/SST;

    else

        M.R_squared = NaN;

    end

end

%% ========================================================================
% LOCAL FUNCTION 14: TRANSFORMATION ERROR
% ========================================================================

function M = calculateTransformError(T_pred,T_GT,mask)

    N = size(T_GT,3);

    P_pred = extractPosition(T_pred);

    P_GT = extractPosition(T_GT);

    xyzError = P_pred-P_GT;

    positionError = vecnorm(xyzError,2,2);

    rotationError = nan(N,1);

    for k = 1:N

        R_pred = T_pred(1:3,1:3,k);

        R_GT = T_GT(1:3,1:3,k);

        R_error = R_pred.'*R_GT;

        cosine_angle = ...
            (trace(R_error)-1)/2;

        cosine_angle = min( ...
            max(cosine_angle,-1),1);

        rotationError(k) = acosd(cosine_angle);

    end

    valid = mask(:) ...
        & isfinite(positionError) ...
        & isfinite(rotationError);

    assert(any(valid));

    M.positionRMSE = ...
        sqrt(mean(positionError(valid).^2));

    M.positionMAE = ...
        mean(positionError(valid));

    M.positionMax = ...
        max(positionError(valid));

    M.positionStd = ...
        std(positionError(valid));

    M.xyzRMSE = ...
        sqrt(mean(xyzError(valid,:).^2,1));

    M.xyzMAE = ...
        mean(abs(xyzError(valid,:)),1);

    M.xyzBias = ...
        mean(xyzError(valid,:),1);

    M.rotationRMSE = ...
        sqrt(mean(rotationError(valid).^2));

    M.rotationMean = ...
        mean(rotationError(valid));

    M.rotationMax = ...
        max(rotationError(valid));

    M.positionError = positionError;

    M.rotationError = rotationError;

    M.xyzError = xyzError;

    M.eval_mask = valid;

end

%% ========================================================================
% LOCAL FUNCTION 15: SAVE FIGURES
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