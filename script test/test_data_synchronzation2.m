% This is the code testing the packaged synchronzation code
close all; clear; clc;

%% test standalone function
tic;
mocapFile = "Take 2026-09-10 12.30.csv";
wheatstoneFile = "Sep10_SRL_circle_3.csv";

[ ...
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
    'off', 11.529, 'off');

toc;

%% Test dataClass
close all;
clear;
clc;

tic;
data_path = pwd;

mocap_file = "Take 2026-09-10 11.26.csv";
resistance_file = "Sep10_SRL_triangle_1.csv";

robotData = SynchronizedData( ...
    data_path, ...
    mocap_file, ...
    resistance_file, false);

toc;

% animationOptions = struct();
% 
% animationOptions.axisLen = 30;
% animationOptions.animationStep = 2;
% animationOptions.playbackSpeed = 2;
% animationOptions.plotBodyFrame = true;
% animationOptions.resistanceMode = 'delta';
% 
% robotData.animateSynchronizedData(animationOptions);