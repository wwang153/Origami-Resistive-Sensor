clear; clc; close all;


wPath = "Jul14-Wheatstone/Jul14_Origami_Mocap_Triangle_10s_2";
mPath = "Jul14_Mocap/Jul14_Mocap_triangle_10s_2";

% t0 = 12.05; % 2s-1
t0 = 12.475; 


% Call function
[t_sync, R, T_base_sync, T_top_sync] = syncRobotData(wPath, mPath, t0, true);

R1 = R.R1;
R2 = R.R2;
R3 = R.R3;

%% Obtain Actual Robot Transformation Matrices
T_base_top = getRelativeTransform(T_base_sync, T_top_sync);


%% Visualization of Transformation Frames
% Visualization of All Frames (Mocap Base, Robot Base, and Top)
sampleRate = 500; % Plot every 50th frame to avoid clutter
qLen = 25;       % Length of arrows in mm

figure('Color', 'w', 'Name', 'Coordinate Frame Comparison');
hold on; grid on; axis equal; view(3);

% Define the offset used in your getRelativeTransform function
offset_B2R = [0; 100; 0]; 

% Indices to plot
plotIdx = 1:sampleRate:length(t_sync);

for i = plotIdx
    % 1. Global to Mocap Base (T_base_sync)
    Tb = T_base_sync(:,:,i);
    if isnan(Tb(1,1)), continue; end
    drawFrame(Tb, qLen, 'Base_{Mocap}');
    
    % 2. Global to Robot Base (Tb * B_T_R)
    % This is the frame after the 100mm Y-offset
    B_T_R = eye(4); B_T_R(1:3, 4) = offset_B2R;
    Tr = Tb * B_T_R;
    drawFrame(Tr, qLen, 'Base_{Robot}');
    
    % 3. Global to Top Plate (T_top_sync)
    Tt = T_top_sync(:,:,i);
    drawFrame(Tt, qLen, 'Top');
    
    % Optional: Draw a line connecting Robot Base to Top
    plot3([Tr(1,4) Tt(1,4)], [Tr(2,4) Tt(2,4)], [Tr(3,4) Tt(3,4)], ...
          'k:', 'LineWidth', 0.5, 'HandleVisibility', 'off');
end

% Formatting
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('Mocap Frames vs. Actual Robot Frame');
% Create a dummy legend for clarity
plot3(NaN,NaN,NaN,'r','LineWidth',2); % Placeholder for X
plot3(NaN,NaN,NaN,'g','LineWidth',2); % Placeholder for Y
plot3(NaN,NaN,NaN,'b','LineWidth',2); % Placeholder for Z
legend('X-axis','Y-axis','Z-axis','Location','northeast');

%% Gain Robot Parameters

numFrames = size(T_base_top, 3);

% Pre-allocate arrays for efficiency
s_arr     = zeros(numFrames, 1);
kappa_arr = zeros(numFrames, 1);
phi_arr   = zeros(numFrames, 1);

for k = 1:numFrames
    % Extract Tip Position (x, y, z) from the relative 4x4 matrix
    % Column 4, Rows 1-3
    xk = T_base_top(1, 4, k);
    yk = T_base_top(2, 4, k);
    zk = T_base_top(3, 4, k);
    
    % Only calculate if the data is not NaN
    if ~isnan(xk)
        % Call your IK function
        [s_arr(k), kappa_arr(k), phi_arr(k)] = simple_ik_3d(xk, yk, zk);
    else
        s_arr(k)     = NaN;
        kappa_arr(k) = NaN;
        phi_arr(k)   = NaN;
    end
end

fprintf('Robot parameters calculated for %d frames.\n', numFrames);

figure('Color', 'w', 'Name', 'Continuum Robot Parameters');

% Plot Arc Length (s)
subplot(3, 1, 1);
plot(t_sync, s_arr, 'LineWidth', 1.5, 'Color', 'b');
grid on; ylabel('$s$ (mm)'); title('Arc Length (Backbone)');

% Plot Curvature (kappa)
subplot(3, 1, 2);
plot(t_sync, kappa_arr, 'LineWidth', 1.5, 'Color', 'r');
grid on; ylabel('$\kappa$ (1/mm)'); title('Curvature');

% Plot Bending Plane (phi)
subplot(3, 1, 3);
plot(t_sync, rad2deg(phi_arr), 'LineWidth', 1.5, 'Color', [0 0.5 0]);
grid on; ylabel('$\phi$ (deg)'); title('Bending Direction');
xlabel('Time (s)');

% Apply LaTeX formatting
set(findall(gcf,'-property','Interpreter'), 'Interpreter', 'latex');



%% Local Helper Function to Draw the Arrows
function drawFrame(T, len, labelStr)
    origin = T(1:3, 4);
    R = T(1:3, 1:3);
    
    % X - Red, Y - Green, Z - Blue
    quiver3(origin(1), origin(2), origin(3), R(1,1)*len, R(2,1)*len, R(3,1)*len, 'r', 'HandleVisibility', 'off');
    quiver3(origin(1), origin(2), origin(3), R(1,2)*len, R(2,2)*len, R(3,2)*len, 'g', 'HandleVisibility', 'off');
    quiver3(origin(1), origin(2), origin(3), R(1,3)*len, R(2,3)*len, R(3,3)*len, 'b', 'HandleVisibility', 'off');
    
    % Text label at the origin
    text(origin(1), origin(2), origin(3), labelStr, 'FontSize', 8, 'Interpreter', 'tex');
end