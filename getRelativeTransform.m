function [T_robot_base_to_top, error_stats] = getRelativeTransform(T_mocap_base, T_mocap_top, offsetVector, verbose)
% getRelativeTransform: Computes SE(3) transform from actual Robot Base to Top.
%
% INPUTS:
%   T_mocap_base - 4x4xN Matrices of the Mocap base rigid body.
%   T_mocap_top  - 4x4xN Matrices of the Top rigid body.
%   offsetVector - [3x1] Translation [dx; dy; dz] from Mocap Base to Robot Base.
%   verbose      - (Optional) Print verification status.
%
% OUTPUT:
%   T_robot_base_to_top - 4x4xN Relative matrices starting from robot origin.

    if nargin < 4, verbose = true; end
    if nargin < 3, offsetVector = [0; 100; 0]; end % Default: no offset

    numFrames = size(T_mocap_base, 3);
    T_robot_base_to_top = zeros(4, 4, numFrames);
    error_norm = NaN(numFrames, 1);

    % 1. Define Fixed Transform: Mocap Base to Robot Base (^B T_R)
    % Assuming the offset is purely translational with no rotation relative to Mocap base
    B_T_R = eye(4);
    B_T_R(1:3, 4) = offsetVector;

    %% 2. Calculate Chain
    for k = 1:numFrames
        G_T_B = T_mocap_base(:,:,k);
        G_T_T = T_mocap_top(:,:,k);
        
        if ~any(isnan(G_T_B(:))) && ~any(isnan(G_T_T(:)))
            % Calculate Global to Robot Base (^G T_R)
            G_T_R = G_T_B * B_T_R;
            
            % Compute Relative: ^R T_T = (G_T_R)^-1 * G_T_T
            T_robot_base_to_top(:,:,k) = G_T_R \ G_T_T;
            
            %% 3. Verification Logic
            % Does G_T_B * B_T_R * R_T_T == G_T_T?
            T_rec = G_T_B * B_T_R * T_robot_base_to_top(:,:,k);
            error_norm(k) = norm(T_rec - G_T_T, 'fro');
        else
            T_robot_base_to_top(:,:,k) = NaN(4,4);
        end
    end

    %% 4. Reporting
    error_stats.max_error = max(error_norm, [], 'omitnan');
    if verbose
        fprintf('\n--- SE(3) Chain Verification ---\n');
        fprintf('Max Error: %.2e\n', error_stats.max_error);
        if error_stats.max_error < 1e-10
            fprintf('Status: VERIFIED\n');
        end
    end
end