classdef OrigamiKinematics_midpoint2Vertex
% ROBOTKINEMATICS
% Static helper methods for the two-segment constant-curvature robot model.
%
% Current methods:
%   calibrateAllSixSensorsToSegmentLength
%   midpoint_to_cablelength
%   cablelength_to_skp
%   continuum_fk_arc
%
% Usage examples:
%
%   fitResult = RobotKinematics.calibrateAllSixSensorsToSegmentLength(robotData);
%
%   [l1,l2,l3] = RobotKinematics.midpoint_to_cablelength(m1,m2,m3);
%
%   [s,kappa,phi] = RobotKinematics.cablelength_to_skp(l1,l2,l3,d);
%
%   T = RobotKinematics.continuum_fk_arc(s,kappa,phi,ksi);
%
% NOTE:
% The current continuum_fk_arc implementation uses phi directly:
%
%       phi_fk = phi + 0
%
% so there is currently NO additional +pi rotation.

    methods (Static)

        %% ========================================================================
        % HELPER FUNCTION 1
        %
        % CALIBRATE ALL SIX SENSORS TO INDIVIDUAL SEGMENT MIDPOINT LENGTH
        % ========================================================================

        function fitResult = ...
            calibrateAllSixSensorsToSegmentLength( ...
                robotData)


            %% ====================================================================
            % TIME
            % =====================================================================

            t = ...
                robotData.Data.t(:);


            %% ====================================================================
            % ALL SIX RESISTANCE SENSORS
            % =====================================================================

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


            R = [ ...
                R1, ...
                R2, ...
                R3, ...
                R4, ...
                R5, ...
                R6];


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
            disp('Calculated Full Body Length = ')
            disp(max(fullBodyLength))
            % fullBodyLength = 148.5584;

            %% ====================================================================
            % TWO-SEGMENT CALIBRATION TARGET
            % =====================================================================
            %
            % Pure-Z calibration assumption:
            %
            %       top segment length
            %
            %               =
            %
            %       bottom segment length
            %
            %               =
            %
            %       Base-to-Top distance / 2

            segmentLength = ...
                fullBodyLength ./ 2;


            %% ====================================================================
            % VALID DATA
            % =====================================================================

            validMask = ...
                isfinite(t) & ...
                isfinite(segmentLength) & ...
                all(isfinite(R),2);


            segmentLength_fit = ...
                segmentLength(validMask);


            R_fit = ...
                R(validMask,:);


            if length(segmentLength_fit) < 2

                error( ...
                    'Not enough valid calibration samples.');

            end


            %% ====================================================================
            % FIT R1-R6
            % =====================================================================

            fitResult = ...
                struct();


            for i = 1:6


                Ri = ...
                    R_fit(:,i);


                %% ----------------------------------------------------------------
                % Linear model
                %
                %       m_segment = a*R+b
                % -----------------------------------------------------------------

                p = ...
                    polyfit( ...
                        Ri, ...
                        segmentLength_fit, ...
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
                        (segmentLength_fit - predicted).^2);


                SS_tot = ...
                    sum( ...
                        (segmentLength_fit - ...
                         mean(segmentLength_fit)).^2);


                if SS_tot > 0

                    R_squared = ...
                        1 - ...
                        SS_res / ...
                        SS_tot;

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


                if i <= 3

                    segmentName = ...
                        'TOP';

                    localIndex = ...
                        i;

                else

                    segmentName = ...
                        'BOTTOM';

                    localIndex = ...
                        i - 3;

                end


                fprintf( ...
                    ['R%d (%s m%d): segment midpoint length = ' ...
                     '%.10f*R%d %+.10f mm    R^2 = %.6f\n'], ...
                    i, ...
                    segmentName, ...
                    localIndex, ...
                    p(1), ...
                    i, ...
                    p(2), ...
                    R_squared);

            end


            %% ====================================================================
            % METADATA
            % =====================================================================

            fitResult.model = ...
                'm_i_segment = a_i * R_i + b_i';


            fitResult.output_type = ...
                'individual-segment midpoint virtual length';


            fitResult.virtual_length_definition = ...
                'Base-to-Top Mocap distance divided by 2';


            fitResult.top_sensors = ...
                'R1,R2,R3';


            fitResult.bottom_sensors = ...
                'R4,R5,R6';


            fitResult.numSamples = ...
                length(segmentLength_fit);


            %% ====================================================================
            % CALIBRATION FIGURE
            % =====================================================================

            figure( ...
                'Color','w', ...
                'Name','R1-R6 Two Segment Calibration');


            tl = tiledlayout( ...
                2, ...
                3, ...
                'TileSpacing','compact', ...
                'Padding','compact');


            title( ...
                tl, ...
                'R1-R6 -> Individual Segment Midpoint Length');


            for i = 1:6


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
                    segmentLength_fit, ...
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
                    'Segment Midpoint Length (mm)');


                if i <= 3

                    segmentName = ...
                        'Top';

                else

                    segmentName = ...
                        'Bottom';

                end


                title( ...
                    ax, ...
                    sprintf( ...
                        'R%d (%s) | R^2 = %.4f', ...
                        i, ...
                        segmentName, ...
                        fitResult.(sensorName).R_squared));

            end

        end


        %% ========================================================================
        % HELPER FUNCTION 2
        %
        % MIDPOINT LENGTH -> EQUIVALENT VERTEX CABLE LENGTH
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
        % VERTEX CABLE LENGTHS -> s, kappa, phi
        % ========================================================================

        function [s, kappa, phi] = cablelength_to_skp(l1, l2, l3, d)

            %% ====================================================================
            % MAKE SURE INPUTS HAVE MATCHING SIZE
            % =====================================================================

            if ~isequal(size(l1), size(l2), size(l3))

                error( ...
                    'l1, l2, and l3 must have the same dimensions.');

            end


            %% ====================================================================
            % CALCULATE ARC LENGTH
            % =====================================================================
            %
            % Original equation:
            %
            %       s = (l1+l2+l3)/3
            %
            % Use element-wise operations because l1,l2,l3 can be vectors.

            s = ...
                (l1 + l2 + l3) ./ 3;


            %% ====================================================================
            % CALCULATE CURVATURE
            % =====================================================================
            %
            % Original equation:
            %
            %                     2*sqrt(D)
            %       kappa = -------------------------
            %                 d*(l1+l2+l3)
            %
            % where:
            %
            %       D =
            %
            %       l1^2 + l2^2 + l3^2
            %       - l1*l2
            %       - l2*l3
            %       - l3*l1
            %
            % Again, use element-wise operations for vector input.

            differentialTerm = ...
                l1.^2 + ...
                l2.^2 + ...
                l3.^2 - ...
                l1.*l2 - ...
                l2.*l3 - ...
                l3.*l1;


            %% --------------------------------------------------------------------
            % Numerical protection
            % ---------------------------------------------------------------------
            %
            % Theoretically:
            %
            %       differentialTerm >= 0
            %
            % But floating-point error can occasionally produce something like:
            %
            %       -1e-12
            %
            % Clamp these values to zero before sqrt().

            differentialTerm = ...
                max( ...
                    differentialTerm, ...
                    0);


            %% --------------------------------------------------------------------
            % Curvature denominator
            % ---------------------------------------------------------------------

            denominator = ...
                d .* ...
                (l1 + l2 + l3);


            %% --------------------------------------------------------------------
            % Protect against zero denominator
            % ---------------------------------------------------------------------

            if any(abs(denominator(:)) < eps)

                error( ...
                    ['Cannot calculate curvature because ' ...
                     'd*(l1+l2+l3) is zero.']);

            end


            %% --------------------------------------------------------------------
            % Curvature
            % ---------------------------------------------------------------------

            kappa = ...
                2 .* ...
                sqrt(differentialTerm) ./ ...
                denominator;


            %% --------------------------------------------------------------------
            % Preserve the real-valued behavior from your old function
            % ---------------------------------------------------------------------
            %
            % Your original function had:
            %
            %       kappa = real(kappa);
            %
            % Because differentialTerm is already clamped to >= 0 above,
            % kappa should already be real, but we keep this for consistency.

            kappa = ...
                real(kappa);


            %% ====================================================================
            % CALCULATE BENDING DIRECTION PHI
            % =====================================================================
            %
            % IMPORTANT:
            %
            % This section preserves the EXTRA atan2 logic from your previous
            % separated function.
            %
            %
            % ORIGINAL LOGIC:
            %
            %       if abs(l2-l3) < 0.01
            %
            %           if l1 <= l2
            %
            %               phi = pi/2;
            %
            %           else
            %
            %               phi = 3*pi/2;
            %
            %           end
            %
            %       else
            %
            %           phi = atan2( ...
            %               l3+l2-2*l1, ...
            %               sqrt(3)*(l2-l3));
            %
            %       end
            %
            %
            % Since l1,l2,l3 are now vectors, we implement the same conditions
            % using logical masks.


            %% ====================================================================
            % PREALLOCATE PHI
            % =====================================================================

            phi = ...
                zeros(size(l1));


            %% ====================================================================
            % SPECIAL CASE:
            %
            %       l2 approximately equals l3
            % =====================================================================
            %
            % The old function used:
            %
            %       abs(l2-l3) < 0.01
            %
            % We keep exactly the same 0.01 mm threshold.

            equal23Mask = ...
                abs(l2 - l3) < 0.01;


            %% ====================================================================
            % SPECIAL CASE A
            %
            %       l2 approximately equals l3
            %
            % AND
            %
            %       l1 <= l2
            %
            % Therefore:
            %
            %       phi = pi/2
            %
            %           = 90 degrees
            % =====================================================================

            phi90Mask = ...
                equal23Mask & ...
                (l1 <= l2);


            phi(phi90Mask) = ...
                pi/2;


            %% ====================================================================
            % SPECIAL CASE B
            %
            %       l2 approximately equals l3
            %
            % AND
            %
            %       l1 > l2
            %
            % Therefore:
            %
            %       phi = 3*pi/2
            %
            %           = 270 degrees
            % =====================================================================

            phi270Mask = ...
                equal23Mask & ...
                (l1 > l2);


            phi(phi270Mask) = ...
                3*pi/2;


            %% ====================================================================
            % GENERAL CASE
            %
            %       abs(l2-l3) >= 0.01
            %
            % =====================================================================
            %
            % Use the exact atan2 equation from your old separated function:
            %
            %
            %                    l3+l2-2*l1
            %
            %       phi = atan2( ---------------- ,
            %                    sqrt(3)*(l2-l3)
            %
            %
            % More precisely:
            %
            %       y = l3+l2-2*l1
            %
            %       x = sqrt(3)*(l2-l3)
            %
            %       phi = atan2(y,x)
            %
            %
            % NOTE:
            %
            % MATLAB atan2 is:
            %
            %       atan2(Y,X)
            %
            % NOT:
            %
            %       atan2(X,Y)

            generalMask = ...
                ~equal23Mask;


            numerator = ...
                l3 + ...
                l2 - ...
                2.*l1;


            denominatorPhi = ...
                sqrt(3) .* ...
                (l2 - l3);


            phi(generalMask) = ...
                atan2( ...
                    numerator(generalMask), ...
                    denominatorPhi(generalMask));


            %% ====================================================================
            % CONVERT atan2 OUTPUT TO [0, 2*pi)
            % =====================================================================
            %
            % atan2 normally returns:
            %
            %       [-pi, pi]
            %
            % For example:
            %
            %        90 deg ->   90 deg
            %
            %       180 deg ->  180 deg
            %
            %       -90 deg ->  -90 deg
            %
            %
            % But for the robot bending direction it is easier to use:
            %
            %       [0, 360 degrees)
            %
            % Therefore:
            %
            %       -90 deg -> 270 deg

            phi = ...
                mod( ...
                    phi, ...
                    2*pi);


            %% ====================================================================
            % OPTIONAL STRAIGHT-CONFIGURATION PROTECTION
            % =====================================================================
            %
            % When:
            %
            %       l1 = l2 = l3
            %
            % the robot is straight:
            %
            %       kappa = 0
            %
            % and phi is physically undefined.
            %
            %
            % IMPORTANT:
            %
            % Your OLD function would actually enter:
            %
            %       abs(l2-l3) < 0.01
            %
            % and because:
            %
            %       l1 <= l2
            %
            % it would return:
            %
            %       phi = pi/2
            %
            %
            % If you want to reproduce the old function EXACTLY, comment out
            % the following four lines.
            %
            % If you want the mathematically cleaner behavior for a straight
            % robot, leave them enabled so phi = 0 when kappa ~= 0.

            kappaTolerance = ...
                1e-10;


            straightMask = ...
                abs(kappa) < ...
                kappaTolerance;


            phi(straightMask) = ...
                0;


        end


        %% ========================================================================
        % HELPER FUNCTION 4
        %
        % CONSTANT-CURVATURE FORWARD KINEMATICS
        % ========================================================================
        %
        % IMPORTANT:
        %
        % This keeps the SAME convention as your current top-only script:
        %
        %       phi_fk = phi + pi
        %
        % If you later determine the physical frame offset should instead be
        % pi/2 or another value, change it here ONCE and it will apply to both
        % segments consistently.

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

            phi_fk = ...
                phi + ...
                pi/4;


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

    end
end
