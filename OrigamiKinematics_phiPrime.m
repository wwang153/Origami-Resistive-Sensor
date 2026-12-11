classdef OrigamiKinematics_phiPrime
% ORIGAMIKINEMATICS
%
% Static helper methods for the two-segment origami continuum robot.
%
% ========================================================================
% CURRENT METHODS
% ========================================================================
%
%   calibrateAllSixSensorsToSegmentLength
%
%   mLength_to_skp_top
%
%   mLength_to_skp_bottom
%
%   continuum_fk_arc
%
%
% ========================================================================
% SENSOR MAPPING
% ========================================================================
%
% TOP SEGMENT:
%
%       R4 -> m1_top
%       R5 -> m2_top
%       R6 -> m3_top
%
%
% BOTTOM SEGMENT:
%
%       R1 -> m1_bottom
%       R2 -> m2_bottom
%       R3 -> m3_bottom
%
%
% ========================================================================
% MODEL PIPELINE
% ========================================================================
%
%       Resistance
%
%           |
%           v
%
%       midpoint lengths
%
%           |
%           v
%
%       m1, m2, m3
%
%           |
%           v
%
%       s, kappa, phi'
%
%           |
%           v
%
%       segment-specific angular offset
%
%           |
%           v
%
%       final phi in [-pi, pi]
%
%           |
%           v
%
%       constant-curvature FK
%
%
% IMPORTANT:
%
% There is NO midpoint-to-vertex-length conversion in the current model.
%
% We directly use:
%
%       m1, m2, m3
%
% to calculate:
%
%       s, kappa, phi
%
%
% ========================================================================
% s AND kappa
% ========================================================================
%
% Both TOP and BOTTOM use the same equations:
%
%
%       s = (m1 + m2 + m3)/3
%
%
%                         2*sqrt(D)
%       kappa = --------------------------------
%                 d*(m1 + m2 + m3)
%
%
% where:
%
%       D =
%
%           m1^2 + m2^2 + m3^2
%           - m1*m2
%           - m2*m3
%           - m3*m1
%
%
% ========================================================================
% ORIGINAL ANGLE phi'
% ========================================================================
%
% phi' follows the SAME convention as the original:
%
%       cablelength_to_skp(l1,l2,l3,d)
%
% except that the current model directly uses:
%
%       m1,m2,m3
%
%
% SPECIAL CASE:
%
%       if abs(m2-m3) < 0.01
%
%           if m1 <= m2
%
%               phi' = pi/2
%
%           else
%
%               phi' = 3*pi/2
%
%           end
%
%
% GENERAL CASE:
%
%       phi' =
%
%           atan2( ...
%               m3 + m2 - 2*m1, ...
%               sqrt(3)*(m2-m3))
%
%
% ========================================================================
% SEGMENT-SPECIFIC ANGULAR OFFSETS
% ========================================================================
%
% TOP:
%
%       phi_top =
%
%           phi' + pi/2
%
%
% BOTTOM:
%
%       phi_bottom =
%
%           phi' + pi/6
%
%
% After applying the offset, the angle is represented in:
%
%       [-pi, pi]
%
% using:
%
%       phi = atan2(sin(phi),cos(phi))
%
%
% ========================================================================
% FK FRAME CONVENTION
% ========================================================================
%
% The phi passed to continuum_fk_arc is already the FINAL bending angle.
%
% Therefore:
%
%       phi_fk = phi
%
% There is NO additional:
%
%       +pi
%       +pi/2
%       +pi/6
%
% inside continuum_fk_arc.
%
% ========================================================================


    methods (Static)


        %% =================================================================
        % HELPER FUNCTION 1
        %
        % CALIBRATE ALL SIX SENSORS TO INDIVIDUAL SEGMENT MIDPOINT LENGTH
        % =================================================================

        function fitResult = ...
            calibrateAllSixSensorsToSegmentLength( ...
                robotData)


            %% =============================================================
            % TIME
            % ==============================================================

            t = ...
                robotData.Data.t(:);


            %% =============================================================
            % RESISTANCE SENSORS
            % ==============================================================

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


            %% =============================================================
            % MOCAP BASE -> TOP DISTANCE
            % ==============================================================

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


            %% =============================================================
            % SEGMENT LENGTHS: 12/23 BOTTOM, 11/23 TOP
            % R1-R3 -> bottom; R4-R6 -> top.
            % ==============================================================

            % bottomSegmentLength = (12/23) .* fullBodyLength;
            % topSegmentLength    = (11/23) .* fullBodyLength;
            bottomSegmentLength = (0.5) .* fullBodyLength + 3;
            topSegmentLength    = (0.5) .* fullBodyLength - 3; 

            segmentLength = [ ...
                bottomSegmentLength, bottomSegmentLength, bottomSegmentLength, ...
                topSegmentLength, topSegmentLength, topSegmentLength];

            validMask = isfinite(t) & all(isfinite(segmentLength),2) & ...
                all(isfinite(R),2);

            segmentLength_fit = segmentLength(validMask,:);
            R_fit = R(validMask,:);

            if size(segmentLength_fit,1) < 2
                error('Not enough valid calibration samples.');
            end

            %% =============================================================
            % FIT R1-R6
            % ==============================================================

            fitResult = ...
                struct();


            for i = 1:6


                Ri = ...
                    R_fit(:,i);

                Li = segmentLength_fit(:,i);


                %% ---------------------------------------------------------
                % LINEAR MODEL
                %
                %       m_segment = a*R+b
                % ----------------------------------------------------------

                p = ...
                    polyfit( ...
                        Ri, ...
                        Li, ...
                        1);


                predicted = ...
                    polyval( ...
                        p, ...
                        Ri);


                %% ---------------------------------------------------------
                % R-SQUARED
                % ----------------------------------------------------------

                SS_res = ...
                    sum( ...
                        (Li - predicted).^2);


                SS_tot = ...
                    sum( ...
                        (Li - ...
                         mean(Li)).^2);


                if SS_tot > 0

                    R_squared = ...
                        1 - ...
                        SS_res / ...
                        SS_tot;

                else

                    R_squared = ...
                        NaN;

                end


                %% ---------------------------------------------------------
                % SAVE RESULT
                % ----------------------------------------------------------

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


                %% ---------------------------------------------------------
                % SENSOR / SEGMENT NAME
                % ----------------------------------------------------------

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


            %% =============================================================
            % METADATA
            % ==============================================================

            fitResult.model = ...
                'm_i_segment = a_i * R_i + b_i';


            fitResult.output_type = ...
                'individual-segment midpoint virtual length';


            fitResult.virtual_length_definition = ...
                'Bottom (R1-R3) = 12/23, Top (R4-R6) = 11/23 of Base-to-Top distance';


            fitResult.top_sensors = ...
                'R4,R5,R6';


            fitResult.bottom_sensors = ...
                'R1,R2,R3';


            fitResult.numSamples = ...
                size(R_fit,1);


            %% =============================================================
            % CALIBRATION FIGURE
            % ==============================================================

            figure( ...
                'Color','w', ...
                'Name','R1-R6 Two Segment Calibration');


            tl = ...
                tiledlayout( ...
                    2, ...
                    3, ...
                    'TileSpacing','compact', ...
                    'Padding','compact');


            title( ...
                tl, ...
                'R1-R6 -> Individual Segment Midpoint Length');


            for i = 1:6


                ax = ...
                    nexttile( ...
                        tl, ...
                        i);


                Ri = ...
                    R_fit(:,i);

                Li = segmentLength_fit(:,i);


                sensorName = ...
                    sprintf( ...
                        'R%d', ...
                        i);


                p = ...
                    fitResult.(sensorName).p;


                %% ---------------------------------------------------------
                % CALIBRATION DATA
                % ----------------------------------------------------------

                scatter( ...
                    ax, ...
                    Ri, ...
                    segmentLength_fit(:,i), ...
                    10, ...
                    'filled', ...
                    'MarkerFaceAlpha',0.3);


                hold( ...
                    ax, ...
                    'on');


                %% ---------------------------------------------------------
                % FITTED LINE
                % ----------------------------------------------------------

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


                grid( ...
                    ax, ...
                    'on');


                xlabel( ...
                    ax, ...
                    sprintf( ...
                        'R%d sensor signal', ...
                        i));


                ylabel( ...
                    ax, ...
                    'Segment Midpoint Length (mm)');


                if i <= 3

                    segmentName = ...
                        'Bottom';

                else

                    segmentName = ...
                        'Top';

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



        %% =================================================================
        % HELPER FUNCTION 2
        %
        % TOP SEGMENT
        %
        % MIDPOINT LENGTH -> s, kappa, phi
        % =================================================================
        %
        % First calculate phi' using the ORIGINAL
        % cablelength_to_skp angle convention.
        %
        %
        % Then:
        %
        %       phi_top =
        %
        %           phi' + pi/2
        %
        %
        % Final phi is represented in:
        %
        %       [-pi, pi]
        %
        % =================================================================

        function [s,kappa,phi] = ...
            mLength_to_skp_top( ...
                m1, ...
                m2, ...
                m3, ...
                d)


            %% =============================================================
            % CHECK INPUT SIZE
            % ==============================================================

            if ~isequal( ...
                    size(m1), ...
                    size(m2), ...
                    size(m3))

                error( ...
                    'm1, m2, and m3 must have the same dimensions.');

            end


            %% =============================================================
            % ARC LENGTH
            %
            % Same equation as original cablelength_to_skp
            % ==============================================================

            s = ...
                (m1 + m2 + m3) ./ 3;


            %% =============================================================
            % CURVATURE
            %
            % Same equation as original cablelength_to_skp
            % ==============================================================

            differentialTerm = ...
                m1.^2 + ...
                m2.^2 + ...
                m3.^2 - ...
                m1.*m2 - ...
                m2.*m3 - ...
                m3.*m1;


            %% -------------------------------------------------------------
            % NUMERICAL PROTECTION
            % --------------------------------------------------------------

            differentialTerm = ...
                max( ...
                    differentialTerm, ...
                    0);


            denominator = ...
                d .* ...
                (m1 + m2 + m3);


            if any(abs(denominator(:)) < eps)

                error( ...
                    ['Cannot calculate curvature because ' ...
                     'd*(m1+m2+m3) is zero.']);

            end


            kappa = ...
                2 .* ...
                sqrt(differentialTerm) ./ ...
                denominator;


            kappa = ...
                real(kappa);


            %% =============================================================
            % ORIGINAL ANGLE phi'
            %
            % Original cablelength_to_skp logic:
            %
            % if abs(m2-m3) < 0.01
            %
            %       if m1 <= m2
            %
            %           phi' = pi/2
            %
            %       else
            %
            %           phi' = 3*pi/2
            %
            %       end
            %
            % else
            %
            %       phi' =
            %
            %           atan2(
            %               m3+m2-2*m1,
            %               sqrt(3)*(m2-m3))
            %
            % end
            %
            % ==============================================================

            phi_prime = ...
                zeros(size(m1));


            %% -------------------------------------------------------------
            % Special-case mask
            % --------------------------------------------------------------

            equal23Mask = ...
                abs(m2 - m3) < 0.01;


            %% -------------------------------------------------------------
            % phi' = pi/2
            % --------------------------------------------------------------

            phi90Mask = ...
                equal23Mask & ...
                (m1 <= m2);


            phi_prime(phi90Mask) = ...
                pi/2;


            %% -------------------------------------------------------------
            % phi' = 3*pi/2
            %
            % This exactly follows the original function before the
            % segment-specific offset is applied.
            % --------------------------------------------------------------

            phi270Mask = ...
                equal23Mask & ...
                (m1 > m2);


            phi_prime(phi270Mask) = ...
                3*pi/2;


            %% -------------------------------------------------------------
            % General case
            % --------------------------------------------------------------

            generalMask = ...
                ~equal23Mask;


            phiNumerator = ...
                m3 + ...
                m2 - ...
                2.*m1;


            phiDenominator = ...
                sqrt(3) .* ...
                (m2 - m3);


            phi_prime(generalMask) = ...
                atan2( ...
                    phiNumerator(generalMask), ...
                    phiDenominator(generalMask));


            %% =============================================================
            % TOP ANGULAR OFFSET
            %
            %       phi_top =
            %
            %           phi' + pi/2
            % ==============================================================

            phi = ...
                phi_prime + ...
                pi/2;

            phi = phi + 5/6 * pi; % Rotoation Fix: seems like there is a
                                % 90-degree offset

            %% =============================================================
            % REPRESENT FINAL ANGLE IN [-pi, pi]
            %
            % Do NOT use mod(...,2*pi).
            %
            % atan2(sin(phi),cos(phi)) gives the equivalent angle in the
            % standard signed representation.
            % ==============================================================

            phi = ...
                atan2( ...
                    sin(phi), ...
                    cos(phi));


            %% =============================================================
            % STRAIGHT CONFIGURATION
            %
            % When kappa is approximately zero, the bending direction
            % is physically undefined.
            %
            % Set phi = 0.
            % ==============================================================

            kappaTolerance = ...
                1e-10;


            straightMask = ...
                abs(kappa) < ...
                kappaTolerance;


            phi(straightMask) = ...
                0;


        end



        %% =================================================================
        % HELPER FUNCTION 3
        %
        % BOTTOM SEGMENT
        %
        % MIDPOINT LENGTH -> s, kappa, phi
        % =================================================================
        %
        % First calculate phi' using the ORIGINAL
        % cablelength_to_skp angle convention.
        %
        %
        % Then:
        %
        %       phi_bottom =
        %
        %           phi' + pi/6
        %
        %
        % Final phi is represented in:
        %
        %       [-pi, pi]
        %
        % =================================================================

        function [s,kappa,phi] = ...
            mLength_to_skp_bottom( ...
                m1, ...
                m2, ...
                m3, ...
                d)


            %% =============================================================
            % CHECK INPUT SIZE
            % ==============================================================

            if ~isequal( ...
                    size(m1), ...
                    size(m2), ...
                    size(m3))

                error( ...
                    'm1, m2, and m3 must have the same dimensions.');

            end


            %% =============================================================
            % ARC LENGTH
            %
            % Same equation as original cablelength_to_skp
            % ==============================================================

            s = ...
                (m1 + m2 + m3) ./ 3;


            %% =============================================================
            % CURVATURE
            %
            % Same equation as original cablelength_to_skp
            % ==============================================================

            differentialTerm = ...
                m1.^2 + ...
                m2.^2 + ...
                m3.^2 - ...
                m1.*m2 - ...
                m2.*m3 - ...
                m3.*m1;


            %% -------------------------------------------------------------
            % NUMERICAL PROTECTION
            % --------------------------------------------------------------

            differentialTerm = ...
                max( ...
                    differentialTerm, ...
                    0);


            denominator = ...
                d .* ...
                (m1 + m2 + m3);


            if any(abs(denominator(:)) < eps)

                error( ...
                    ['Cannot calculate curvature because ' ...
                     'd*(m1+m2+m3) is zero.']);

            end


            kappa = ...
                2 .* ...
                sqrt(differentialTerm) ./ ...
                denominator;


            kappa = ...
                real(kappa);


            %% =============================================================
            % ORIGINAL ANGLE phi'
            %
            % Same angle calculation as the original
            % cablelength_to_skp function.
            % ==============================================================

            phi_prime = ...
                zeros(size(m1));


            %% -------------------------------------------------------------
            % Special-case mask
            % --------------------------------------------------------------

            equal23Mask = ...
                abs(m2 - m3) < 0.01;


            %% -------------------------------------------------------------
            % phi' = pi/2
            % --------------------------------------------------------------

            phi90Mask = ...
                equal23Mask & ...
                (m1 <= m2);


            phi_prime(phi90Mask) = ...
                pi/2;


            %% -------------------------------------------------------------
            % phi' = 3*pi/2
            % --------------------------------------------------------------

            phi270Mask = ...
                equal23Mask & ...
                (m1 > m2);


            phi_prime(phi270Mask) = ...
                3*pi/2;


            %% -------------------------------------------------------------
            % General case
            %
            %       phi' =
            %
            %           atan2(
            %               m3+m2-2*m1,
            %               sqrt(3)*(m2-m3))
            % --------------------------------------------------------------

            generalMask = ...
                ~equal23Mask;


            phiNumerator = ...
                m3 + ...
                m2 - ...
                2.*m1;


            phiDenominator = ...
                sqrt(3) .* ...
                (m2 - m3);


            phi_prime(generalMask) = ...
                atan2( ...
                    phiNumerator(generalMask), ...
                    phiDenominator(generalMask));


            %% =============================================================
            % BOTTOM ANGULAR OFFSET
            %
            %       phi_bottom =
            %
            %           phi' + pi/6
            % ==============================================================

            phi = ...
                phi_prime + ...
                pi/6;
            
            phi = phi + 5/6 * pi; % 90-degree offset 

            %% =============================================================
            % REPRESENT FINAL ANGLE IN [-pi, pi]
            %
            % Do NOT use mod(...,2*pi).
            % ==============================================================

            phi = ...
                atan2( ...
                    sin(phi), ...
                    cos(phi));


            %% =============================================================
            % STRAIGHT CONFIGURATION
            %
            % When kappa is approximately zero, the bending direction
            % is physically undefined.
            %
            % Set phi = 0.
            % ==============================================================

            kappaTolerance = ...
                1e-10;


            straightMask = ...
                abs(kappa) < ...
                kappaTolerance;


            phi(straightMask) = ...
                0;


        end



        %% =================================================================
        % HELPER FUNCTION 4
        %
        % CONSTANT-CURVATURE FORWARD KINEMATICS
        % =================================================================
        %
        % INPUTS:
        %
        %       s
        %           Arc length [mm]
        %
        %       kappa
        %           Curvature [1/mm]
        %
        %       phi
        %           FINAL bending-plane angle [rad]
        %
        %           phi is already expressed in the robot frame and is
        %           represented in [-pi,pi].
        %
        %       ksi
        %           Normalized position along the segment:
        %
        %               0 <= ksi <= 1
        %
        %
        % IMPORTANT:
        %
        % No additional angle offset is applied here.
        %
        %       phi_fk = phi
        %
        % =================================================================

        function T = ...
            continuum_fk_arc( ...
                s, ...
                kappa, ...
                phi, ...
                ksi)


            %% =============================================================
            % DEFAULT ksi
            % ==============================================================

            if nargin < 4 || ...
               isempty(ksi)

                ksi = ...
                    1;

            end


            %% =============================================================
            % TOTAL BENDING ANGLE
            %
            %       theta = ksi*s*kappa
            % ==============================================================

            theta = ...
                ksi .* ...
                s .* ...
                kappa;


            %% =============================================================
            % FRAME CONVENTION
            %
            % phi already contains:
            %
            %
            % Therefore no additional rotation is applied.
            % ==============================================================

            phi_fk = ...
                phi;


            %% =============================================================
            % TRIGONOMETRIC TERMS
            % ==============================================================

            Cphi = ...
                cos(phi_fk);


            Sphi = ...
                sin(phi_fk);


            Ctheta = ...
                cos(theta);


            Stheta = ...
                sin(theta);


            %% =============================================================
            % ROTATION MATRIX
            % ==============================================================

            R11 = ...
                Cphi.^2 .* Ctheta + ...
                Sphi.^2;


            R12 = ...
                Cphi .* Sphi .* ...
                (Ctheta - 1);


            R13 = ...
                Cphi .* ...
                Stheta;


            R21 = ...
                R12;


            R22 = ...
                Sphi.^2 .* Ctheta + ...
                Cphi.^2;


            R23 = ...
                Sphi .* ...
                Stheta;


            R31 = ...
                -R13;


            R32 = ...
                -R23;


            R33 = ...
                Ctheta;


            %% =============================================================
            % POSITION
            % ==============================================================

            kappaTolerance = ...
                1e-10;


            if abs(kappa) > ...
                    kappaTolerance


                PX = ...
                    Cphi .* ...
                    (1 - Ctheta) ./ ...
                    kappa;


                PY = ...
                    Sphi .* ...
                    (1 - Ctheta) ./ ...
                    kappa;


                PZ = ...
                    Stheta ./ ...
                    kappa;


            else


                %% ---------------------------------------------------------
                % STRAIGHT SEGMENT LIMIT
                %
                %       kappa -> 0
                %
                % gives:
                %
                %       X = 0
                %       Y = 0
                %       Z = ksi*s
                % ----------------------------------------------------------

                PX = ...
                    0;


                PY = ...
                    0;


                PZ = ...
                    ksi .* ...
                    s;


            end


            %% =============================================================
            % HOMOGENEOUS TRANSFORMATION
            % ==============================================================

            T = [ ...
                R11, R12, R13, PX; ...
                R21, R22, R23, PY; ...
                R31, R32, R33, PZ; ...
                0,   0,   0,   1];


        end


    end


end