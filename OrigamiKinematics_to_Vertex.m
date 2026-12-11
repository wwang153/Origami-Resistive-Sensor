classdef OrigamiKinematics_to_Vertex
% ORIGAMIVERTEXKINEMATICS
%
% Kinematics for the two-segment origami continuum robot using:
%
%       Resistance
%           |
%           v
%       sensor-location lengths m1,m2,m3
%           |
%           v
%       recover vertex lengths l1,l2,l3
%           |
%           v
%       ORIGINAL cablelength_to_skp
%           |
%           v
%       s, kappa, phi
%           |
%           v
%       constant-curvature FK
%
%
% ========================================================================
% IMPORTANT GEOMETRY
% ========================================================================
%
% The resistance sensors are NOT located at the midpoint between
% neighboring vertices.
%
% We use the following cyclic edge convention:
%
%
%       m1 lies between l1 and l2
%
%       m2 lies between l2 and l3
%
%       m3 lies between l3 and l1
%
%
% For a general sensor fraction alpha measured from the FIRST vertex
% of each directed edge:
%
%
%       l1 ---- m1 ---- l2
%
%       l2 ---- m2 ---- l3
%
%       l3 ---- m3 ---- l1
%
%
% we have:
%
%
%       m1 = (1-alpha)*l1 + alpha*l2
%
%       m2 = (1-alpha)*l2 + alpha*l3
%
%       m3 = (1-alpha)*l3 + alpha*l1
%
%
% ========================================================================
% BOTTOM SEGMENT
% ========================================================================
%
% Bottom sensor location:
%
%       alpha_bottom = 1/3
%
% measured away from the first vertex.
%
%
% Therefore:
%
%       m1 = (2/3)l1 + (1/3)l2
%
%       m2 = (2/3)l2 + (1/3)l3
%
%       m3 = (2/3)l3 + (1/3)l1
%
%
% ========================================================================
% TOP SEGMENT
% ========================================================================
%
% Top sensor location:
%
%       alpha_top = 2/3
%
% measured away from the first vertex.
%
%
% Therefore:
%
%       m1 = (1/3)l1 + (2/3)l2
%
%       m2 = (1/3)l2 + (2/3)l3
%
%       m3 = (1/3)l3 + (2/3)l1
%
%
% ========================================================================
% METHODS
% ========================================================================
%
%   calibrateAllSixSensorsToSegmentLength
%
%   mLength_to_vertexLength_top
%
%   mLength_to_vertexLength_bottom
%
%   cablelength_to_skp
%
%   continuum_fk_arc
%
% ========================================================================


    methods (Static)


        %% =================================================================
        % HELPER FUNCTION 1
        %
        % CALIBRATE ALL SIX SENSORS TO SENSOR-LOCATION LENGTH
        % =================================================================
        %
        % During the pure-Z calibration experiment:
        %
        %       fullBodyLength = ||p_top - p_base||
        %
        %
        % Assuming equal top and bottom segment lengths:
        %
        %       segmentLength = fullBodyLength / 2
        %
        %
        % During pure-Z extension:
        %
        %       l1 = l2 = l3 = segmentLength
        %
        %
        % Therefore ANY point along the edge also has:
        %
        %       m1 = m2 = m3 = segmentLength
        %
        %
        % so the existing pure-Z calibration strategy is still valid.
        %
        % =================================================================

        function fitResult = ...
            calibrateAllSixSensorsToSegmentLength(robotData)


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


            fprintf('\n');

            fprintf( ...
                'Maximum calculated full body length = %.6f mm\n', ...
                max(fullBodyLength));


            %% =============================================================
            % INDIVIDUAL SEGMENT LENGTH
            % ==============================================================

            segmentLength = ...
                fullBodyLength ./ 2;


            %% =============================================================
            % VALID DATA
            % ==============================================================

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


            %% =============================================================
            % FIT EACH SENSOR
            %
            %       mi = ai*Ri + bi
            % ==============================================================

            fitResult = ...
                struct();


            for i = 1:6


                Ri = ...
                    R_fit(:,i);


                p = ...
                    polyfit( ...
                        Ri, ...
                        segmentLength_fit, ...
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
                        (segmentLength_fit - predicted).^2);


                SS_tot = ...
                    sum( ...
                        (segmentLength_fit - ...
                         mean(segmentLength_fit)).^2);


                if SS_tot > 0

                    R_squared = ...
                        1 - ...
                        SS_res / SS_tot;

                else

                    R_squared = ...
                        NaN;

                end


                %% ---------------------------------------------------------
                % SAVE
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
                % SEGMENT INFORMATION
                % ----------------------------------------------------------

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
                    ['R%d (%s m%d): m%d = ' ...
                     '%.10f*R%d %+.10f mm    R^2 = %.6f\n'], ...
                    i, ...
                    segmentName, ...
                    localIndex, ...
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
                'm_i = a_i * R_i + b_i';


            fitResult.output_type = ...
                'sensor-location length';


            fitResult.top_sensor_fraction = ...
                2/3;


            fitResult.bottom_sensor_fraction = ...
                1/3;


            fitResult.top_sensors = ...
                'R1,R2,R3';


            fitResult.bottom_sensors = ...
                'R4,R5,R6';


            fitResult.numSamples = ...
                length(segmentLength_fit);


            %% =============================================================
            % CALIBRATION FIGURE
            % ==============================================================

            figure( ...
                'Color','w', ...
                'Name','R1-R6 Sensor Length Calibration');


            tl = ...
                tiledlayout( ...
                    2, ...
                    3, ...
                    'TileSpacing','compact', ...
                    'Padding','compact');


            title( ...
                tl, ...
                'R1-R6 -> Sensor-Location Length');


            for i = 1:6


                ax = ...
                    nexttile( ...
                        tl, ...
                        i);


                Ri = ...
                    R_fit(:,i);


                sensorName = ...
                    sprintf( ...
                        'R%d', ...
                        i);


                p = ...
                    fitResult.(sensorName).p;


                scatter( ...
                    ax, ...
                    Ri, ...
                    segmentLength_fit, ...
                    10, ...
                    'filled', ...
                    'MarkerFaceAlpha',0.3);


                hold( ...
                    ax, ...
                    'on');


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
                        'R%d (\\Omega)', ...
                        i));


                ylabel( ...
                    ax, ...
                    'Sensor-Location Length (mm)');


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



        %% =================================================================
        % HELPER FUNCTION 2
        %
        % TOP:
        %
        % SENSOR-LOCATION LENGTHS -> VERTEX LENGTHS
        % =================================================================
        %
        % TOP sensor location:
        %
        %       alpha = 2/3
        %
        %
        % Therefore:
        %
        %       m1 = 1/3*l1 + 2/3*l2
        %
        %       m2 = 1/3*l2 + 2/3*l3
        %
        %       m3 = 1/3*l3 + 2/3*l1
        %
        %
        % Matrix form:
        %
        %           [1/3  2/3   0 ] [l1]
        %       m = [ 0   1/3  2/3] [l2]
        %           [2/3   0   1/3] [l3]
        %
        %
        % Solving gives:
        %
        %       l1 = (-m1 + 2*m2 + 4*m3)/5
        %
        %       l2 = ( 4*m1 - m2 + 2*m3)/5
        %
        %       l3 = ( 2*m1 + 4*m2 - m3)/5
        %
        % =================================================================

        function [l1,l2,l3] = ...
            mLength_to_vertexLength_top( ...
                m1, ...
                m2, ...
                m3)


            %% =============================================================
            % CHECK SIZE
            % ==============================================================

            if ~isequal( ...
                    size(m1), ...
                    size(m2), ...
                    size(m3))

                error( ...
                    'm1, m2, and m3 must have the same dimensions.');

            end


            %% =============================================================
            % TOP CONVERSION
            % ==============================================================

            l1 = ...
                (-m1 + 2.*m2 + 4.*m3) ./ 5;


            l2 = ...
                (4.*m1 - m2 + 2.*m3) ./ 5;


            l3 = ...
                (2.*m1 + 4.*m2 - m3) ./ 5;


        end



        %% =================================================================
        % HELPER FUNCTION 3
        %
        % BOTTOM:
        %
        % SENSOR-LOCATION LENGTHS -> VERTEX LENGTHS
        % =================================================================
        %
        % BOTTOM sensor location:
        %
        %       alpha = 1/3
        %
        %
        % Therefore:
        %
        %       m1 = 2/3*l1 + 1/3*l2
        %
        %       m2 = 2/3*l2 + 1/3*l3
        %
        %       m3 = 2/3*l3 + 1/3*l1
        %
        %
        % Matrix form:
        %
        %           [2/3  1/3   0 ] [l1]
        %       m = [ 0   2/3  1/3] [l2]
        %           [1/3   0   2/3] [l3]
        %
        %
        % Solving gives:
        %
        %       l1 = (4*m1 - 2*m2 + m3)/3
        %
        %       l2 = (m1 + 4*m2 - 2*m3)/3
        %
        %       l3 = (-2*m1 + m2 + 4*m3)/3
        %
        % =================================================================

        function [l1,l2,l3] = ...
            mLength_to_vertexLength_bottom( ...
                m1, ...
                m2, ...
                m3)


            %% =============================================================
            % CHECK SIZE
            % ==============================================================

            if ~isequal( ...
                    size(m1), ...
                    size(m2), ...
                    size(m3))

                error( ...
                    'm1, m2, and m3 must have the same dimensions.');

            end


            %% =============================================================
            % BOTTOM CONVERSION
            % ==============================================================

            l1 = ...
                (4.*m1 - 2.*m2 + m3) ./ 3;


            l2 = ...
                (m1 + 4.*m2 - 2.*m3) ./ 3;


            l3 = ...
                (-2.*m1 + m2 + 4.*m3) ./ 3;


        end



        %% =================================================================
        % HELPER FUNCTION 4
        %
        % ORIGINAL CABLE LENGTH -> s, kappa, phi
        % =================================================================
        %
        % This follows the original cablelength_to_skp logic.
        %
        %
        %       s = (l1+l2+l3)/3
        %
        %
        %       kappa =
        %
        %             2*sqrt(
        %                 l1^2+l2^2+l3^2
        %                 -l1*l2-l2*l3-l3*l1)
        %           --------------------------------
        %             d*(l1+l2+l3)
        %
        %
        % phi:
        %
        %       if abs(l2-l3) < 0.01
        %
        %           if l1 <= l2
        %
        %               phi = pi/2
        %
        %           else
        %
        %               phi = 3*pi/2
        %
        %           end
        %
        %       else
        %
        %           phi =
        %
        %               atan2(
        %                   l3+l2-2*l1,
        %                   sqrt(3)*(l2-l3))
        %
        %       end
        %
        %
        % Final phi is represented in [-pi,pi].
        %
        % =================================================================

        function [s,kappa,phi] = ...
            cablelength_to_skp( ...
                l1, ...
                l2, ...
                l3, ...
                d)


            %% =============================================================
            % CHECK SIZE
            % ==============================================================

            if ~isequal( ...
                    size(l1), ...
                    size(l2), ...
                    size(l3))

                error( ...
                    'l1, l2, and l3 must have the same dimensions.');

            end


            %% =============================================================
            % ARC LENGTH
            % ==============================================================

            s = ...
                (l1 + l2 + l3) ./ 3;


            %% =============================================================
            % CURVATURE
            % ==============================================================

            differentialTerm = ...
                l1.^2 + ...
                l2.^2 + ...
                l3.^2 - ...
                l1.*l2 - ...
                l2.*l3 - ...
                l3.*l1;


            % Protect against very small negative numerical error.

            differentialTerm = ...
                max( ...
                    differentialTerm, ...
                    0);


            denominator = ...
                d .* ...
                (l1 + l2 + l3);


            if any(abs(denominator(:)) < eps)

                error( ...
                    ['Cannot calculate curvature because ' ...
                     'd*(l1+l2+l3) is zero.']);

            end


            kappa = ...
                2 .* ...
                sqrt(differentialTerm) ./ ...
                denominator;


            kappa = ...
                real(kappa);


            %% =============================================================
            % BENDING ANGLE
            % ==============================================================

            phi = ...
                zeros(size(l1));


            %% -------------------------------------------------------------
            % ORIGINAL SPECIAL CASE
            % --------------------------------------------------------------

            equal23Mask = ...
                abs(l2 - l3) < 0.01;


            phi90Mask = ...
                equal23Mask & ...
                (l1 <= l2);


            phi270Mask = ...
                equal23Mask & ...
                (l1 > l2);


            phi(phi90Mask) = ...
                pi/2;


            phi(phi270Mask) = ...
                3*pi/2;


            %% -------------------------------------------------------------
            % ORIGINAL GENERAL CASE
            % --------------------------------------------------------------

            generalMask = ...
                ~equal23Mask;


            phiNumerator = ...
                l3 + ...
                l2 - ...
                2.*l1;


            phiDenominator = ...
                sqrt(3) .* ...
                (l2 - l3);


            phi(generalMask) = ...
                atan2( ...
                    phiNumerator(generalMask), ...
                    phiDenominator(generalMask));


            %% =============================================================
            % REPRESENT phi IN [-pi,pi]
            %
            % This does not change the physical angle.
            %
            % Example:
            %
            %       3*pi/2 -> -pi/2
            %
            % ==============================================================

            phi = ...
                atan2( ...
                    sin(phi), ...
                    cos(phi));

            phi = phi + pi/4;


        end



        %% =================================================================
        % HELPER FUNCTION 5
        %
        % CONSTANT-CURVATURE FORWARD KINEMATICS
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
            % BENDING ANGLE
            % ==============================================================

            theta = ...
                ksi .* ...
                s .* ...
                kappa;


            %% =============================================================
            % NO ADDITIONAL phi OFFSET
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
                Cphi .* Stheta;


            R21 = ...
                R12;


            R22 = ...
                Sphi.^2 .* Ctheta + ...
                Cphi.^2;


            R23 = ...
                Sphi .* Stheta;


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


            if abs(kappa) > kappaTolerance


                PX = ...
                    Cphi .* ...
                    (1-Ctheta) ./ ...
                    kappa;


                PY = ...
                    Sphi .* ...
                    (1-Ctheta) ./ ...
                    kappa;


                PZ = ...
                    Stheta ./ ...
                    kappa;


            else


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