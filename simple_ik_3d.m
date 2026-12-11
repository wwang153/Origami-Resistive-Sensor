function [s, kappa, phi] = simple_ik_3d(x, y, z)

    % Given (x, y, z) and response (s, kappa, phi) by simple geometry methods

    % The following x y z mapping need to consider the mocap results
    R = [1, 0, 0; 0, 0, -1; 0, 1, 0] * [0, 0, 1; 0, 1, 0; -1, 0, 0];
    coords = R * [x; y; z]; % Transform coordinates using the rotation matrix
    x = coords(1);
    y = coords(2);
    z = coords(3);


    if x == 0
        if y > 0 
            phi = pi/2;
        elseif y < 0
            phi = -pi/2;
        else
            phi = 0;
        end
    else
        phi = atan2(y, x);
    end

    l = sqrt(x^2 + y^2);
    length = sqrt(l^2 + z^2);
    l2 = length*0.5;
    cos_alpha = l/length;
    r = l2/cos_alpha;
    kappa = 1/r; 

    if abs(kappa) < 0.000001
        s = length;
    else
        s = r*asin(z/r);
    end

end
