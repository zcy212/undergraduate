function J = left_jacobian_so3(phi)
    phi = reshape(phi, 3, 1);
    theta = norm(phi);
    A = skew(phi);
    if theta < 1e-8
        % Second-order series keeps the SO(3) Jacobian well conditioned near zero.
        J = eye(3) + 0.5 * A + (1 / 6) * (A * A);
    else
        theta2 = theta * theta;
        J = eye(3) ...
            + ((1 - cos(theta)) / theta2) * A ...
            + ((theta - sin(theta)) / (theta2 * theta)) * (A * A);
    end
end
