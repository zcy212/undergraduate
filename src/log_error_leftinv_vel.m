function epsilon = log_error_leftinv_vel(X_ref, theta_ref, X_cur, theta_cur)
    if size(X_ref, 1) ~= 3 || size(X_ref, 2) ~= 9 || size(X_cur, 1) ~= 3 || size(X_cur, 2) ~= 9
        error('log_error_leftinv_vel expects both group states to be 3x9.');
    end
    if numel(theta_ref) ~= 6 || numel(theta_cur) ~= 6
        error('log_error_leftinv_vel expects both theta vectors to be 6x1.');
    end

    R_ref = X_ref(:, 1:3);
    v_ref = X_ref(:, 4);
    p_ref = X_ref(:, 5);
    d0_ref = X_ref(:, 6);
    d1_ref = X_ref(:, 7);
    d2_ref = X_ref(:, 8);
    d3_ref = X_ref(:, 9);

    R_cur = X_cur(:, 1:3);
    v_cur = X_cur(:, 4);
    p_cur = X_cur(:, 5);
    d0_cur = X_cur(:, 6);
    d1_cur = X_cur(:, 7);
    d2_cur = X_cur(:, 8);
    d3_cur = X_cur(:, 9);

    R_delta = R_ref' * R_cur;
    phi = RotLog(R_delta);
    J = left_jacobian_so3(phi);

    rho_v = J \ (R_ref' * (v_cur - v_ref));
    rho_p = J \ (R_ref' * (p_cur - p_ref));
    rho_d0 = J \ (R_ref' * (d0_cur - d0_ref));
    rho_d1 = J \ (R_ref' * (d1_cur - d1_ref));
    rho_d2 = J \ (R_ref' * (d2_cur - d2_ref));
    rho_d3 = J \ (R_ref' * (d3_cur - d3_ref));

    % Output order matches the filter state [rot; p; v; ba; bg; d0; d1; d2; d3].
    epsilon = [phi; rho_p; rho_v; reshape(theta_cur, [], 1) - reshape(theta_ref, [], 1); ...
               rho_d0; rho_d1; rho_d2; rho_d3];
end
