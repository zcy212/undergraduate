function X_delta = exp_extended_leftinv_vel(xi_g)
    xi_g = reshape(xi_g, [], 1);
    if numel(xi_g) ~= 21
        error('exp_extended_leftinv_vel expects a 21x1 group increment.');
    end

    % xi_g follows the filter-state order [rot; p; v; d0; d1; d2; d3],
    % while the returned group columns are ordered as [R, v, p, d0:d3].
    phi = xi_g(1:3);
    rho_p_filter = xi_g(4:6);
    rho_v_filter = xi_g(7:9);
    rho_d0 = xi_g(10:12);
    rho_d1 = xi_g(13:15);
    rho_d2 = xi_g(16:18);
    rho_d3 = xi_g(19:21);

    J = left_jacobian_so3(phi);

    X_delta = zeros(3, 9);
    X_delta(:, 1:3) = exp_new(phi);
    X_delta(:, 4) = J * rho_v_filter;
    X_delta(:, 5) = J * rho_p_filter;
    X_delta(:, 6) = J * rho_d0;
    X_delta(:, 7) = J * rho_d1;
    X_delta(:, 8) = J * rho_d2;
    X_delta(:, 9) = J * rho_d3;
end
