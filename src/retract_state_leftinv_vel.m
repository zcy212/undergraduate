function [X_update, theta_update] = retract_state_leftinv_vel(X_pred, theta_pred, delta)
    delta = reshape(delta, [], 1);
    if size(X_pred, 1) ~= 3 || size(X_pred, 2) ~= 9
        error('retract_state_leftinv_vel expects X_pred to be 3x9.');
    end
    if numel(theta_pred) ~= 6
        error('retract_state_leftinv_vel expects theta_pred to be 6x1.');
    end
    if numel(delta) ~= 27
        error('retract_state_leftinv_vel expects a 27x1 correction.');
    end

    % delta follows [rot; p; v; ba; bg; d0; d1; d2; d3].
    % The group correction keeps the same tangent order, and
    % exp_extended_leftinv_vel maps it onto the internal columns [R, v, p, d0:d3].
    delta_g = [delta(1:9); delta(16:27)];
    delta_theta = delta(10:15);

    X_corr = exp_extended_leftinv_vel(delta_g);

    R_pred = X_pred(:, 1:3);
    v_pred = X_pred(:, 4);
    p_pred = X_pred(:, 5);
    d0_pred = X_pred(:, 6);
    d1_pred = X_pred(:, 7);
    d2_pred = X_pred(:, 8);
    d3_pred = X_pred(:, 9);

    R_corr = X_corr(:, 1:3);
    v_corr = X_corr(:, 4);
    p_corr = X_corr(:, 5);
    d0_corr = X_corr(:, 6);
    d1_corr = X_corr(:, 7);
    d2_corr = X_corr(:, 8);
    d3_corr = X_corr(:, 9);

    X_update = zeros(3, 9);
    X_update(:, 1:3) = R_pred * R_corr;
    X_update(:, 4) = R_pred * v_corr + v_pred;
    X_update(:, 5) = R_pred * p_corr + p_pred;
    X_update(:, 6) = R_pred * d0_corr + d0_pred;
    X_update(:, 7) = R_pred * d1_corr + d1_pred;
    X_update(:, 8) = R_pred * d2_corr + d2_pred;
    X_update(:, 9) = R_pred * d3_corr + d3_pred;

    theta_update = reshape(theta_pred, [], 1) + delta_theta;
end
