function [z_hat, residual, H, R_meas] = build_measurement_leftinv_vel(X_state, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np)

    R_state = X_state(:, 1:3);
    p_state = X_state(:, 5);
    feet_state = X_state(:, 6:9);
    feet_meas = {d0_measure_pos(:, i), d1_measure_pos(:, i), d2_measure_pos(:, i), d3_measure_pos(:, i)};

    z_hat = zeros(12, 1);
    residual = zeros(12, 1);
    H = zeros(12, 27);

    % Error-state order:
    % [rot(1:3), p(4:6), v(7:9), ba(10:12), bg(13:15), d0(16:18), d1(19:21), d2(22:24), d3(25:27)].
    % With the current left-invariant retraction X_true = X_hat * Exp(delta),
    % each leg residual linearizes to:
    % r_j ~= -skew(z_hat_j) * dphi + dp - dd_j + n_j.
    for leg_idx = 1:4
        rows = (3 * leg_idx - 2):(3 * leg_idx);
        foot_cols = (16 + 3 * (leg_idx - 1)):(18 + 3 * (leg_idx - 1));

        z_hat_leg = R_state' * (feet_state(:, leg_idx) - p_state);
        z_hat(rows) = z_hat_leg;
        residual(rows) = feet_meas{leg_idx} - z_hat_leg;

        H(rows, 1:3) = -skew(z_hat_leg);
        H(rows, 4:6) = eye(3);
        H(rows, foot_cols) = -eye(3);
    end

    meas_block = Qe + Np;
    R_meas = blkdiag(meas_block, meas_block, meas_block, meas_block);
end
