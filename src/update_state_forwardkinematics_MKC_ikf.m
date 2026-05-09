function [X_update, theta_update, P_update, EP_row, CX_row] = ...
        update_state_forwardkinematics_MKC_ikf( ...
        X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, ...
        i, Qe, Np, nu_p, tau2p, cx_min)

    if nargin < 18 || isempty(cx_min)
        cx_min = 0;
    end

    nu_p = nu_p(:);
    tau2p = tau2p(:);
    if numel(nu_p) ~= 27 || numel(tau2p) ~= 27
        error('update_state_forwardkinematics_MKC_ikf:PriorSize', ...
            'MKC prior parameters must be 27x1.');
    end

    c0_stance = contact_0(i) > 0.5;
    c1_stance = contact_1(i) > 0.5;
    c2_stance = contact_2(i) > 0.5;
    c3_stance = contact_3(i) > 0.5;

    stance_mask_p = true(27, 1);
    stance_mask_p(16:18) = c0_stance;
    stance_mask_p(19:21) = c1_stance;
    stance_mask_p(22:24) = c2_stance;
    stance_mask_p(25:27) = c3_stance;

    P_pred = 0.5 * (P_pred + P_pred') + 1e-12 * eye(27);
    bp = chol(P_pred, 'lower');

    [~, residual0, H0, N_block] = build_measurement_leftinv_vel(X_pred, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np);
    N_block = 0.5 * (N_block + N_block');
    R_1 = N_block;

    X_iter = X_pred;
    theta_iter = theta_pred;
    num_iter = 3;
    tol = 1e-4;

    for iter = 1:num_iter
        epsilon_p = log_error_leftinv_vel(X_pred, theta_pred, X_iter, theta_iter);
        ep = bp \ epsilon_p;
        [~, P_1] = make_mkc_prior(bp, ep, nu_p, tau2p, stance_mask_p, cx_min);

        S = H0 * P_1 * H0' + R_1;
        S = 0.5 * (S + S');
        K_1 = P_1 * H0' / S;

        delta = -K_1 * residual0;
        [X_next, theta_next] = retract_state_leftinv_vel(X_pred, theta_pred, delta);
        epsilon_new = log_error_leftinv_vel(X_pred, theta_pred, X_next, theta_next);

        X_iter = X_next;
        theta_iter = theta_next;

        if norm(epsilon_new - epsilon_p) / sqrt(numel(epsilon_new)) < tol
            break;
        end
    end

    X_update = X_iter;
    theta_update = theta_iter;

    epsilon_p = log_error_leftinv_vel(X_pred, theta_pred, X_update, theta_update);
    ep = bp \ epsilon_p;
    [Cx_diag, P_1] = make_mkc_prior(bp, ep, nu_p, tau2p, stance_mask_p, cx_min);

    S = H0 * P_1 * H0' + R_1;
    S = 0.5 * (S + S');
    K_1 = P_1 * H0' / S;

    EP_row = ep';
    CX_row = Cx_diag';

    I = eye(size(P_pred, 1));
    P_update_old_frame = (I - K_1 * H0) * P_pred * (I - K_1 * H0)' + K_1 * N_block * K_1';
    P_update_old_frame = 0.5 * (P_update_old_frame + P_update_old_frame');

    G_reset = reset_jacobian_leftinv_vel(epsilon_p);
    P_update = G_reset * P_update_old_frame * G_reset';
    P_update = 0.5 * (P_update + P_update');
end

function [Cx_diag, P_1] = make_mkc_prior(bp, ep, nu_p, tau2p, stance_mask_p, cx_min)
    Cx_diag = nu_p ./ (tau2p .* nu_p + ep .* ep + 1e-12);
    Cx_diag(~stance_mask_p) = 1;
    if cx_min > 0
        Cx_diag = max(Cx_diag, cx_min);
    end
    P_1 = bp * diag(1 ./ Cx_diag) * bp';
    P_1 = 0.5 * (P_1 + P_1');
end
