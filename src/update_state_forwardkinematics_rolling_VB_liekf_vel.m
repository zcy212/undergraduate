function [X_update, theta_update, P_update, tau2p, tau2r, lambdap, lambdar, nu_p, nu_r, EP_row, CX_row] = ...
        update_state_forwardkinematics_rolling_VB_liekf_vel( ...
        X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, ...
        i, Qe, Np, tau2p, tau2r, lambdap, lambdar, rhop, rhor, nu_p, nu_r, enable_meas_vb, enable_prior_vb)

    if nargin < 23 || isempty(enable_meas_vb)
        enable_meas_vb = false;
    end
    if nargin < 24 || isempty(enable_prior_vb)
        enable_prior_vb = true;
    end
    enable_meas_vb = logical(enable_meas_vb(1));
    enable_prior_vb = logical(enable_prior_vb(1));

    tau2p = tau2p(:);
    tau2r = tau2r(:);
    lambdap = lambdap(:);
    lambdar = lambdar(:);
    rhop = rhop(:);
    rhor = rhor(:);
    nu_p = nu_p(:);
    nu_r = nu_r(:);

    c0_stance = contact_0(i) > 0.5;
    c1_stance = contact_1(i) > 0.5;
    c2_stance = contact_2(i) > 0.5;
    c3_stance = contact_3(i) > 0.5;

    stance_mask_p = true(27, 1);
    stance_mask_p(16:18) = c0_stance;
    stance_mask_p(19:21) = c1_stance;
    stance_mask_p(22:24) = c2_stance;
    stance_mask_p(25:27) = c3_stance;

    stance_mask_r = [repmat(c0_stance, 3, 1); repmat(c1_stance, 3, 1); ...
                     repmat(c2_stance, 3, 1); repmat(c3_stance, 3, 1)];

    % Predict VB hyperparameters, but keep swing-leg entries neutral.
    if enable_prior_vb
        for ii = 1:27
            if rhop(ii) ~= 1
                nu_p(ii) = rhop(ii) * nu_p(ii) + 1;
            end
        end
        tau2p = rhop .* tau2p;
        tau2p(~stance_mask_p) = 1;
    else
        tau2p(:) = 1;
        lambdap(:) = 1;
    end

    if enable_meas_vb
        for jj = 1:12
            if stance_mask_r(jj) && rhor(jj) ~= 1
                nu_r(jj) = rhor(jj) * nu_r(jj) + 1;
            end
        end
        tau2r = rhor .* tau2r;
    else
        tau2r = ones(size(tau2r));
        lambdar = ones(size(lambdar));
    end
    tau2r(~stance_mask_r) = 1;
    lambdar(~stance_mask_r) = 1;

    P_pred = 0.5 * (P_pred + P_pred') + 1e-12 * eye(27);
    bp = chol(P_pred, 'lower');

    [~, residual0, H0, N_block] = build_measurement_leftinv_vel(X_pred, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np);
    N_block = 0.5 * (N_block + N_block');
    br = chol(N_block, 'lower');
    er = br \ residual0;

    if enable_meas_vb
        Cy_diag = nu_r ./ (tau2r .* nu_r + er .* er + 1e-12);
        Cy_diag(~stance_mask_r) = 1;
        R_1 = br * diag(1 ./ Cy_diag) * br';
        R_1 = 0.5 * (R_1 + R_1');
    else
        R_1 = N_block;
    end

    X_iter = X_pred;
    theta_iter = theta_pred;
    num_iter = 3;
    tol = 1e-4;

    for iter = 1:num_iter
        epsilon_p = log_error_leftinv_vel(X_pred, theta_pred, X_iter, theta_iter);
        ep = bp \ epsilon_p;

        if enable_prior_vb
            Cx_diag = nu_p ./ (tau2p .* nu_p + ep .* ep + 1e-12);
            Cx_diag(~stance_mask_p) = 1;
            P_1 = bp * diag(1 ./ Cx_diag) * bp';
            P_1 = 0.5 * (P_1 + P_1');
        else
            Cx_diag = ones(27, 1);
            P_1 = P_pred;
        end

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
    if enable_prior_vb
        Cx_diag = nu_p ./ (tau2p .* nu_p + ep .* ep + 1e-12);
        Cx_diag(~stance_mask_p) = 1;
        P_1 = bp * diag(1 ./ Cx_diag) * bp';
        P_1 = 0.5 * (P_1 + P_1');
    else
        Cx_diag = ones(27, 1);
        P_1 = P_pred;
    end

    S = H0 * P_1 * H0' + R_1;
    S = 0.5 * (S + S');
    K_1 = P_1 * H0' / S;

    EP_row = ep';
    CX_row = Cx_diag';

    I = eye(size(P_pred, 1));
    P_update = (I - K_1 * H0) * P_pred * (I - K_1 * H0)' + K_1 * N_block * K_1';
    P_update = 0.5 * (P_update + P_update');
    P_update_old_frame = P_update;

    if i >= 20 && enable_prior_vb
        vp = diag(bp \ (P_update_old_frame / bp'));
        vp = max(real(vp), 0);
        for ii = 1:27
            if ~stance_mask_p(ii)
                tau2p(ii) = 1;
            elseif rhop(ii) == 1
                tau2p(ii) = lambdap(ii);
            else
                lambdap(ii) = rhop(ii) * lambdap(ii) + (ep(ii)^2 + vp(ii)) / nu_p(ii);
                tau2p(ii) = lambdap(ii);
            end
        end
    elseif ~enable_prior_vb
        tau2p(:) = 1;
        lambdap(:) = 1;
    end

    if i >= 20 && enable_meas_vb
        HrPHt = H0 * P_update_old_frame * H0';
        HrPHt = 0.5 * (HrPHt + HrPHt');
        vr = diag(br \ (HrPHt / br'));
        vr = max(real(vr), 0);
        for jj = 1:12
            if ~stance_mask_r(jj)
                tau2r(jj) = 1;
                lambdar(jj) = 1;
            elseif rhor(jj) == 1
                tau2r(jj) = lambdar(jj);
            else
                lambdar(jj) = rhor(jj) * lambdar(jj) + (er(jj)^2 + vr(jj)) / nu_r(jj);
                tau2r(jj) = lambdar(jj);
            end
        end
    else
        if enable_meas_vb
            tau2r(~stance_mask_r) = 1;
            lambdar(~stance_mask_r) = 1;
        else
            tau2r(:) = 1;
            lambdar(:) = 1;
        end
    end

    G_reset = reset_jacobian_leftinv_vel(epsilon_p);
    P_update = G_reset * P_update_old_frame * G_reset';
    P_update = 0.5 * (P_update + P_update');
end
