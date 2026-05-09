function [X_update, theta_update, P_update, tau2p, tau2r, lambdap, lambdar, nu_p, nu_r, EP_row, CX_row] = update_state_forwardkinematics_rolling_VB_Vel( ...
        X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, ...
        d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, ...
        i, Qe, Np, tau2p, tau2r, lambdap, lambdar, rhop, rhor, nu_p, nu_r)

    [R_pred, v_pred, p_pred, d0, d1, d2, d3, ba_, bg_] = separate_state_Vel(X_pred, theta_pred);

    d0_fx = R_pred' * (d0 - p_pred);
    d1_fx = R_pred' * (d1 - p_pred);
    d2_fx = R_pred' * (d2 - p_pred);
    d3_fx = R_pred' * (d3 - p_pred);

    % 仅位置观测，无足端速度观测
    Y = [d0_measure_pos(:, i) - d0_fx; d1_measure_pos(:, i) - d1_fx;
         d2_measure_pos(:, i) - d2_fx; d3_measure_pos(:, i) - d3_fx];

    Z3 = zeros(3);
    % State: rot(1-3), p(4-6), v(7-9), ba(10-12), bg(13-15), d0(16-18), d1(19-21), d2(22-24), d3(25-27)
    H = [skew(d0_fx),  -R_pred', Z3, Z3, Z3,  R_pred', Z3, Z3, Z3;
         skew(d1_fx),  -R_pred', Z3, Z3, Z3,  Z3, R_pred', Z3, Z3;
         skew(d2_fx),  -R_pred', Z3, Z3, Z3,  Z3, Z3, R_pred', Z3;
         skew(d3_fx),  -R_pred', Z3, Z3, Z3,  Z3, Z3, Z3, R_pred'];

    N_block = blkdiag((Qe + Np), (Qe + Np), (Qe + Np), (Qe + Np));

    % nu_p update
    nu_p_ = nu_p;
    for ii = 1:27
        if rhop(ii) ~= 1
            nu_p_(ii) = rhop(ii) * nu_p(ii);
            nu_p(ii) = nu_p_(ii) + 1;
        end
    end
    tau2p = rhop .* tau2p;
    bp = chol(P_pred, 'lower');

    cnt = 3;
    num = cnt;
    X_pre_vec = StateToVector_Vel(X_pred, theta_pred);

    while num > 0
        if num == cnt
            x_tlast = X_pre_vec;
        else
            x_tlast = StateToVector_Vel(X_update, theta_update);
        end
        num = num - 1;
        ep = bp \ (X_pre_vec - x_tlast);
        Cx = diag(nu_p ./ (tau2p .* nu_p + ep .* ep));
        P_1 = bp / Cx * bp';
        R_1 = N_block;
        K_1 = P_1 * H' / (H * P_1 * H' + R_1);
        delta = K_1 * Y;
        [X_update, theta_update] = plus_state_Vel(X_pred, theta_pred, delta);
        x_upd = StateToVector_Vel(X_update, theta_update);
        the = norm(x_upd - x_tlast) / (norm(x_tlast) + 1e-5);
        if (the < 0.0001)
            break;
        end
    end
    EP_row = ep';
    CX_row = diag(Cx)';
    I = eye(size(P_pred, 1));
    P_update = (I - K_1 * H) * P_pred * (I - K_1 * H)' + K_1 * N_block * K_1';

    % 仅在支撑态进行变分更新
    % State: 1-15 base, 16-18 d0, 19-21 d1, 22-24 d2, 25-27 d3
    c0_stance = contact_0(i) > 0.5;
    c1_stance = contact_1(i) > 0.5;
    c2_stance = contact_2(i) > 0.5;
    c3_stance = contact_3(i) > 0.5;
    stance_mask = true(27, 1);
    stance_mask(16:18) = c0_stance;
    stance_mask(19:21) = c1_stance;
    stance_mask(22:24) = c2_stance;
    stance_mask(25:27) = c3_stance;

    if i >= 20
        W_top = bp \ eye(27);
        vp = sum(W_top .* (P_update * W_top')', 2);
        for ii = 1:27
            if ~stance_mask(ii)
                tau2p(ii) = 1;
            elseif rhop(ii) == 1
                tau2p(ii) = lambdap(ii);
            else
                lambdap(ii) = rhop(ii) * lambdap(ii) + (ep(ii) * ep(ii)') / nu_p(ii) + vp(ii) / nu_p(ii);
                tau2p(ii) = lambdap(ii);
            end
        end
    end
end
