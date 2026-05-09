function [X_pred, theta_pred, P_pred, F] = predict_state_rolling_Vel(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
    d0_omega, d1_omega, d2_omega, d3_omega, foot_radius, Qg, Qa, Qco, Qbg, Qba, d0_v_true, d1_v_true, d2_v_true, d3_v_true)
    [R_, v_, p_, d0, d1, d2, d3, ba_, bg_] = separate_state_Vel(X, theta);

    tmp_acce = acce_(:, i);
    omega = gyro_(:, i);
    R_pred = R_ * expm(skew((omega - bg_) * dt));
    v_pred = v_ + gravity * dt + R_ * (tmp_acce - ba_) * dt;
    p_pred = p_ + v_ * dt + 0.5 * gravity * (dt^2) + 0.5 * R_ * (tmp_acce - ba_) * (dt^2);
    bg_pred = bg_;
    ba_pred = ba_;

    foot_radius_vector = [foot_radius; foot_radius; foot_radius];
    % 摆动态 fv=0，支撑态 fv = R_pred * (skew(omega) * foot_radius_vector)
    c0 = contact_0(i) > 0.5;
    c1 = contact_1(i) > 0.5;
    c2 = contact_2(i) > 0.5;
    c3 = contact_3(i) > 0.5;
    fv0_pred = c0 * (R_pred * (skew(d0_omega(:, i)) * foot_radius_vector));
    fv1_pred = c1 * (R_pred * (skew(d1_omega(:, i)) * foot_radius_vector));
    fv2_pred = c2 * (R_pred * (skew(d2_omega(:, i)) * foot_radius_vector));
    fv3_pred = c3 * (R_pred * (skew(d3_omega(:, i)) * foot_radius_vector));
    % fv0_pred = 0;
    % fv1_pred = 0;
    % fv2_pred = 0;
    % fv3_pred = 0;
    %% 测试：使用真实足端速度，获得算法理论上界
    % fv0_pred = d0_v_true(:, i);
    % fv1_pred = d1_v_true(:, i);
    % fv2_pred = d2_v_true(:, i);
    % fv3_pred = d3_v_true(:, i);
    %%
    d0_pred = d0 + fv0_pred * dt;
    d1_pred = d1 + fv1_pred * dt;
    d2_pred = d2 + fv2_pred * dt;
    d3_pred = d3 + fv3_pred * dt;

    % 无足端速度状态，Q 不包含 Qfv
    Q = blkdiag(Qg, zeros(3), Qa, Qba, Qbg, ...
                (Qco + (1e4*eye(3))*(1 - contact_0(i))), ...
                (Qco + (1e4*eye(3))*(1 - contact_1(i))), ...
                (Qco + (1e4*eye(3))*(1 - contact_2(i))), ...
                (Qco + (1e4*eye(3))*(1 - contact_3(i))) ...
    );

    F11 = expm(-skew((omega - bg_) * dt));
    F15 = -eye(3) * dt;
    F31 = -R_pred * skew(tmp_acce - ba_) * dt;
    F34 = -R_pred * dt;
    I3 = eye(3);
    Z3 = zeros(3);
    % State: rot(1-3), p(4-6), v(7-9), ba(10-12), bg(13-15), d0(16-18), d1(19-21), d2(22-24), d3(25-27)
    F = [F11, Z3,  Z3,  Z3,  F15,   Z3, Z3, Z3, Z3;
         Z3,  I3,  I3*dt, Z3, Z3,   Z3, Z3, Z3, Z3;
         F31, Z3,  I3,  F34, Z3,    Z3, Z3, Z3, Z3;
         Z3,  Z3,  Z3,  I3,  Z3,    Z3, Z3, Z3, Z3;
         Z3,  Z3,  Z3,  Z3,  I3,    Z3, Z3, Z3, Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    I3, Z3, Z3, Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, I3, Z3, Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, I3, Z3;
         Z3,  Z3,  Z3,  Z3,  Z3,    Z3, Z3, Z3, I3];

    P_pred = F * P * F' + Q;
    [X_pred, theta_pred] = construct_state_Vel(R_pred, v_pred, p_pred, d0_pred, d1_pred, d2_pred, d3_pred, ba_pred, bg_pred);
end
